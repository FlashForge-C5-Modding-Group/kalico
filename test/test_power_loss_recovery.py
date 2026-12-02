"""Power-loss recovery keeps the macro variables a resume needs (notower)."""

import importlib
import json
import types
import unittest

plr = importlib.import_module('klippy.extras.power_loss_recovery')


class Printer:
    def __init__(self, macros):
        self.objects = dict(('gcode_macro ' + name, types.SimpleNamespace(variables=v))
                            for name, v in macros.items())

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)


class GCmd:
    def __init__(self):
        self.messages = []

    def respond_info(self, msg):
        self.messages.append(msg)


def recovery(printer, items=plr.DEFAULT_MACRO_VARIABLES):
    obj = plr.PowerLossRecovery.__new__(plr.PowerLossRecovery)
    obj.printer = printer
    obj.macro_variables = [tuple(item.split(':', 1)) for item in items]
    return obj


class MacroVariableTests(unittest.TestCase):
    def armed_notower(self):
        return {'armed': 1, 'grams': 0.05, 'temps': [260.0, 255.0, 220.0, 210.0],
                'densities': [1.27, 1.27, 1.26, 1.24], 'flow': 10.0}

    def test_notower_survives_the_state_file(self):
        saved = json.loads(json.dumps(
            recovery(Printer({'_OC_NOTOWER': self.armed_notower()}))._macro_variables()))
        self.assertNotIn('_OC_NOTOWER:flow', saved)
        printer = Printer({'_OC_NOTOWER': {'armed': 0, 'grams': 0.0, 'flow': 10.0,
                                           'temps': [0.0] * 4, 'densities': [0.0] * 4}})
        recovery(printer)._restore_macro_variables(GCmd(), saved)
        self.assertEqual(printer.lookup_object('gcode_macro _OC_NOTOWER').variables,
                         self.armed_notower())

    def test_missing_macro_is_skipped_and_reported(self):
        self.assertEqual(recovery(Printer({}))._macro_variables(), {})
        gcmd = GCmd()
        recovery(Printer({}))._restore_macro_variables(gcmd, {'_OC_NOTOWER:armed': 1})
        self.assertEqual(gcmd.messages, ['Could not restore _OC_NOTOWER:armed'])

    def test_value_json_cannot_hold_is_skipped(self):
        printer = Printer({'M': {'a': {1, 2}, 'b': 3}})
        self.assertEqual(recovery(printer, ['M:a', 'M:b'])._macro_variables(), {'M:b': 3})

    def test_bad_config_entry_is_rejected(self):
        printer = types.SimpleNamespace(
            get_reactor=lambda: None, lookup_object=lambda name: None)
        config = types.SimpleNamespace(
            error=ValueError, get_printer=lambda: printer,
            get=lambda option, default=None: default,
            getfloat=lambda option, default, **kw: default,
            getboolean=lambda option, default: default,
            getlist=lambda option, default: ['_OC_NOTOWER'])
        with self.assertRaises(ValueError):
            plr.PowerLossRecovery(config)


class Toolhead:
    def __init__(self, z, idle=True):
        self.z, self.idle, self.events = z, idle, []

    def check_busy(self, eventtime):
        # (print_time, estimated print time, lookahead empty)
        return (10., 11. if self.idle else 9., self.idle)

    def get_position(self):
        self.events.append('read')
        return [0., 0., self.z, 0.]

    def wait_moves(self):
        self.events.append('wait')


class Objects:
    def __init__(self, **objects):
        self.objects = objects

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)


def poller(state, toolhead, toolchanger_busy=False, afc=None):
    obj = plr.PowerLossRecovery.__new__(plr.PowerLossRecovery)
    stats = types.SimpleNamespace(get_status=lambda e: {'state': state, 'info': {}})
    toolchanger = types.SimpleNamespace(get_status=lambda e: {'busy': toolchanger_busy})
    objects = {'print_stats': stats, 'toolhead': toolhead, 'creator5_toolchanger': toolchanger}
    if afc is not None:
        objects['AFC'] = afc
    obj.printer = Objects(**objects)
    obj.toolchanger_name = 'creator5_toolchanger'
    obj.save_interval = 10.
    obj.pending = None
    obj._armed = True
    obj._last_state = state
    obj._last_snapshot = {'in_progress': True, 'position': [100., 120., 1.2, 5.],
                          'toolhead_z': 1.25}
    obj.written, obj.snapshots = [], []
    obj._write_state = obj.written.append
    obj._snapshot = lambda eventtime, status: obj.snapshots.append(eventtime)
    return obj


class SnapshotTests(unittest.TestCase):
    def test_no_snapshot_in_a_toolchange_but_the_bed_is_followed(self):
        obj = poller('printing', Toolhead(4.0), toolchanger_busy=True)
        obj._poll(1.)
        self.assertEqual(obj.snapshots, [])
        # the print's return point stays, the bed's Z is where it is now
        self.assertEqual(obj.written[-1]['position'], [100., 120., 1.2, 5.])
        self.assertEqual(obj.written[-1]['toolhead_z'], 4.0)

    def test_afc_return_trip_counts_as_a_toolchange(self):
        afc = types.SimpleNamespace(in_toolchange=False, position_saved=True)
        obj = poller('printing', Toolhead(1.25), afc=afc)
        obj._poll(1.)
        self.assertEqual(obj.snapshots, [])
        afc.position_saved = False
        obj._poll(2.)
        self.assertEqual(obj.snapshots, [2.])

    def test_paused_bed_z_is_saved_only_once_the_moves_are_done(self):
        toolhead = Toolhead(3.25, idle=False)
        obj = poller('paused', toolhead)
        obj._poll(1.)
        self.assertEqual(obj.written, [])  # PAUSE's lift may still be running
        toolhead.idle = True
        obj._poll(2.)
        self.assertEqual([s['toolhead_z'] for s in obj.written], [3.25])
        self.assertEqual(obj.written[-1]['position'][2], 1.2)
        obj._poll(3.)
        self.assertEqual(len(obj.written), 1)  # unchanged: not written again


class Gcode:
    def __init__(self):
        self.lines = []

    def run_script_from_command(self, line):
        self.lines.append(line)


def recoverer(head_x, toolhead=None):
    obj = plr.PowerLossRecovery.__new__(plr.PowerLossRecovery)
    toolchanger = types.SimpleNamespace(get_status=lambda e: {'prep_approach_x': 250.})
    gcode_move = types.SimpleNamespace(get_status=lambda e: {'gcode_position': [head_x, 140., 10., 0.]})
    obj.printer = Objects(creator5_toolchanger=toolchanger, gcode_move=gcode_move,
                          toolhead=toolhead)
    obj.toolchanger_name = 'creator5_toolchanger'
    obj.reactor = types.SimpleNamespace(monotonic=lambda: 0.)
    obj.gcode = Gcode()
    obj.written = []
    obj._write_state = obj.written.append
    return obj


class RecoveryTests(unittest.TestCase):
    def test_from_beside_the_docks_the_head_goes_inboard_first(self):
        obj = recoverer(297.)
        obj._travel_to(120., 80.)
        self.assertEqual(obj.gcode.lines, ['C5_LEAVE_PURGE_BUCKET', 'G1 X250.000 F6000',
                                           'G1 X120.000 Y80.000 F6000'])

    def test_a_point_past_the_lane_is_reached_along_it(self):
        obj = recoverer(297.)
        obj._travel_to(280., 100.)
        self.assertEqual(obj.gcode.lines, ['C5_LEAVE_PURGE_BUCKET', 'G1 X250.000 F6000',
                                           'G1 Y100.000 F6000', 'G1 X280.000 F6000'])

    def test_inboard_moves_go_straight(self):
        obj = recoverer(150.)
        obj._travel_to(120., 80.)
        self.assertEqual(obj.gcode.lines, ['G1 X120.000 Y80.000 F6000'])

    def test_the_lift_is_recorded_once_the_bed_has_made_it(self):
        toolhead = Toolhead(6.25)
        obj = recoverer(150., toolhead)
        state = obj._note_recovery_z({'in_progress': True, 'toolhead_z': 1.25})
        self.assertEqual(toolhead.events[:2], ['wait', 'read'])
        self.assertEqual(state['toolhead_z'], 6.25)
        self.assertEqual(obj.written, [state])
        self.assertIs(obj.pending, state)

    def test_bed_first_then_hotends_two_at_a_time(self):
        # all four hotends at once overloads the power supply
        obj = recoverer(150.)
        names = ['heater_bed', 'extruder', 'extruder1', 'extruder2', 'extruder3']
        obj.printer.objects['heaters'] = types.SimpleNamespace(
            get_status=lambda e: {'available_heaters': names})
        obj._heat_up({'extruder3': 240., 'extruder1': 220., 'heater_bed': 60.,
                      'extruder2': 230., 'extruder': 210., 'chamber': 0.})
        self.assertEqual(obj.gcode.lines, [
            'SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=60.0',
            'TEMPERATURE_WAIT SENSOR="heater_bed" MINIMUM=58.0',
            'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=210.0',
            'SET_HEATER_TEMPERATURE HEATER=extruder1 TARGET=220.0',
            'TEMPERATURE_WAIT SENSOR="extruder" MINIMUM=208.0',
            'TEMPERATURE_WAIT SENSOR="extruder1" MINIMUM=218.0',
            'SET_HEATER_TEMPERATURE HEATER=extruder2 TARGET=230.0',
            'SET_HEATER_TEMPERATURE HEATER=extruder3 TARGET=240.0',
            'TEMPERATURE_WAIT SENSOR="extruder2" MINIMUM=228.0',
            'TEMPERATURE_WAIT SENSOR="extruder3" MINIMUM=238.0'])


if __name__ == '__main__':
    unittest.main()
