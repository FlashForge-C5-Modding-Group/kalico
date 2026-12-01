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



class Reactor:
    NOW = 0.
    NEVER = 9999999999999999.

    def __init__(self):
        self.now = 1000.
        self.timers = {}

    def monotonic(self):
        return self.now

    def update_timer(self, timer, waketime):
        self.timers[timer] = waketime


class Heater:
    def __init__(self):
        self.target = 0.

    def set_temp(self, degrees):
        self.target = degrees

    def get_status(self, eventtime):
        return {'target': self.target}


class BedPrinter:
    def __init__(self, heater):
        self.heaters = types.SimpleNamespace(lookup_heater=lambda name: heater)

    def lookup_object(self, name, default=None):
        return self.heaters if name == 'heaters' else default


class BedHoldTests(unittest.TestCase):
    def setup(self, state, keep_bed_hot=True, max_bed_hold=1800.):
        self.heater = Heater()
        self.reactor = Reactor()
        self.written = []
        obj = plr.PowerLossRecovery.__new__(plr.PowerLossRecovery)
        obj.printer = BedPrinter(self.heater)
        obj.reactor = self.reactor
        obj.keep_bed_hot = keep_bed_hot
        obj.max_bed_hold = max_bed_hold
        obj.bed_heater_name = 'heater_bed'
        obj._bed_target = None
        obj._bed_applied = False
        obj._bed_hold_end = 0.
        obj._bed_timer = 'bed'
        obj._timer = 'poll'
        obj._armed = False
        obj._last_saved = None
        obj._load_state = lambda: state
        obj._write_state = self.written.append
        self.obj = obj
        obj._handle_ready()
        return obj

    def interrupted(self, **extra):
        state = {'in_progress': True, 'filename': 'a.gcode', 'file_position': 10,
                 'file_size': 100, 'heater_targets': {'heater_bed': 60.}}
        state.update(extra)
        return state

    def tick(self):
        return self.obj._hold_bed(self.reactor.now)

    def test_off_by_default_in_config(self):
        printer = types.SimpleNamespace(
            get_reactor=lambda: types.SimpleNamespace(register_timer=lambda cb: cb),
            lookup_object=lambda name: types.SimpleNamespace(register_command=lambda *a, **k: None),
            register_event_handler=lambda *a: None)
        config = types.SimpleNamespace(
            error=ValueError, get_printer=lambda: printer,
            get=lambda option, default=None: '/tmp/plr-test.json' if option == 'state_path' else default,
            getfloat=lambda option, default, **kw: default,
            getboolean=lambda option, default: default,
            getlist=lambda option, default: default)
        obj = plr.PowerLossRecovery(config)
        self.assertFalse(obj.keep_bed_hot)
        self.assertEqual(obj.max_bed_hold, 1800.)

    def test_no_hold_when_off(self):
        self.setup(self.interrupted(), keep_bed_hot=False)
        self.assertNotIn('bed', self.reactor.timers)
        self.assertEqual(self.heater.target, 0.)

    def test_hold_heats_and_yields_to_a_lower_target(self):
        self.setup(self.interrupted())
        self.assertEqual(self.reactor.timers.get('bed'), Reactor.NOW)
        self.assertEqual(self.tick(), self.reactor.now + 15.)
        self.assertEqual(self.heater.target, 60.)
        self.heater.set_temp(0.)    # M140 S0, TURN_OFF_HEATERS, idle_timeout
        self.assertEqual(self.tick(), Reactor.NEVER)
        self.assertEqual(self.heater.target, 0.)
        self.assertIsNone(self.obj._bed_target)

    def test_hold_ends_after_max_bed_hold(self):
        self.setup(self.interrupted(), max_bed_hold=600.)
        self.tick()
        self.reactor.now += 599.
        self.assertEqual(self.tick(), self.reactor.now + 15.)
        self.reactor.now += 2.
        self.assertEqual(self.tick(), Reactor.NEVER)
        self.assertEqual(self.heater.target, 0.)

    def test_no_hold_after_a_shutdown(self):
        self.setup(self.interrupted(shutdown=True))
        self.assertNotIn('bed', self.reactor.timers)
        self.assertEqual(self.heater.target, 0.)
        self.assertTrue(self.obj.pending.get('in_progress'))   # still offered

    def test_shutdown_mid_print_marks_the_state(self):
        obj = self.setup(None)
        obj._handle_shutdown()             # not printing: nothing to mark
        self.assertEqual(self.written, [])
        obj._armed = True
        obj._last_saved = self.interrupted()
        obj._handle_shutdown()
        self.assertTrue(self.written[-1]['shutdown'])
        self.assertTrue(self.written[-1]['in_progress'])
        self.assertNotIn('shutdown', self.interrupted())


if __name__ == '__main__':
    unittest.main()
