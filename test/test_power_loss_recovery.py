"""Power-loss recovery keeps the macro variables a resume needs (notower)."""

import collections
import importlib
import io
import json
import types
import unittest
from unittest import mock

plr = importlib.import_module('klippy.extras.power_loss_recovery')
virtual_sdcard = importlib.import_module('klippy.extras.virtual_sdcard')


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
    obj._printing, obj._taken_at, obj._bed_moved = [], None, False
    obj._watch_lines = lambda callback: callback and obj.snapshots.append(obj.now)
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
        obj.now = 1.
        obj._poll(1.)
        self.assertEqual(obj.snapshots, [])
        afc.position_saved = False
        obj.now = 2.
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


Position = collections.namedtuple('Position', 'x y z e')


class Print:
    """A sliced file through the real SD card loop, with a toolhead that runs
    AHEAD seconds behind what is read from the file, as Klipper's does."""
    AHEAD = 2.

    def __init__(self, lines):
        self.now, self.end, self.planned = 0., 1., Position(0., 0., 0., 0.)
        self.done = [(0., self.planned)]  # (time the nozzle gets there, where)
        self.saved = [(0., None)]  # (time of the write, state)
        self.queue, self.pos_after = [], {}
        text = '\n'.join(lines) + '\n'
        sd = virtual_sdcard.VirtualSD.__new__(virtual_sdcard.VirtualSD)
        sd.__dict__.update(
            current_file=io.TextIOWrapper(io.BytesIO(text.encode()), newline=''),
            file_position=0, next_file_position=0, file_size=len(text), after_line=None,
            auto_creator5_start=False, creator5_start_done=False, creator5_stop_done=False,
            cancelled_work=False, creator5_preloaded_definitions=set(), creator5_by_object=False,
            creator5_max_z=0., must_pause_work=False, cmd_from_sd=False, work_timer=object(),
            skip_moves=None, _in_worker_script=False, on_error_gcode=mock.Mock())
        sd.reactor = types.SimpleNamespace(
            NOW=0., NEVER=9e9, monotonic=lambda: self.now, pause=self.pause,
            unregister_timer=lambda timer: None)
        sd.gcode = mock.Mock(error=RuntimeError, run_script=self.run)
        sd.gcode.get_mutex.return_value.test.return_value = False
        sd.print_stats = mock.Mock()
        sd.get_status = lambda e: {'file_position': sd.file_position, 'file_size': sd.file_size}
        self.sd = sd
        toolhead = types.SimpleNamespace(
            lookahead=types.SimpleNamespace(get_last=lambda: self.queue[-1] if self.queue else None),
            check_busy=lambda e: (self.end, e, e >= self.end),
            register_lookahead_callback=lambda callback: callback(self.end),
            get_position=lambda: [*self.planned])
        gcode_move = types.SimpleNamespace(get_status=lambda e=None: {
            'position': self.planned, 'gcode_position': self.planned, 'speed_factor': 1.,
            'extrude_factor': 1., 'absolute_coordinates': True, 'absolute_extrude': False})
        stats = {'state': 'printing', 'filename': 'a.gcode', 'info': {}}
        obj = self.plr = plr.PowerLossRecovery.__new__(plr.PowerLossRecovery)
        obj.printer = Objects(virtual_sdcard=sd, toolhead=toolhead, gcode_move=gcode_move,
                              print_stats=types.SimpleNamespace(get_status=lambda e: stats))
        obj.reactor = sd.reactor
        obj.toolchanger_name, obj.save_interval, obj.macro_variables = 'none', 10., []
        obj.pending = obj._last_snapshot = obj._taken_at = None
        obj._printing = []
        obj._armed, obj._arm_next_print, obj._bed_moved = False, True, False
        obj._last_state, obj._saved_mesh = 'standby', (None, None)
        obj._write_state = lambda state: self.saved.append((self.now, json.loads(json.dumps(state))))
        self.poll_at = 0.
        sd.work_handler(0.)
        while self.now < self.end:
            self.pause(self.now + .1)

    def pause(self, until):
        self.now = max(self.now + .001, until)
        while self.poll_at <= self.now:
            self.poll_at = self.plr._poll(self.now)

    def run(self, line):
        if not line.startswith('G1'):
            return
        words = {word[0]: float(word[1:]) for word in line.split()[1:]}
        old = self.planned
        new = Position(words.get('X', old.x), words.get('Y', old.y), words.get('Z', old.z),
                       old.e + words.get('E', 0.))
        # Half a line is planned, then the loop waits for room, in the middle of it
        self.planned = new
        while self.end - self.now > self.AHEAD:
            self.pause(self.now + .05)
        length = max(abs(a - b) for a, b in zip(new, old))
        self.end = max(self.end, self.now + .1) + length / 50.
        self.queue = [types.SimpleNamespace(axes_d=[b - a for a, b in zip(old, new)])]
        self.done.append((self.end, new))
        self.pos_after[self.sd.next_file_position] = new

    def nozzle(self, time):
        return [where for at, where in self.done if at <= time][-1]


def sliced(layers, hops=True, sides=8):
    lines = []
    for layer in range(1, layers + 1):
        z = .2 * layer
        lines += [';LAYER_CHANGE', 'G1 Z%.2f' % z]
        for side in range(sides):
            lines.append('G1 X%d Y%d E2' % (side % 2 * 40, side * 4))
            if hops:
                lines += ['G1 E-1', 'G1 Z%.2f' % (z + .4), 'G1 X%d' % (20 - side), 'G1 Z%.2f' % z, 'G1 E1']
    return lines


class PowerCutTests(unittest.TestCase):
    def cut_everywhere(self, run):
        late = []
        for step in range(int(run.end * 10)):
            time = step / 10.
            state = [state for at, state in run.saved if at <= time][-1]
            if state is None or not state['in_progress']:
                continue
            nozzle = run.nozzle(time)
            # Nothing is skipped: what the file goes on with wasn't printed yet,
            # or is printed twice
            self.assertLessEqual(state['position'][3], max(w.e for at, w in run.done if at <= time) + 1e-6)
            # It goes on at the end of the line before that place in the file
            self.assertEqual(tuple(state['position']), tuple(run.pos_after[state['file_position']]))
            # Never the height of a hop
            self.assertAlmostEqual(state['toolhead_z'] / .2, round(state['toolhead_z'] / .2), 5)
            late.append((nozzle.z - state['toolhead_z'], time))
        return late

    def test_what_is_saved_matches_the_print(self):
        run = Print(sliced(25))
        late = self.cut_everywhere(run)
        self.assertGreater(len(late), 300)
        # The saved height is never above the bed's real one, and the layer's
        # own soon after it changed
        self.assertTrue(all(off > -.001 for off, time in late))
        wrong = [time for off, time in late if off > .001 and abs(off - .4) > .001]
        self.assertLess(len(wrong) / len(late), .25)  # with layers of 7 seconds

    def test_saves_are_few(self):
        for layers, sides in ((6, 120), (60, 2)):
            run = Print(sliced(layers, sides=sides))
            self.assertLess(len(run.saved), run.end / 3. + 3)
            self.assertGreater(len(run.saved), run.end / 14.)

    def test_nothing_is_watched_between_saves(self):
        run = Print(sliced(3, hops=False))
        run.plr._taken_at = run.now
        run.plr._watch_lines(run.plr._after_line)
        run.queue = [types.SimpleNamespace(axes_d=[1., 0., 0., 1.])]
        run.sd.after_line()  # the save wasn't due after all
        self.assertIsNone(run.sd.after_line)

    def test_a_dropped_move_does_not_end_the_saving(self):
        obj = poller('printing', Toolhead(1.))
        obj._printing, obj._taken_at, obj.now = [{'state': {}, 'time': None, 'taken': 1.}], 1., 30.
        obj._poll(30.)
        self.assertEqual((obj._printing, obj.snapshots, obj.written), ([], [30.], []))

    def test_an_error_while_saving_leaves_the_print_alone(self):
        run = Print(sliced(1))
        run.plr._snapshot = mock.Mock(side_effect=KeyError('x'))
        run.plr._taken_at = None
        run.plr._watch_lines(run.plr._after_line)
        run.queue = [types.SimpleNamespace(axes_d=[1., 0., 0., 1.])]
        with self.assertLogs(level='ERROR'):
            run.sd.after_line()
        self.assertIsNone(run.sd.after_line)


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

    def test_the_print_can_be_resumed_again_after_a_second_cut(self):
        toolhead = Toolhead(1.25)
        obj = recoverer(150., toolhead)
        obj.printer.objects['gcode_move'] = types.SimpleNamespace(get_status=lambda e: {
            'position': [0.] * 4, 'gcode_position': [0.] * 4})
        obj.printer.objects['print_stats'] = mock.Mock(
            get_status=lambda e: {'state': 'standby'})
        obj.printer.objects['virtual_sdcard'] = mock.Mock(sdcard_dirname='/gcodes')
        obj.printer.objects['heaters'] = types.SimpleNamespace(
            get_status=lambda e: {'available_heaters': []})
        obj.reactor.update_timer, obj.reactor.NEVER = (lambda timer, when: None), 9e9
        obj.min_z_clearance, obj.home_delay, obj._bed_timer = 5., 0., None
        obj.toolchanger_name = 'none'
        obj.pending = {'in_progress': True, 'filename': 'a.gcode', 'file_position': 50,
                       'position': [1., 2., 1.2, 3.], 'toolhead_z': 1.25}
        with mock.patch.object(plr.os.path, 'isfile', return_value=True), \
                mock.patch.object(plr.os.path, 'getsize', return_value=100):
            obj.cmd_RECOVER_PRINT(mock.Mock(error=RuntimeError))
        self.assertEqual(obj.gcode.lines[-1], 'M24')
        last = obj.written[-1]
        self.assertEqual((last['in_progress'], last['file_position'], last['toolhead_z']),
                         (True, 50, 1.25))
        self.assertIs(obj._last_snapshot, last)
        self.assertIsNone(obj.pending)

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
