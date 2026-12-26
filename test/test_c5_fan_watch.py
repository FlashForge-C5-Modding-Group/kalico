import importlib.util
import types
import unittest
from pathlib import Path

PATH = (Path(__file__).resolve().parents[1]
        / 'klippy' / 'extras' / 'c5_fan_watch.py')
spec = importlib.util.spec_from_file_location('c5_fan_watch', PATH)
MODULE = importlib.util.module_from_spec(spec)
spec.loader.exec_module(MODULE)

HEAT, BOARD, GONE = 'heat_fan', 'board_fan', 'missing_fan'


class FakeFan:
    def __init__(self):
        self.speed, self.rpm = 0., 0.

    def get_status(self, eventtime):
        return {'speed': self.speed, 'rpm': self.rpm}


class FakeHeater:
    def __init__(self):
        self.target_temp, self.stop_reason = 0., None

    def stop(self, reason):
        self.target_temp, self.stop_reason = 0., reason


class FakeVariables:
    def __init__(self, seen):
        self.allVariables = {MODULE.SEEN_VARIABLE: seen} if seen else {}
        self.saved = []

    def cmd_SAVE_VARIABLE(self, params):
        self.saved.append(params['VALUE'])


class FakeGcode:
    error = RuntimeError

    def __init__(self):
        self.lines, self.scripts = [], []

    def register_command(self, name, func, desc=None):
        pass

    def respond_raw(self, msg):
        self.lines.append(msg)

    respond_info = respond_raw

    def run_script(self, script):
        self.scripts.append(script)

    def create_gcode_command(self, command, line, params):
        return params


class FakeConfig:
    def __init__(self, printer):
        self.printer = printer
        self.values = {'heater': 'chamber_heater', 'heater_fan': HEAT,
                       'pause_fan': BOARD, 'pause_sensor': 'sensor'}

    def get_printer(self):
        return self.printer

    def getlists(self, name, **kw):
        return [(HEAT, 'Heater fan'), (BOARD, 'Board fan'), (GONE, 'Gone')]

    def get(self, name, default=None):
        return self.values.get(name, default)

    getfloat = getboolean = lambda self, name, default, **kw: (
        self.values.get(name, default))


class FanWatchTest(unittest.TestCase):
    def make(self, seen=(HEAT, BOARD)):
        self.gcode, self.heater = FakeGcode(), FakeHeater()
        self.temp, self.state, self.time = 40., 'printing', 0.
        self.vars = FakeVariables(list(seen))
        self.heat, self.board = FakeFan(), FakeFan()
        status = types.SimpleNamespace
        objects = {
            'gcode': self.gcode, HEAT: self.heat, BOARD: self.board,
            'heaters': status(heaters={'chamber_heater': self.heater}),
            'sensor': status(get_status=lambda e: {'temperature': self.temp}),
            'print_stats': status(get_status=lambda e: {'state': self.state}),
            'save_variables': self.vars}
        reactor = status(NOW=0., NEVER=1e9, monotonic=lambda: self.time,
                         register_callback=lambda cb: cb(self.time))
        printer = status(
            get_reactor=lambda: reactor, is_shutdown=lambda: False,
            lookup_object=lambda name, default=None: objects.get(
                name, default),
            register_event_handler=lambda *a: None)
        self.watch = MODULE.C5FanWatch(FakeConfig(printer))
        self.watch._connect()

    def run_for(self, seconds):
        for _ in range(seconds):
            self.time = self.watch._check(self.time)

    def warnings(self):
        return [l for l in self.gcode.lines if l.startswith('!!')]

    def test_stopped_heater_fan_turns_heater_off(self):
        self.make()
        self.heater.target_temp, self.heat.speed = 50., .9
        self.heat.rpm = 5000.
        self.run_for(20)
        self.assertEqual(self.warnings(), [])
        self.heat.rpm = 0.
        self.run_for(3)
        self.assertEqual(self.heater.target_temp, 50.)
        self.run_for(1)
        self.assertEqual(self.heater.target_temp, 0.)
        self.assertIn('chamber heater was turned off', self.heater.stop_reason)
        self.assertEqual(len(self.warnings()), 1)
        # Turned on again with the fan still dead: off again
        self.heat.speed = 0.
        self.run_for(5)
        self.heater.target_temp, self.heat.speed = 50., .9
        self.run_for(6)
        self.assertEqual(self.heater.target_temp, 0.)
        self.assertEqual(len(self.warnings()), 2)

    def test_fan_dead_from_the_start(self):
        self.make()
        self.heater.target_temp, self.heat.speed = 50., .9
        self.run_for(5)
        self.assertEqual(self.warnings(), [])
        self.run_for(1)
        self.assertEqual(self.heater.target_temp, 0.)

    def test_never_seen_signal_is_not_a_failure(self):
        self.make(seen=())
        self.heater.target_temp, self.heat.speed = 50., .9
        self.run_for(60)
        self.assertEqual((self.warnings(), self.heater.target_temp), ([], 50.))
        self.heat.rpm = 5000.
        self.run_for(2)
        self.assertEqual(self.vars.saved, [repr([HEAT])])
        self.heat.rpm = 0.
        self.run_for(4)
        self.assertEqual(self.heater.target_temp, 0.)

    def test_old_firmware_and_slow_fans_are_ignored(self):
        self.make()
        self.heater.target_temp = 50.
        self.heat.speed, self.heat.rpm = .9, None
        self.board.speed = .2
        self.run_for(60)
        self.assertEqual((self.warnings(), self.heater.target_temp), ([], 50.))

    def test_board_fan_warns_once_and_pauses_only_when_hot(self):
        self.make()
        self.board.speed = 1.
        self.run_for(60)
        self.assertEqual(len(self.warnings()), 1)
        self.assertEqual(self.gcode.scripts, [])
        self.temp = 81.
        self.run_for(30)
        self.assertEqual(self.gcode.scripts, ['PAUSE'])
        self.board.rpm, self.temp = 7000., 60.
        self.run_for(1)
        self.assertIn('Board fan is running again', self.gcode.lines)
        self.temp = 90.
        self.run_for(10)
        self.assertEqual(self.gcode.scripts, ['PAUSE'])

    def test_no_pause_when_not_printing(self):
        self.make()
        self.board.speed, self.temp, self.state = 1., 90., 'standby'
        self.run_for(30)
        self.assertEqual(self.gcode.scripts, [])


if __name__ == '__main__':
    unittest.main()
