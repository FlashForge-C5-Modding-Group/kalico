import unittest
from unittest.mock import Mock

from klippy.extras.c5_board_fans import C5BoardFans
from klippy.extras.fan import Fan
from klippy.extras.fan_generic import PrinterFanGeneric
from klippy.extras.output_pin import GCodeRequestQueue
from klippy.extras.temperature_sensor import PrinterSensorGeneric


class ToolheadCoolingTest(unittest.TestCase):
    def setUp(self):
        config = Mock()
        config.getfloat.side_effect = lambda name, default, **limits: default
        self.controller = C5BoardFans(config)

        self.fan = Fan.__new__(Fan)
        self.fan.last_req_value = self.fan.last_fan_value = 0.
        self.fan.last_pwm_value = self.fan.speed_floor = 0.
        self.fan.min_power = 0.
        self.fan.max_power = 1.
        self.fan.kick_start_time = .1
        self.fan.enable_pin = None
        self.fan.tachometer = Mock()
        self.fan.tachometer.get_status.return_value = {"rpm": None}
        self.fan.mcu_fan = Mock()
        queue = self.fan.gcrq = GCodeRequestQueue.__new__(GCodeRequestQueue)
        queue.printer = queue.mcu = queue.motion_queuing = Mock()
        queue.rqueue = []
        queue.next_min_flush_time = 0.
        queue.callback = self.fan._apply_speed
        queue.mcu.estimated_print_time.return_value = 0.
        queue.printer.get_reactor.return_value.monotonic.return_value = 0.
        queue.mcu.min_schedule_time.return_value = 0.
        queue.toolhead = Mock()
        queue.toolhead.register_lookahead_callback.side_effect = (
            lambda callback: callback(queue.next_min_flush_time + 1.))

        self.generic = PrinterFanGeneric.__new__(PrinterFanGeneric)
        self.generic.fan = self.fan
        self.sensor = PrinterSensorGeneric.__new__(PrinterSensorGeneric)
        self.sensor.reactor = Mock()
        self.sensor.last_sample_time = None
        self.sensor.last_temp = 0.
        self.sensor.min_temp = -10.
        self.sensor.max_temp = 125.
        self.sensor.measured_min = float("inf")
        self.sensor.measured_max = float("-inf")
        self.controller.toolhead_fan = self.fan
        self.controller.toolhead_sensor = self.sensor

    def sample(self, temperature, now=10.):
        self.sensor.reactor.monotonic.return_value = now
        self.sensor.temperature_callback(0., temperature)
        self.controller._check_toolhead(now)

    def queue_speed(self, speed):
        # M106 and M107 both forward a duty to this generic fan handler.
        command = Mock()
        command.get_float.return_value = speed
        command.get.return_value = None
        self.generic.cmd_SET_FAN_SPEED(command)

    def flush_commands(self):
        self.fan.gcrq._flush_notification(float("inf"), float("inf"))

    def command_speed(self, speed):
        self.queue_speed(speed)
        self.flush_commands()

    def test_temperature_transitions(self):
        for temp, duty in ((69., 0.), (70., .5), (77.5, .75),
                           (85., 1.), (90., 1.)):
            with self.subTest(temperature=temp):
                self.sample(temp)
                self.assertEqual(self.fan.last_pwm_value, duty)

    def test_hysteresis_and_cooldown_after_fan_off(self):
        self.sample(68.)
        self.assertEqual(self.fan.last_pwm_value, 0.)
        self.command_speed(.8)
        self.sample(80.)
        self.command_speed(0.)
        self.sample(68.)
        self.assertEqual(self.fan.last_pwm_value, .5)
        self.sample(65.)
        self.assertEqual(self.fan.last_pwm_value, 0.)
        self.sample(69.)
        self.assertEqual(self.fan.last_pwm_value, 0.)

    def test_slicer_can_raise_speed_and_saved_request_is_restored(self):
        self.sample(70.)
        self.command_speed(204 / 255)
        self.assertEqual(self.fan.last_pwm_value, .8)
        self.command_speed(51 / 255)
        self.assertEqual(self.fan.last_pwm_value, .5)
        self.assertEqual(self.generic.get_status(0.)["speed"], .2)
        self.sample(64.)
        self.assertEqual(self.fan.last_pwm_value, .2)

    def test_queued_fan_off_cannot_bypass_new_floor(self):
        self.command_speed(.8)
        self.queue_speed(0.)
        self.sample(70.)
        self.flush_commands()
        self.assertEqual(self.fan.last_pwm_value, .5)
        self.sample(64.)
        self.assertEqual(self.fan.last_pwm_value, 0.)

    def test_missing_stale_and_invalid_samples_fail_high(self):
        self.controller._check_toolhead(0.)
        self.assertEqual(self.fan.last_pwm_value, 1.)
        self.sample(60.)
        self.assertEqual(self.fan.last_pwm_value, 0.)
        self.controller._check_toolhead(12.9)
        self.assertEqual(self.fan.last_pwm_value, 0.)
        self.controller._check_toolhead(13.)
        self.assertEqual(self.fan.last_pwm_value, 1.)
        self.command_speed(0.)
        self.assertEqual(self.fan.last_pwm_value, 1.)
        self.sample(61., 14.)
        self.assertEqual(self.fan.last_pwm_value, 0.)
        for temp in (float("nan"), float("inf"), 126., -11.):
            with self.subTest(temperature=temp):
                self.sample(temp, 15.)
                self.assertEqual(self.fan.last_pwm_value, 1.)
                self.assertIsNone(self.controller.toolhead_temperature)
                self.sample(61., 16.)
                self.assertEqual(self.fan.last_pwm_value, 0.)
