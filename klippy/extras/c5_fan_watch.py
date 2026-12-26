# Creator 5 fan speed watch: warns when a fan stops, turns the chamber heater
# off when its fan stops, and pauses when the mainboard overheats without one
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

CHECK_TIME = 1.0
# Fans whose speed signal has worked on this printer
SEEN_VARIABLE = "c5_fan_speed_seen"


class WatchedFan:
    def __init__(self, name, label):
        self.name, self.label = name, label
        self.fan = None
        self.rpm = None
        self.on_since = self.slow_since = None
        self.stopped = False


class C5FanWatch:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.enabled = config.getboolean("enabled", True)
        self.fans = [WatchedFan(name, label) for name, label in
                     config.getlists("fans", seps=(",", "\n"), count=2)]
        # Below min_speed a fan may stand still without anything being wrong
        self.min_speed = config.getfloat("min_speed", 0.3, above=0.0,
                                         maxval=1.0)
        self.min_rpm = config.getfloat("min_rpm", 300.0, above=0.0)
        self.spinup_time = config.getfloat("spinup_time", 5.0, minval=1.0)
        self.stop_time = config.getfloat("stop_time", 3.0, minval=1.0)
        self.heater_name = config.get("heater", None)
        self.heater_fan = config.get("heater_fan", None)
        self.pause_fan = config.get("pause_fan", None)
        self.pause_sensor = config.get("pause_sensor", None)
        self.pause_temp = config.getfloat("pause_temp", 80.0, above=0.0)
        self.heater = self.sensor = self.variables = self.print_stats = None
        self.seen = []
        self.paused = False
        self.printer.register_event_handler("klippy:connect", self._connect)
        self.printer.register_event_handler("klippy:ready", self._ready)
        self.gcode.register_command("C5_FAN_WATCH", self.cmd_C5_FAN_WATCH,
                                    desc=self.cmd_C5_FAN_WATCH_help)

    def _connect(self):
        # One list covers both models, so a fan this printer lacks is skipped
        for f in self.fans:
            f.fan = self.printer.lookup_object(f.name, None)
        self.fans = [f for f in self.fans if f.fan is not None]
        if self.heater_name:
            self.heater = self.printer.lookup_object("heaters").heaters.get(
                self.heater_name)
        if self.pause_sensor:
            self.sensor = self.printer.lookup_object(self.pause_sensor, None)
        self.print_stats = self.printer.lookup_object("print_stats", None)
        self.variables = self.printer.lookup_object("save_variables", None)
        if self.variables is not None:
            self.seen = list(self.variables.allVariables.get(
                SEEN_VARIABLE, []))

    def _ready(self):
        self.reactor.register_timer(self._check, self.reactor.NOW)

    def _save_seen(self):
        if self.variables is None:
            return
        gcmd = self.gcode.create_gcode_command(
            "SAVE_VARIABLE", "SAVE_VARIABLE",
            {"VARIABLE": SEEN_VARIABLE, "VALUE": repr(self.seen)})
        self.variables.cmd_SAVE_VARIABLE(gcmd)

    def _check(self, eventtime):
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        for f in self.fans:
            self._check_fan(f, eventtime)
        self._check_overheat(eventtime)
        return eventtime + CHECK_TIME

    def _check_fan(self, f, eventtime):
        status = f.fan.get_status(eventtime)
        f.rpm = status["rpm"]
        if f.rpm is None:
            return
        if status["speed"] < self.min_speed:
            f.on_since = f.slow_since = None
            return
        if f.on_since is None:
            f.on_since = eventtime
        if f.rpm >= self.min_rpm:
            f.slow_since = None
            if f.name not in self.seen:
                self.seen.append(f.name)
                self._save_seen()
            if f.stopped:
                f.stopped = False
                self.gcode.respond_info("%s is running again" % (f.label,))
            return
        if f.slow_since is None:
            f.slow_since = eventtime
        if (not self.enabled or f.name not in self.seen
                or eventtime - f.on_since < self.spinup_time
                or eventtime - f.slow_since < self.stop_time):
            return
        if (f.name == self.heater_fan and self.heater is not None
                and self.heater.target_temp):
            message = "%s stopped, so the chamber heater was turned off" % (
                f.label,)
            self.heater.stop(message)
        elif not f.stopped:
            message = "%s stopped" % (f.label,)
        else:
            return
        f.stopped = True
        self._warn(message)

    def _check_overheat(self, eventtime):
        if self.sensor is None:
            return
        temp = self.sensor.get_status(eventtime).get("temperature", 0.0)
        if temp < self.pause_temp - 5.0:
            self.paused = False
        if (self.paused or temp < self.pause_temp or not self.enabled
                or not any(f.stopped for f in self.fans
                           if f.name == self.pause_fan)
                or self.print_stats is None
                or self.print_stats.get_status(eventtime)["state"]
                != "printing"):
            return
        self.paused = True
        self._warn("The mainboard is %.0f C and its fan stopped, pausing"
                   % (temp,))
        self.reactor.register_callback(self._pause)

    def _pause(self, eventtime):
        try:
            self.gcode.run_script("PAUSE")
        except self.gcode.error as e:
            self.gcode.respond_raw("!! Fan watch: pause failed: %s" % (e,))

    def _warn(self, message):
        logging.warning("c5_fan_watch: %s", message)
        self.gcode.respond_raw("!! %s" % (message,))
        for line in ("prompt_begin Fan problem", "prompt_text " + message,
                     "prompt_footer_button OK|RESPOND TYPE=command "
                     "MSG=action:prompt_end", "prompt_show"):
            self.gcode.respond_raw("// action:" + line)

    def _state(self, f):
        if f.rpm is None:
            return "no_signal"
        if f.stopped:
            return "stopped"
        return "ok" if f.name in self.seen else "not_seen"

    def get_status(self, eventtime):
        return {"enabled": self.enabled,
                "fans": {f.name: self._state(f) for f in self.fans}}

    cmd_C5_FAN_WATCH_help = (
        "Show the fan speeds; ENABLE=0/1 turns the warnings off or on until "
        "restart, FORGET=1 learns again which fans have a speed signal")

    def cmd_C5_FAN_WATCH(self, gcmd):
        self.enabled = bool(gcmd.get_int("ENABLE", int(self.enabled),
                                         minval=0, maxval=1))
        if gcmd.get_int("FORGET", 0):
            self.seen = []
            for f in self.fans:
                f.stopped = False
            self._save_seen()
        notes = {"no_signal": "needs newer board firmware",
                 "not_seen": "no speed signal seen yet",
                 "stopped": "STOPPED"}
        lines = ["Fan watch is %s" % ("on" if self.enabled else "off",)]
        for f in self.fans:
            note = notes.get(self._state(f))
            lines.append("%s: %s%s" % (
                f.label, "-" if f.rpm is None else "%.0f rpm" % (f.rpm,),
                " (%s)" % (note,) if note else ""))
        gcmd.respond_info("\n".join(lines))


def load_config(config):
    return C5FanWatch(config)
