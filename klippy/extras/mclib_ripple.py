# Torque ripple calibration for the Creator 5 mclib X/Y motors
#
# The coherent multi-pass measurement, the noise level at half orders, the
# speed sweep and the choice of calibration speeds are adapted from
# phase_calibrate.py and motor_harmonics.py in justinh-rahb/u1-klipper
# (Copyright (C) 2026  Asmund Collin <aakjaergaard@gmail.com>, GPLv3).
#
# Copyright (C) 2026
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import cmath, logging, math, os, re, time

import numpy as np

from . import mclib as mclib_mod

# corexy: stepper_x is X+Y, stepper_y is X-Y
MOTOR_PATH = {'stepper_x': (1., 1.), 'stepper_y': (1., -1.)}
MAX_HZ = 700.
# Only harmonics well below Nyquist: the accelerometer filters near it
MAX_FREQ_RATIO = .4
MIN_WINDOW_CYCLES = 5
MIN_MOTOR_SPEED, MAX_MOTOR_SPEED = 5., 150.
# Good corrections on the Creator 5 stay under 0.05 A; anything larger is a
# bad fit, and too much current at a high harmonic grinds the motor
MAX_AMP = 0.06
# A point is only kept if it takes off this share of the vibration
MIN_GAIN = 0.2
# A probe must move the vibration this far above the noise to trust the fit
MIN_PROBE_SNR = 2.
# Sweep: a harmonic shows where it is this many times its noise level
MIN_SNR = 3.
MAX_POINTS = 6
# Quick sweep before calibrating: this many speeds, evenly spread on a log
# scale over `sweep`, one pass each
SWEEP_POINTS = 20
HARMONIC_COUNT = 8
# Delay fit: candidate current loop delays (s), and how much a fit must
# tighten the corrections across speeds to replace the current delay
DELAY_RANGE, DELAY_STEP = (0., 400e-6), 2e-6
MIN_DELAY_GAIN = 0.2
# Captures taken before giving up when the accelerometer keeps dropping
# samples
CAPTURE_TRIES = 3
# One correction per harmonic and direction from all speeds (FIT=AUTO): a
# speed's correction agrees with the pooled one when it's within FIT_SIGMAS
# of its own uncertainty, or within FIT_REL of the size for very sure points
FIT_SIGMAS = 3.
FIT_REL = 0.1
# The held-back check speed sends a harmonic back to per-speed points when
# the pooled value leaves this much more vibration there
CHECK_MARGIN = 0.1
FITS = ('AUTO', 'ONE', 'SPEEDS')
# A new set replaces the saved one when it wins both alternating pairs and
# its average is at least this much lower
KEEP_GAIN = 0.05


# A new set must also beat the old by this many times the noise of the
# difference (from how far each set's two readings differ)
KEEP_SIGMAS = 2.


def window_slice(times, begin, end):
    return slice(np.searchsorted(times, begin, side='left'),
                 np.searchsorted(times, end, side='right'))


def samples_ok(t, begin, end):
    """Whether the samples t of the window begin..end cover at least 90% of
    it with no hole: a dropped batch shows up as one step more than 3 times
    the usual spacing. Windows too short to judge pass (they're refused
    later for being short)."""
    if len(t) < 2:
        return True
    if t[-1] - t[0] < 0.9 * (end - begin):
        return False
    steps = np.diff(t)
    return steps.max() <= 3. * np.median(steps)


def pool_corrections(points):
    """One correction from per-speed ones [(c, sigma)], weighted by
    1/sigma^2, and whether every point agrees with it (see FIT_SIGMAS)."""
    weights = [1. / max(s, 1e-12) ** 2 for _, s in points]
    mean = sum(w * c for (c, _), w in zip(points, weights)) / sum(weights)
    agree = all(abs(c - mean) <= max(FIT_SIGMAS * s, FIT_REL * abs(mean))
                for c, s in points)
    return mean, agree


def check_speed(speeds):
    """A speed the fit doesn't see, to check it on: the middle (on a log
    scale) of the widest gap between the calibrated speeds."""
    s = sorted(speeds)
    if len(s) < 2:
        return None
    a, b = max(zip(s, s[1:]), key=lambda p: p[1] / p[0])
    return round(math.sqrt(a * b), 1)


def keep_new(old, new, noise=0., min_gain=KEEP_GAIN):
    """Readings taken old, new, new, old: the new set wins only if it beats
    the old reading next to it both times, its average is min_gain lower and
    the difference of the sums is KEEP_SIGMAS times its noise (noise: the
    noise of one reading), so one lucky or unlucky reading doesn't decide."""
    gap = sum(old) - sum(new)
    return (new[0] < old[0] and new[1] < old[1]
            and sum(new) <= (1. - min_gain) * sum(old)
            and gap >= KEEP_SIGMAS * 2. * noise)


def reading_noise(sets):
    """{(k, direction): run-to-run noise of one reading}, pooled from the
    two readings each of the sets ({key: [first, second]} each). The
    half-order noise doesn't stand in for it: what sits there comes back the
    same every run."""
    pairs = {}
    for readings in sets:
        for key, (a, b) in readings.items():
            pairs.setdefault(key, []).append(.5 * (a - b) ** 2)
    return {key: math.sqrt(sum(v) / len(v)) for key, v in pairs.items()}


def choose_tables(ks, old, new, off, same_delay, noise=None, saved=None):
    """Per harmonic ('old' or 'new', directions to turn off), from readings
    {(k, direction): [first, second]} taken old, new, off, off, new, old
    (missing = not measured) and noise {(k, direction): noise of one
    reading} (missing = none). Harmonics are measured at their own
    frequencies in the same captures, so each is judged alone and a harmful
    one can't ride along with the rest; a direction whose correction leaves
    more than none is turned off. Old tables only fit their own delay: when
    the delay changed, old or new is chosen for the whole set first. Only
    harmonics in saved (default all) have an old table; the others ran on
    the stock damping, which was never fitted to this motor with this
    firmware, so it never wins over a new table."""
    noise = noise or {}
    saved = set(ks if saved is None else saved)

    def total(r, keys):
        return [sum(r[key][i] for key in keys) for i in (0, 1)]

    def sigma(keys):
        return math.sqrt(sum(noise.get(key, 0.) ** 2 for key in keys))
    pick = None
    both = [key for key in new if key in old and key[0] in saved]
    if not saved:
        pick = 'new'
    elif not same_delay and both:
        pick = ('new' if keep_new(total(old, both), total(new, both),
                                  sigma(both)) else 'old')
    out = {}
    for k in ks:
        keys = [(k, d) for d in (0, 1) if (k, d) in old and (k, d) in new]
        base = pick or ('new' if k not in saved
                        or keys and keep_new(total(old, keys),
                                             total(new, keys), sigma(keys))
                        else 'old')
        kept = new if base == 'new' else old
        offs = {d for d in (0, 1) if (k, d) in kept and (k, d) in off
                and keep_new(kept[(k, d)], off[(k, d)], sigma([(k, d)]))}
        out[k] = (base, offs)
    return out


def without(table, offs):
    """table with the directions in offs corrected by nothing. A missing
    table means stock damping, which can't be turned off one direction at a
    time, so it stays unless both go."""
    if len(offs) == 2:
        return [(mclib_mod.RIPPLE_FLAT_HZ, 0., 0., 0., 0.)]
    if not offs or not table:
        return table
    return [(p[0], 0. if 1 in offs else p[1], p[2],
             0. if 0 in offs else p[3], p[4]) for p in table]


def phase_amplitude(times, values, phase):
    """Complex amplitude per axis of values (samples x axes) along a known
    phase, with a Hann window weighted by the time each sample covers."""
    t = times - times[0]
    intervals = np.diff(t)
    covered = np.minimum(intervals, np.median(intervals))
    spacing = .5 * (np.append(covered, 0.) + np.insert(covered, 0, 0.))
    window = (.5 - .5 * np.cos(2. * math.pi * t / t[-1])) * spacing
    total = window.sum()
    centered = values - (window[:, None] * values).sum(axis=0) / total
    return 2. * (window[:, None] * centered
                 * np.exp(-1j * phase)[:, None]).sum(axis=0) / total


def _clamp(c):
    return c / abs(c) * MAX_AMP if abs(c) > MAX_AMP else c


def _step(c, vib, gain):
    """Correction that cancels vib (a complex vector per axis) given the
    response gain to a change of c: least squares over the axes."""
    return complex(_clamp(c - np.vdot(gain, vib) / np.vdot(gain, gain)))


def fit_response(points):
    """Vibration a + gain * c (complex vectors per axis) fitted by least
    squares to every measured [(c, vibration)]; needs two distinct c."""
    design = np.array([[1., c] for c, _ in points], complex)
    sol = np.linalg.lstsq(design, np.array([r for _, r in points]),
                          rcond=None)[0]
    return sol[0], sol[1]


def pick_speeds(rows, count):
    """Up to count speeds where the harmonics vibrate most, from sweep rows
    (speed, direction, harmonic, disp, noise): a speed scores the sum over
    its harmonics clearly above noise in both directions, the weaker
    direction counting. Picks are kept apart on a log scale so they spread
    over the peaks instead of all landing on one."""
    seen = {}
    for speed, d, k, disp, noise in rows:
        if disp >= MIN_SNR * noise:
            seen.setdefault(speed, {}).setdefault(k, {})[d] = disp
    score = {s: sum(min(by_d.values()) for by_d in by_k.values()
                    if len(by_d) == 2) for s, by_k in seen.items()}
    score = {s: v for s, v in score.items() if v > 0.}
    if not score:
        return []
    speeds = sorted({r[0] for r in rows})
    gap = math.log(speeds[-1] / speeds[0]) / (2. * count)
    picked = []
    for s in sorted(score, key=lambda s: (-score[s], s)):
        if len(picked) == count:
            break
        if all(abs(math.log(s / p)) >= gap for p in picked):
            picked.append(s)
    return sorted(picked)


class MCLibRipple:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.accel_chip = config.get('accel_chip', 'lis2dw')
        self.center = config.getfloatlist('center', (130., 130.), count=2)
        self.accel = config.getfloat('accel', 5000., above=0.)
        # Speeds calibrated at: up to `points` from a quick sweep, where the
        # harmonics vibrate most (as many as the mainboard's table holds:
        # the 4x-8x corrections change fast with speed). `speeds` (mm/s of
        # motor travel) is the fallback when nothing shows clearly above noise
        self.points = config.getint('points', MAX_POINTS, minval=2,
                                    maxval=MAX_POINTS)
        # How the speeds' corrections become a table (FIT on the command).
        # SPEEDS by default: on the test printer the check speed sent most
        # pooled harmonics back, they do change with speed there
        self.fit = config.getchoice('fit', {f.lower(): f for f in FITS},
                                    'speeds')
        self.speeds = config.getfloatlist('speeds', (8., 15., 30., 60., 120.))
        self.probe = config.getfloat('probe', 0.015, above=0., maxval=MAX_AMP)
        self.cruise_time = config.getfloat('cruise_time', .5, above=.1)
        # Moves averaged per measurement; each starts at the same motor
        # angle, so the vibration adds up and the noise averages out
        self.passes = config.getint('passes', 2, minval=1, maxval=10)
        self.sweep = config.getfloatlist('sweep', (10., 150., 10.), count=3)
        # Board fans held at one speed while measuring, so their vibration
        # doesn't change under the measurement (as for input shaper and VFA)
        self.fan_hold = config.getfloat('fan_hold', .5, minval=0., maxval=1.)
        self.fan_settle = config.getfloat('fan_settle', 3., minval=0.)
        for cmd, func, desc in (
                ('MCLIB_RIPPLE_CALIBRATE', self.cmd_CALIBRATE,
                 self.cmd_CALIBRATE_help),
                ('MCLIB_RIPPLE_MEASURE', self.cmd_MEASURE,
                 self.cmd_MEASURE_help),
                ('MCLIB_RIPPLE_SWEEP', self.cmd_SWEEP, self.cmd_SWEEP_help)):
            self.gcode.register_command(cmd, func, desc=desc)

    # Lookups
    def _motor(self, gcmd):
        name = gcmd.get('STEPPER').lower()
        if name not in MOTOR_PATH:
            raise gcmd.error("STEPPER must be stepper_x or stepper_y")
        mclib = self.printer.lookup_object('mclib ' + name, None)
        if mclib is None or not mclib.has_ripple():
            raise gcmd.error("%s: ripple correction needs [mclib %s] and "
                             "newer mainboard firmware" % (name, name))
        return name, mclib

    def _check_homed(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        if 'xy' not in toolhead.get_status(
                self.printer.get_reactor().monotonic())['homed_axes']:
            raise gcmd.error("Home X and Y first")

    def _cycles_per_mm(self, mclib):
        rd, steps = mclib.stepper.get_rotation_distance()
        full_steps = steps / float(2 ** mclib.microstep)
        return full_steps / 4. / rd

    def _forward_is_positive(self, mclib):
        # Motor forward (mclib dir 1) is the dir pin high
        return not mclib.stepper.get_dir_inverted()[0]

    def _harmonics(self, gcmd, default):
        try:
            ks = [int(h) for h in gcmd.get('HARMONICS', default).split(',')
                  if h.strip()]
        except ValueError:
            ks = []
        if not ks or any(k < 1 or k > HARMONIC_COUNT for k in ks):
            raise gcmd.error("HARMONICS must be 1 to %d" % (HARMONIC_COUNT,))
        return ks

    # Board fans
    def _hold_fans(self):
        """Hold the board fans for a measurement; returns the hold to put
        back afterwards (an outer _FANS_HOLD is kept)."""
        fans = self.printer.lookup_object('c5_board_fans', None)
        if fans is None:
            return None
        previous = fans.hold
        if previous != self.fan_hold:
            fans.hold = self.fan_hold
            # Let them reach the held speed before measuring
            self.printer.lookup_object('toolhead').dwell(self.fan_settle)
        return (fans, previous)

    @staticmethod
    def _release_fans(held):
        if held is not None:
            held[0].hold = held[1]

    # Measurement
    def _move(self, x, y, speed):
        # A toolhead move, not G1: G91, G92 offsets and an M220 speed factor
        # would shift the path or change the speed each harmonic's frequency
        # is worked out from. _with_fans hands the position back to G-code.
        self.printer.lookup_object('toolhead').manual_move([x, y], speed)

    def _capture(self, name, mclib, motor_speed, cruise=None):
        """One move out and back at motor_speed (mm/s of motor travel), from
        the same start every time, cruising for cruise s (default
        cruise_time). Returns (times, accel samples x 3,
        {direction: (begin, end)}), direction 1 forward."""
        toolhead = self.printer.lookup_object('toolhead')
        chip = self.printer.lookup_object(self.accel_chip)
        px, py = MOTOR_PATH[name]
        ramp = motor_speed / self.accel
        if cruise is None:
            cruise = self.cruise_time
        motor_dist = motor_speed * (cruise + 2. * ramp) + 1.
        half = motor_dist / 4.  # each axis moves half the motor distance
        cx, cy = self.center
        start = (cx - px * half, cy - py * half)
        end = (cx + px * half, cy + py * half)
        speed = motor_speed / math.sqrt(2.)
        self._move(start[0], start[1], 100.)
        # No M400 here: recording from now on also covers the move to the
        # start, and the windows come from the move times, so the measured
        # moves follow without the queue restarting (about 0.25 s a capture)
        client = chip.start_internal_client()
        toolhead.dwell(.1)
        t0 = toolhead.get_last_move_time()
        self._move(end[0], end[1], speed)
        t1 = toolhead.get_last_move_time()
        self._move(start[0], start[1], speed)
        t2 = toolhead.get_last_move_time()
        toolhead.dwell(.1)
        self.gcode.run_script_from_command("M400")
        client.finish_measurements()
        data = np.array([(s.time, s.accel_x, s.accel_y, s.accel_z)
                         for s in client.get_samples()])
        if len(data) < 100:
            raise self.gcode.error("No accelerometer data from %s"
                                   % (self.accel_chip,))
        margin = ramp + .03
        positive = (t0 + margin, t1 - margin)
        negative = (t1 + margin, t2 - margin)
        fwd = self._forward_is_positive(mclib)
        return data[:, 0], data[:, 1:4], {
            1: positive if fwd else negative, 0: negative if fwd else positive}

    def _measure(self, name, mclib, motor_speed, harmonics, passes,
                 cruise=None):
        """Displacement (mm, complex per axis, in phase with the motor's
        electrical angle) of each harmonic, averaged over passes, and its
        noise level from the half orders either side, which no harmonic
        falls on. Returns {direction: {harmonic: (vector, noise)}};
        harmonics the window can't resolve are left out."""
        base = self._cycles_per_mm(mclib) * motor_speed
        sums = {}
        for _ in range(passes):
            # A capture whose samples have a hole, or don't cover a window,
            # is taken again
            for _ in range(CAPTURE_TRIES):
                times, values, windows = self._capture(name, mclib, motor_speed,
                                                       cruise)
                cuts = {d: window_slice(times, begin, end)
                        for d, (begin, end) in windows.items()}
                if all(samples_ok(times[cuts[d]], *windows[d]) for d in windows):
                    break
            else:
                raise self.gcode.error(
                    "%s: accelerometer samples missing in %d moves in a row "
                    "(check %s)" % (name, CAPTURE_TRIES, self.accel_chip))
            for d, (begin, end) in windows.items():
                t, v = times[cuts[d]], values[cuts[d]]
                if len(t) < 64:
                    raise self.gcode.error("cruise window too short")
                span = t[-1] - t[0]
                top = min(MAX_HZ, MAX_FREQ_RATIO * (len(t) - 1) / span)
                # The electrical angle runs backwards in reverse; following
                # it keeps the response linear in the correction
                sign = 1. if d == 1 else -1.
                tr = sign * 2. * math.pi * base * (t - begin)
                for k in harmonics:
                    freq = k * base
                    if freq > top or freq * span < MIN_WINDOW_CYCLES:
                        continue
                    acc = sums.setdefault(d, {}).setdefault(
                        k, [np.zeros(3, complex), np.zeros(3, complex),
                            np.zeros(3, complex)])
                    for i, order in enumerate((k, k - .5, k + .5)):
                        acc[i] += phase_amplitude(t, v, order * tr)
        out = {}
        for d, by_k in sums.items():
            for k, (main, lo, hi) in by_k.items():
                scale = 1. / ((2. * math.pi * k * base) ** 2 * passes)
                noise = .5 * (np.linalg.norm(lo) + np.linalg.norm(hi)) * scale
                out.setdefault(d, {})[k] = (main * scale, noise)
        return out

    def _sweep(self, name, mclib, speeds, harmonics, passes, cruise=None):
        """Rows (speed, direction, harmonic, disp mm, noise mm); cruise(v)
        gives the cruise time at speed v (default cruise_time)."""
        rows = []
        for v in speeds:
            m = self._measure(name, mclib, v, harmonics, passes,
                              cruise(v) if cruise else None)
            for d in (1, 0):
                for k, (vec, noise) in sorted(m.get(d, {}).items()):
                    rows.append((v, d, k, float(np.linalg.norm(vec)), noise))
        return rows

    def _quick_sweep(self, name, mclib, ks, tables=None, delay=None):
        """Sweep rows: SWEEP_POINTS speeds over `sweep`, one pass each. With
        no tables, ks are set to no correction (as each calibration starts)
        so the sweep shows the motor's own ripple; else tables ({k: points},
        missing = none) and delay are put in place first."""
        lo, hi, _ = self.sweep
        speeds = [round(lo * (hi / lo) ** (i / (SWEEP_POINTS - 1.)), 1)
                  for i in range(SWEEP_POINTS)]
        base = self._cycles_per_mm(mclib)
        if tables is None:
            for k in ks:
                self._set(mclib, k, {0: 0j, 1: 0j})
        else:
            mclib.set_vfa_delay(delay)
            for k in ks:
                mclib.set_ripple_table(k, tables.get(k, []))
        # Moves only as long as the noise orders half a cycle either side of
        # each harmonic need: a few electrical cycles, plus the window margins
        return self._sweep(name, mclib, speeds, ks, 1, lambda v: min(
            self.cruise_time, max(.15, 6. / (base * v) + .06)))

    def _sweep_vibration(self, name, mclib, ks, tables, delay):
        """{(k, direction): vibration (mm) summed over the quick sweep's
        speeds} with tables and delay in place, each harmonic only where
        calibration measures it (20 Hz to MAX_HZ). The sweep's moves are
        short, so each reading has its noise taken off (in quadrature): a
        speed where a harmonic is lost in the noise adds nothing, for any of
        the tables compared."""
        cpm = self._cycles_per_mm(mclib)
        out = {}
        for v, d, k, disp, noise in self._quick_sweep(name, mclib, ks, tables,
                                                      delay):
            if 20. <= k * cpm * v <= MAX_HZ:
                out[(k, d)] = out.get((k, d), 0.) + math.sqrt(
                    max(disp * disp - noise * noise, 0.))
        return out

    @staticmethod
    def _plan(speed_min, speed_max, step):
        n = int(math.floor((speed_max - speed_min) / step + 1e-9)) + 1
        return [speed_min + i * step for i in range(n)]

    def _sweep_speeds(self, gcmd):
        lo, hi, step = self.sweep
        lo = gcmd.get_float('SPEED_MIN', lo, minval=MIN_MOTOR_SPEED,
                            maxval=MAX_MOTOR_SPEED)
        hi = gcmd.get_float('SPEED_MAX', hi, minval=lo, maxval=MAX_MOTOR_SPEED)
        step = gcmd.get_float('SPEED_STEP', step, above=0.)
        speeds = self._plan(lo, hi, step)
        if len(speeds) > 40:
            raise gcmd.error("SPEED_STEP: at most 40 speeds")
        return speeds

    def _write_csv(self, name, rows, label=None):
        path = os.path.join('/tmp', 'mclib_ripple_%s_%s.csv'
                            % (name, label or time.strftime('%Y%m%d_%H%M%S')))
        try:
            with open(path, 'w') as f:
                f.write("speed,direction,harmonic,disp_nm,noise_nm\n")
                for v, d, k, disp, noise in rows:
                    f.write("%.1f,%s,%d,%.2f,%.2f\n" % (
                        v, "forward" if d else "reverse", k, disp * 1e6,
                        noise * 1e6))
        except IOError:
            logging.exception("mclib_ripple: can't write %s", path)
            return None
        return path

    def _with_fans(self, func):
        toolhead = self.printer.lookup_object('toolhead')
        saved = toolhead.get_max_velocity()
        fans = self._hold_fans()
        self.gcode.run_script_from_command(
            "SET_VELOCITY_LIMIT ACCEL=%.1f" % (self.accel,))
        try:
            return func()
        finally:
            self._release_fans(fans)
            self.gcode.run_script_from_command(
                "SET_VELOCITY_LIMIT ACCEL=%.1f" % (saved[1],))
            # The test moves went around G-code (see _move)
            self.printer.lookup_object('gcode_move').reset_last_position()

    # Calibration
    @staticmethod
    def _set(mclib, k, c):
        mclib.set_ripple_table(k, [(mclib_mod.RIPPLE_FLAT_HZ, abs(c[1]),
                                    cmath.phase(c[1]), abs(c[0]),
                                    cmath.phase(c[0]))])

    def _calibrate_speed(self, name, mclib, ks, v, start, rounds):
        """Corrections for every harmonic of ks at motor speed v at once,
        from start ({k: {direction: complex A}}). Each harmonic vibrates at
        its own frequency, so one capture measures all of them and two
        probes give every response. Returns {k: (c, before, after, ok,
        weight)} for the harmonics measurable here, vibration in mm."""
        def measure(cs):
            for k, c in cs.items():
                self._set(mclib, k, c)
            return self._measure(name, mclib, v, list(cs), self.passes)

        if not ks:
            return {}
        cs = {k: dict(start[k]) for k in ks}
        base = measure(cs)
        ks = [k for k in ks if all(k in base.get(d, {}) for d in (0, 1))]
        if not ks:
            return {}
        cs = {k: cs[k] for k in ks}
        delta = self.probe
        probes = [measure({k: {d: cs[k][d] + step for d in (0, 1)}
                           for k in ks}) for step in (delta, 1j * delta)]
        gains, new, best, seen = {}, {}, {}, {}
        for k in ks:
            for d in (0, 1):
                r0 = base[d][k][0]
                best[(k, d)] = (cs[k][d], r0)
                gain = .5 * ((probes[0][d][k][0] - r0) / delta
                             + (probes[1][d][k][0] - r0) / (1j * delta))
                noise = max(base[d][k][1], probes[0][d][k][1],
                            probes[1][d][k][1])
                if np.linalg.norm(gain) * delta < MIN_PROBE_SNR * noise:
                    continue  # the probes didn't move it out of the noise
                gains[(k, d)] = gain
                new[(k, d)] = _step(cs[k][d], r0, gain)
                seen[(k, d)] = [(cs[k][d], r0),
                                (cs[k][d] + delta, probes[0][d][k][0]),
                                (cs[k][d] + 1j * delta, probes[1][d][k][0])]
        for _ in range(rounds):
            if not gains:
                break
            trial = {k: dict(cs[k]) for k in ks}
            for (k, d), c in new.items():
                trial[k][d] = c
            vib = measure(trial)
            for key in gains:
                k, d = key
                r = vib[d][k][0]
                if np.linalg.norm(r) < np.linalg.norm(best[key][1]):
                    best[key] = (new[key], r)
                # Every point measured so far pins the response down better
                # than the two probes alone: refit it and step from the fit
                seen[key].append((new[key], r))
                offset, gain = fit_response(seen[key])
                gains[key] = gain
                new[key] = _step(0j, offset, gain)
        out = {}
        for k in ks:
            before = {d: float(np.linalg.norm(base[d][k][0])) for d in (0, 1)}
            after = {d: float(np.linalg.norm(best[(k, d)][1]))
                     for d in (0, 1)}
            ok = {d: (k, d) in gains and after[d] <= (1. - MIN_GAIN)
                  * before[d] for d in (0, 1)}
            # A direction without a real gain keeps what it started from
            c = {d: best[(k, d)][0] if ok[d] else cs[k][d] for d in (0, 1)}
            weight = {d: float(np.linalg.norm(gains[(k, d)])) if ok[d]
                      else 0. for d in (0, 1)}
            out[k] = (c, before, after, ok, weight)
        return out

    @staticmethod
    def _delay_spread(rows, shift):
        """How far each harmonic's corrections differ across speeds once
        turned by a delay change shift (s): the weighted share of their size.
        rows: (k, d, omega rad/s signed, c, weight)."""
        groups = {}
        for k, d, omega, c, w in rows:
            groups.setdefault((k, d), []).append(
                (c * cmath.exp(-1j * k * omega * shift), w))
        spread = size = 0.
        for points in groups.values():
            if len(points) < 2:
                continue
            total = sum(w for _, w in points)
            mean = sum(c * w for c, w in points) / total
            spread += sum(w * abs(c - mean) ** 2 for c, w in points)
            size += sum(w * abs(c) ** 2 for c, w in points)
        return spread / size if size else None

    def _fit_delay(self, rows, delay):
        """Delay change (s) that makes the corrections agree across speeds:
        the current loop delay the firmware doesn't run ahead of yet turns a
        harmonic's correction by k * omega * (delay error)."""
        start = self._delay_spread(rows, 0.)
        if start is None:
            return 0., None, None
        lo, hi = DELAY_RANGE
        shifts = np.arange(lo - delay, hi - delay + DELAY_STEP / 2.,
                           DELAY_STEP)
        spreads = [self._delay_spread(rows, s) for s in shifts]
        i = int(np.argmin(spreads))
        if spreads[i] > (1. - MIN_DELAY_GAIN) * start:
            return 0., start, start
        return float(shifts[i]), start, spreads[i]

    def _harmonic_vibration(self, name, mclib, ks, speeds, tables, delay):
        """{(k, direction): vibration (mm) summed over speeds} with tables
        ({k: points}, missing = none) and delay in place, counting each
        harmonic only where calibration measures it (20 Hz to MAX_HZ): below
        that the accelerometer's noise swamps it."""
        cpm = self._cycles_per_mm(mclib)
        mclib.set_vfa_delay(delay)
        for k in ks:
            mclib.set_ripple_table(k, tables.get(k, []))
        out = {}
        for v in speeds:
            m = self._measure(name, mclib, v, ks, self.passes)
            for d in m:
                for k in m[d]:
                    if 20. <= k * cpm * v <= MAX_HZ:
                        out[(k, d)] = out.get((k, d), 0.) + float(
                            np.linalg.norm(m[d][k][0]))
        return out

    @staticmethod
    def _table(cpm, points):
        """Table rows from [(motor speed or None for every speed,
        {direction: complex A})]; [] when it's all zero."""
        rows = [(mclib_mod.RIPPLE_FLAT_HZ if v is None else cpm * v,
                 abs(c[1]), cmath.phase(c[1]), abs(c[0]), cmath.phase(c[0]))
                for v, c in points]
        return rows if any(r[1] or r[3] for r in rows) else []

    def _calibrate(self, gcmd, name, mclib, ks, speeds, rounds, fit):
        """New tables and delay for harmonics ks; returns (tables, delay,
        speeds that measured anything). fit: SPEEDS keeps each speed's own
        correction, ONE pools them into one per harmonic and direction, AUTO
        pools only where every speed agrees and a speed the fit didn't see
        confirms it."""
        cpm = self._cycles_per_mm(mclib)
        delay = mclib.get_vfa_delay()
        carry = {k: {0: 0j, 1: 0j} for k in ks}
        found = {k: [] for k in ks}
        used = []
        for v in speeds:
            todo = [k for k in ks if 20. <= k * cpm * v <= MAX_HZ]
            res = self._calibrate_speed(name, mclib, todo, v, carry, rounds)
            if not res:
                continue
            used.append(v)
            parts = []
            for k, (c, before, after, ok, weight) in sorted(res.items()):
                carry[k] = c
                # How far off the correction can be: what it left, in
                # correction units
                sigma = {d: after[d] / weight[d] if weight[d] else None
                         for d in (0, 1)}
                found[k].append((v, c, weight, sigma))
                parts.append("h%d %s" % (k, ", ".join(
                    "%s %.1f -> %.1f" % ("fwd" if d else "rev",
                                         before[d] * 1e6, after[d] * 1e6)
                    if ok[d] else "%s %.1f, no gain" % (
                        "fwd" if d else "rev", before[d] * 1e6)
                    for d in (1, 0))))
            gcmd.respond_info("%s at %g mm/s motor (nm): %s"
                              % (name, v, "; ".join(parts)))
        rows = [(k, d, 2. * math.pi * cpm * v * (1. if d else -1.), c[d],
                 weight[d])
                for k in ks for v, c, weight, _ in found[k] for d in (0, 1)
                if weight[d]]
        shift, before, after = self._fit_delay(rows, delay)
        if before is not None:
            gcmd.respond_info(
                "%s current loop delay %.0f us (%s; corrections differ "
                "across speeds by %.0f%%, %.0f%% at the old %.0f us)"
                % (name, (delay + shift) * 1e6,
                   "fitted" if shift else "kept", 100. * after,
                   100. * before, delay * 1e6))
        delay += shift
        turned = {k: [(v, {d: c[d] * cmath.exp(
            -1j * k * 2. * math.pi * cpm * v * (1. if d else -1.) * shift)
            for d in (0, 1)}, sigma) for v, c, _, sigma in found[k]]
            for k in ks}
        per_speed = {}
        for k in ks:
            table = self._table(cpm, [(v, c) for v, c, _ in turned[k]])
            if table:
                per_speed[k] = table
        if fit == 'SPEEDS':
            return per_speed, delay, used

        tables, labels = {}, []
        for k in ks:
            fixed = {}
            for d in (0, 1):
                points = [(c[d], s[d]) for _, c, s in turned[k]
                          if s[d] is not None]
                if points:
                    mean, agree = pool_corrections(points)
                    if agree or fit == 'ONE':
                        fixed[d] = mean
            if len(fixed) == 2:
                table = self._table(cpm, [(None, fixed)])
                label = "one value"
            else:
                table = self._table(cpm, [
                    (v, {d: fixed.get(d, c[d]) for d in (0, 1)})
                    for v, c, _ in turned[k]])
                label = ("per speed" if not fixed else "one value %s"
                         % ("fwd" if 1 in fixed else "rev"))
            if table:
                tables[k] = table
                labels.append("h%d %s" % (k, label))
        gcmd.respond_info("%s corrections: %s" % (name, ", ".join(labels)))
        pooled = [k for k in ks if tables.get(k) != per_speed.get(k)]
        cs = check_speed(used) if fit == 'AUTO' else None
        if pooled and cs is not None:
            # Pooled and per-speed tables at a speed neither was fitted at,
            # measured alternately
            seq = [self._harmonic_vibration(name, mclib, ks, [cs], t, delay)
                   for t in (tables, per_speed, per_speed, tables)]
            back = []
            for k in pooled:
                vals = [[mm for (kk, _), mm in s.items() if kk == k]
                        for s in seq]
                if not all(vals):
                    continue
                vals = [sum(v) for v in vals]
                one, each = vals[0] + vals[3], vals[1] + vals[2]
                if one > (1. + CHECK_MARGIN) * each:
                    if k in per_speed:
                        tables[k] = per_speed[k]
                    else:
                        tables.pop(k, None)
                    back.append("h%d (%.1f vs %.1f nm)"
                                % (k, one / 2. * 1e6, each / 2. * 1e6))
            gcmd.respond_info(
                "%s check at %g mm/s: %s" % (
                    name, cs, "back to per speed: " + ", ".join(back) if back
                    else "one value holds"))
        return tables, delay, used

    cmd_CALIBRATE_help = ("Calibrate the VFA correction for an X/Y motor "
                          "with the accelerometer: a quick sweep finds the "
                          "speeds that vibrate most, then every harmonic at "
                          "once at each, then the current loop delay "
                          "(STEPPER, HARMONICS, SPEEDS, FIT=AUTO|ONE|SPEEDS, "
                          "ROUNDS, PASSES, SAVE)")
    def cmd_CALIBRATE(self, gcmd):
        name, mclib = self._motor(gcmd)
        ks = self._harmonics(gcmd, '1,2,4,6,8')
        rounds = gcmd.get_int('ROUNDS', 2, minval=1, maxval=5)
        passes = gcmd.get_int('PASSES', self.passes, minval=1, maxval=10)
        fit = gcmd.get('FIT', self.fit).upper()
        if fit not in FITS:
            raise gcmd.error("FIT must be AUTO, ONE or SPEEDS")
        raw = gcmd.get('SPEEDS', 'AUTO')
        fixed = None
        if raw.strip().upper() != 'AUTO':
            try:
                fixed = sorted(float(v) for v in raw.split(",") if v.strip())
            except ValueError:
                fixed = []
            if not fixed or len(fixed) > MAX_POINTS or any(
                    v < MIN_MOTOR_SPEED or v > MAX_MOTOR_SPEED for v in fixed):
                raise gcmd.error("SPEEDS: AUTO, or at most %d, each %g to %g"
                                 " mm/s" % (MAX_POINTS, MIN_MOTOR_SPEED,
                                            MAX_MOTOR_SPEED))
        self._check_homed(gcmd)
        previous = mclib.get_ripple()
        previous_delay = mclib.get_vfa_delay()

        def restore():
            mclib.set_vfa_delay(previous_delay)
            for k in ks:
                mclib.set_ripple_table(k, previous.get(k, []))

        def run():
            saved_passes, self.passes = self.passes, passes
            try:
                speeds = fixed
                if speeds is None:
                    speeds = pick_speeds(self._quick_sweep(name, mclib, ks),
                                         self.points)
                    if len(speeds) < 2:
                        speeds = sorted(self.speeds)
                        gcmd.respond_info(
                            "%s: nothing clearly above noise in the quick "
                            "sweep; calibrating at %s mm/s" % (
                                name, ", ".join("%g" % v for v in speeds)))
                    else:
                        gcmd.respond_info(
                            "%s vibrates most at %s mm/s motor" % (
                                name, ", ".join("%g" % v for v in speeds)))
                tables, delay, used = self._calibrate(gcmd, name, mclib, ks,
                                                      speeds, rounds, fit)
                if not tables:
                    return False
                # Old, new and no correction, measured old, new, off, off,
                # new, old so a drift during the run weighs on all alike;
                # each harmonic then keeps whichever wins consistently. 1x
                # and 2x at the calibrated speeds, where their measurements
                # are long enough to trust (their corrections change slowly
                # with speed, so the points between hold). 4x and up over the
                # whole quick sweep: their corrections turn fast with speed,
                # the table is interpolated between its points and held past
                # its ends, and a table best at every calibrated speed added
                # vibration in between; at their frequencies the sweep's
                # short moves measure them well
                slow = [k for k in ks if k <= 2]
                fast = [k for k in ks if k > 2]
                off_tables = {k: without([], {0, 1}) for k in ks}
                sets = {'old': (previous, previous_delay),
                        'new': (tables, delay), 'off': (off_tables, delay)}
                seen = {'old': {}, 'new': {}, 'off': {}}
                for which in ('old', 'new', 'off', 'off', 'new', 'old'):
                    t, dl = sets[which]
                    got = {}
                    if slow:
                        got.update((key, mm) for key, mm in
                                   self._harmonic_vibration(
                                       name, mclib, ks, used, t, dl).items()
                                   if key[0] <= 2)
                    if fast:
                        got.update((key, mm) for key, mm in
                                   self._sweep_vibration(
                                       name, mclib, ks, t, dl).items()
                                   if key[0] > 2)
                    for key, mm in got.items():
                        seen[which].setdefault(key, []).append(mm)
                for which in seen:
                    seen[which] = {key: v for key, v in seen[which].items()
                                   if len(v) == 2}
                noise = reading_noise(seen.values())
                same_delay = abs(delay - previous_delay) < .5e-6
                choice = choose_tables(ks, seen['old'], seen['new'],
                                       seen['off'], same_delay, noise,
                                       [k for k in ks if previous.get(k)])
                final = {k: without((tables if choice[k][0] == 'new'
                                     else previous).get(k, []), choice[k][1])
                         for k in ks}
                if not same_delay and all(c[0] == 'old'
                                          for c in choice.values()):
                    delay = previous_delay

                def mean(w, k, d):
                    v = seen[w].get((k, d))
                    return "%.0f" % (sum(v) / 2. * 1e6) if v else "-"
                parts = []
                for k in ks:
                    base, offs = choice[k]
                    label = base + "".join(
                        ", %s off" % ("fwd" if d else "rev")
                        for d in (1, 0) if d in offs)
                    parts.append("h%d %s (fwd/rev new %s/%s, previous %s/%s,"
                                 " off %s/%s, noise %s/%s)" % ((k, label) + tuple(
                                     mean(w, k, d) for w in ('new', 'old',
                                                             'off')
                                     for d in (1, 0)) + tuple(
                                     "%.0f" % (noise[(k, d)] * 1e6)
                                     if (k, d) in noise else "-"
                                     for d in (1, 0))))
                lo, hi, _ = self.sweep
                gcmd.respond_info(
                    "%s, 1x-2x at %s mm/s and 4x-8x over %d speeds from %g to "
                    "%g mm/s, each the mean of 2 measured alternately (nm): "
                    "%s" % (name, ", ".join("%g" % v for v in used),
                            SWEEP_POINTS, lo, hi, "; ".join(parts)))
                if delay == previous_delay and all(
                        final[k] == previous.get(k, []) for k in ks):
                    return False
                mclib.set_vfa_delay(delay)
                for k in ks:
                    mclib.set_ripple_table(k, final[k])
                return True
            finally:
                self.passes = saved_passes

        try:
            kept = self._with_fans(run)
        except Exception:
            restore()
            raise
        if not kept:
            restore()
            # Not beating the tables in place is a result, not a failure: a
            # macro calibrating both motors carries on and docks its tool
            gcmd.respond_raw(
                "!! %s VFA calibration didn't reduce the vibration; kept the "
                "previous correction and saved nothing (check the "
                "accelerometer and that the board fans are held)" % (name,))
            return
        if gcmd.get_int('SAVE', 1):
            mclib.save_vfa(ks)
            gcmd.respond_info("Run SAVE_CONFIG to keep the %s VFA "
                              "correction" % (name,))

    cmd_MEASURE_help = ("Report the vibration at the electrical harmonics "
                        "of an X/Y motor in nm (STEPPER, SPEED in mm/s of "
                        "motor travel, PASSES)")
    def cmd_MEASURE(self, gcmd):
        name, mclib = self._motor(gcmd)
        motor_speed = gcmd.get_float('SPEED', 20., minval=MIN_MOTOR_SPEED,
                                     maxval=MAX_MOTOR_SPEED)
        passes = gcmd.get_int('PASSES', self.passes, minval=1, maxval=10)
        self._check_homed(gcmd)
        ks = list(range(1, HARMONIC_COUNT + 1))
        m = self._with_fans(
            lambda: self._measure(name, mclib, motor_speed, ks, passes))
        cpm = self._cycles_per_mm(mclib)
        for d in (1, 0):
            gcmd.respond_info("%s %s at %.1f mm/s (nm, noise): %s" % (
                name, "forward" if d else "reverse", motor_speed,
                ", ".join("h%d %.0fHz %.1f (%.1f)" % (
                    k, k * cpm * motor_speed, np.linalg.norm(vec) * 1e6,
                    noise * 1e6)
                    for k, (vec, noise) in sorted(m.get(d, {}).items()))))

    cmd_SWEEP_help = ("Measure each electrical harmonic of an X/Y motor over "
                      "a range of speeds (STEPPER, SPEED_MIN, SPEED_MAX, "
                      "SPEED_STEP, HARMONICS, PASSES); writes a CSV to /tmp, "
                      "named after NAME if given")
    def cmd_SWEEP(self, gcmd):
        name, mclib = self._motor(gcmd)
        harmonics = self._harmonics(gcmd, ",".join(
            str(k) for k in range(1, HARMONIC_COUNT + 1)))
        passes = gcmd.get_int('PASSES', 1, minval=1, maxval=10)
        label = gcmd.get('NAME', None)
        if label is not None and not re.match(r'^[A-Za-z0-9_-]{1,32}$', label):
            raise gcmd.error("NAME: up to 32 letters, digits, _ and -")
        speeds = self._sweep_speeds(gcmd)
        self._check_homed(gcmd)
        rows = self._with_fans(
            lambda: self._sweep(name, mclib, speeds, harmonics, passes))
        lines = ["%s: peak vibration per harmonic, %g-%g mm/s (nm at mm/s"
                 " motor speed)" % (name, speeds[0], speeds[-1])]
        for k in harmonics:
            parts = []
            for d in (1, 0):
                seen = [r for r in rows if r[1] == d and r[2] == k
                        and r[3] >= MIN_SNR * r[4]]
                if seen:
                    top = max(seen, key=lambda r: r[3])
                    parts.append("%s %.1f at %g" % (
                        "forward" if d else "reverse", top[3] * 1e6, top[0]))
                else:
                    parts.append("%s below noise"
                                 % ("forward" if d else "reverse",))
            lines.append("h%d: %s" % (k, ", ".join(parts)))
        path = self._write_csv(name, rows, label)
        if path:
            lines.append("Every speed: %s" % (path,))
        gcmd.respond_info("\n".join(lines))

def load_config(config):
    return MCLibRipple(config)
