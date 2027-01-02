# Power-loss / interrupted-print recovery
#
# Models the stock Creator 5 firmware's RecoveryFunc (recovery.json +
# recovery_flag.json, reverse engineered from the printer's own host
# application): periodically snapshot enough state during an SD print to
# resume it later, and never clear the "in progress" flag except on a
# clean finish/cancel -- so if the flag is still set at the next klippy
# startup, the previous session ended abnormally (power loss, crash, MCU
# fault) and a resume is offered.
#
# Unlike stock, this does not auto-resume. RECOVER_PRINT must be invoked
# explicitly, since re-homing, reheating and toolchanging unattended after
# an unknown interruption is not something to do without a human present.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging
import os
import time

from klippy.extras.latest_file_writer import SlotFileWriter, read_slots
from klippy.extras.bed_mesh import ZMesh

DEFAULT_MACRO_VARIABLES = ('_OC_NOTOWER:armed', '_OC_NOTOWER:grams',
                           '_OC_NOTOWER:temps', '_OC_NOTOWER:densities')

POLL_TIME = 1.
# Least seconds between saves for a new layer, for small and spiral ones
LAYER_SAVE_TIME = 3.
LAYER_Z = .03
# A planned move is timed well within this
PLAN_TIMEOUT = 20.

class PowerLossRecovery:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.state_path = os.path.expanduser(
            config.get('state_path', '~/printer_data/power_loss_recovery.json'))
        self.save_interval = config.getfloat('save_interval', 10., above=0.)
        self.min_z_clearance = config.getfloat('min_z_clearance', 5., above=0.)
        # Seconds to wait after the Z lift before homing X and Y on resume.
        self.home_delay = config.getfloat('home_delay', 5., minval=0.)
        self.toolchanger_name = config.get('toolchanger', 'creator5_toolchanger')
        # While a resume is pending the bed is held at the print's temperature
        # so the part stays stuck down and doesn't warp; idle_timeout turning
        # it off is undone. Declining the resume turns the heaters off.
        self.keep_bed_hot = config.getboolean('keep_bed_hot', True)
        self.bed_heater_name = config.get('bed_heater', 'heater_bed')
        # Macro variables a resume needs back, as MACRO:VARIABLE: by default
        # notower's, which the print start macro the resume doesn't rerun sets.
        # Macros the config doesn't have are skipped.
        self.macro_variables = []
        for item in config.getlist('save_macro_variables', DEFAULT_MACRO_VARIABLES):
            macro, sep, variable = item.strip().partition(':')
            if not (macro and sep and variable):
                raise config.error('save_macro_variables: use MACRO:VARIABLE, not %r' % item)
            self.macro_variables.append((macro, variable))
        self._bed_target = None
        self._bed_timer = None
        self.pending = None
        self._last_state = 'standby'
        # Saving starts at the print's first layer (layer info from the
        # slicer, or POWER_LOSS_RECOVERY_ARM from the print start macro).
        self._armed = False
        self._arm_next_print = False  # a resumed print is past its first layer
        # The last snapshot written, kept to update its Z while paused or in
        # a toolchange
        self._last_snapshot = None
        # Taken but not printed yet: their states, and when that ends
        self._printing = []
        self._taken_at = None  # when a snapshot was taken last
        self._bed_moved = False  # a toolchange or pause saved another Z
        # The mesh as it is saved, for as long as it's this one
        self._saved_mesh = (None, None)
        # State files are written (with fsync) by a background thread: an
        # fsync on the printer's eMMC can block for hundreds of ms, and on the
        # reactor thread that starves step generation ("Stepper too far in
        # past"). Only the newest state matters, so a newer one replaces an
        # unwritten older one. In place: see SlotFileWriter about the wear.
        self._writer = SlotFileWriter(self.state_path, 'power_loss_recovery')
        self._timer = self.reactor.register_timer(self._poll)
        self._bed_timer = self.reactor.register_timer(self._hold_bed)
        self.printer.register_event_handler('klippy:ready', self._handle_ready)
        self.printer.register_event_handler('klippy:disconnect',
                                            self._writer.close)
        self.gcode.register_command(
            'RECOVER_PRINT', self.cmd_RECOVER_PRINT,
            desc='Resume the print interrupted at the last abnormal '
                 'shutdown, using the saved power_loss_recovery state')
        self.gcode.register_command(
            'CLEAR_POWER_LOSS_RECOVERY', self.cmd_CLEAR_POWER_LOSS_RECOVERY,
            desc='Discard any pending power-loss-recovery state without '
                 'resuming')
        self.gcode.register_command(
            'POWER_LOSS_RECOVERY_ARM', self.cmd_POWER_LOSS_RECOVERY_ARM,
            desc=self.cmd_POWER_LOSS_RECOVERY_ARM_help)

    def _handle_ready(self):
        self.pending = self._load_state()
        if self.pending is not None and self.pending.get('in_progress'):
            logging.info(
                'power_loss_recovery: found an interrupted print (%s at '
                'byte %d/%d); call RECOVER_PRINT to resume or '
                'CLEAR_POWER_LOSS_RECOVERY to discard',
                self.pending.get('filename'), self.pending.get('file_position', 0),
                self.pending.get('file_size', 0))
            target = self.pending.get('heater_targets', {}).get(self.bed_heater_name, 0.)
            if self.keep_bed_hot and target > 0.:
                logging.info('power_loss_recovery: holding %s at %.1f until the '
                             'print is resumed or discarded',
                             self.bed_heater_name, target)
                self._bed_target = target
                self.reactor.update_timer(self._bed_timer, self.reactor.NOW)
        else:
            self.pending = None
        self.reactor.update_timer(self._timer, self.reactor.NOW)

    def _hold_bed(self, eventtime):
        if self._bed_target is None or self.pending is None:
            return self.reactor.NEVER
        heaters = self.printer.lookup_object('heaters', None)
        try:
            heater = heaters.lookup_heater(self.bed_heater_name)
        except Exception:
            logging.warning('power_loss_recovery: no heater %s to hold',
                            self.bed_heater_name)
            self._bed_target = None
            return self.reactor.NEVER
        if heater.get_status(eventtime)['target'] < self._bed_target - 0.5:
            heater.set_temp(self._bed_target)
        return eventtime + 15.

    def _stop_holding_bed(self):
        self._bed_target = None
        self.reactor.update_timer(self._bed_timer, self.reactor.NEVER)

    def get_status(self, eventtime=None):
        available = self.pending is not None and self.pending.get('in_progress')
        status = {'recovery_available': available,
                  'holding_bed': self._bed_target}
        if available:
            status['filename'] = self.pending.get('filename')
            status['file_position'] = self.pending.get('file_position')
            status['file_size'] = self.pending.get('file_size')
        return status

    # -- persistence -------------------------------------------------
    def _load_state(self):
        try:
            return json.loads(read_slots(self.state_path) or 'null')
        except ValueError:
            return None

    def _write_state(self, state):
        self._writer.submit(json.dumps(state))

    # -- periodic snapshot --------------------------------------------
    # The poll only decides that a save is due. _after_line takes it at the
    # next line of the file that prints, and the poll writes it once the
    # nozzle has got there: what is read from Klipper is where the print will
    # be when the moves planned so far are done, up to seconds ahead.
    def _poll(self, eventtime):
        print_stats = self.printer.lookup_object('print_stats', None)
        if print_stats is None:
            return eventtime + self.save_interval
        status = print_stats.get_status(eventtime)
        state = status['state']
        wait = POLL_TIME
        if state == 'printing':
            if self._last_state not in ('printing', 'paused'):
                # A print just started. Saving waits for its first layer:
                # homing, heating and purging are not worth resuming into.
                # Until then no older recovery state may be offered either.
                self._armed = self._arm_next_print
                self._arm_next_print = False
                self._reset_saving()
                if not self._armed:
                    self._last_snapshot = None
                    self._write_state({'in_progress': False})
            if self.pending is not None:
                # A new print replaces the interrupted one (its snapshots
                # overwrite the saved state), so stop offering and holding it.
                self.pending = None
                self._stop_holding_bed()
            if not self._armed:
                layer = (status.get('info') or {}).get('current_layer')
                if layer is not None and layer >= 1:
                    self._armed = True
            if self._armed:
                wait = self._write_printed(eventtime)
                if self._toolchange_active(eventtime):
                    # The head is at a dock or on its way to or from one: keep
                    # the print's last snapshot (#28), only follow the bed
                    self._watch_lines(None)
                    self._track_bed_z(eventtime)
                elif self._save_due(eventtime):
                    self._watch_lines(self._after_line)
        elif state == 'paused':
            self._watch_lines(None)
            if self._armed:
                self._write_printed(eventtime)
                self._track_bed_z(eventtime)
        elif self._last_state in ('printing', 'paused') and state in (
                'complete', 'cancelled', 'error', 'standby'):
            # A clean end to the previous print (even an error/cancel is a
            # *known* end, unlike silence from a power loss) -- clear the
            # flag so the next startup does not offer a stale resume.
            self._write_state({'in_progress': False})
            self.pending = None
            self._armed = False
            self._last_snapshot = None
            self._reset_saving()
        self._last_state = state
        return eventtime + min(wait, self.save_interval)

    def _reset_saving(self):
        self._watch_lines(None)
        self._printing = []
        self._taken_at = None
        self._bed_moved = False

    def _watch_lines(self, callback):
        virtual_sdcard = self.printer.lookup_object('virtual_sdcard', None)
        if virtual_sdcard is not None:
            virtual_sdcard.after_line = callback

    def _save_due(self, eventtime):
        if self._taken_at is None or self._bed_moved:
            return True
        since = eventtime - self._taken_at
        # A new layer soon too: the bed is lower than the saved Z from there on
        return since >= self.save_interval or (
            since >= LAYER_SAVE_TIME and self._new_layer())

    def _new_layer(self):
        last = self._printing[-1]['state'] if self._printing else self._last_snapshot
        if last is None:
            return True
        z = self.printer.lookup_object('gcode_move').get_status()['position'][2]
        return abs(z - last['position'][2]) > LAYER_Z

    def _after_line(self):
        # Called between two lines of the file while a save is due. Only after
        # one that prints: the Z of a hop is one the bed is at for a moment,
        # and resuming from it would put the nozzle into the part.
        try:
            toolhead = self.printer.lookup_object('toolhead')
            move = toolhead.lookahead.get_last()
            if (move is None or len(move.axes_d) < 4 or move.axes_d[3] <= 0.
                    or not (move.axes_d[0] or move.axes_d[1])):
                return
            self._watch_lines(None)
            eventtime = self.reactor.monotonic()
            if self._toolchange_active(eventtime) or not self._save_due(eventtime):
                return  # it was only a hop that looked like a new layer
            print_stats = self.printer.lookup_object('print_stats')
            state = self._snapshot(eventtime, print_stats.get_status(eventtime))
            if state is None:
                return
            self._taken_at = eventtime
            self._bed_moved = False
            printing = {'state': state, 'time': None, 'taken': eventtime}
            self._printing.append(printing)
            toolhead.register_lookahead_callback(
                lambda print_time: printing.update(time=print_time))
        except Exception:
            # Never the reason that a print stops
            logging.exception('power_loss_recovery: could not take a snapshot')
            self._reset_saving()

    def _write_printed(self, eventtime):
        """Write the newest snapshot that has been printed. Returns how long
        to wait for the next one."""
        # One without a time for long: its move was dropped
        self._printing = [p for p in self._printing if p['time'] is not None
                          or eventtime - p['taken'] < PLAN_TIMEOUT]
        if not self._printing:
            return POLL_TIME
        now = self.printer.lookup_object('toolhead').check_busy(eventtime)[1]
        printed = [p for p in self._printing
                   if p['time'] is not None and p['time'] <= now]
        if printed:
            self._printing = self._printing[len(printed):]
            self._last_snapshot = printed[-1]['state']
            self._write_state(self._last_snapshot)
        if self._printing and self._printing[0]['time'] is not None:
            return max(.05, min(POLL_TIME, self._printing[0]['time'] - now))
        return POLL_TIME

    cmd_POWER_LOSS_RECOVERY_ARM_help = ('Start saving recovery state now (the end of '
                                        'the print start macro, before the first layer)')
    def cmd_POWER_LOSS_RECOVERY_ARM(self, gcmd):
        if self._armed:
            return
        self._armed = True
        if self._last_state not in ('printing', 'paused'):
            # the poll has not seen this print start yet; keep it armed then
            self._arm_next_print = True
        # first snapshot right away rather than up to save_interval later
        self.reactor.update_timer(self._timer, self.reactor.NOW)

    def _toolchange_active(self, eventtime):
        toolchanger = self.printer.lookup_object(self.toolchanger_name, None)
        if toolchanger is not None and toolchanger.get_status(eventtime).get('busy'):
            return True
        afc = self.printer.lookup_object('AFC', None)
        # position_saved: AFC still has to drive back to its return point
        return afc is not None and bool(getattr(afc, 'in_toolchange', False)
                                        or getattr(afc, 'position_saved', False))

    def _track_bed_z(self, eventtime):
        # The bed can move after the last snapshot: PAUSE lowers it, and so
        # can a toolchange. Keep the saved Z where the bed is (#29), separate
        # from the point the print returns to. Only once the toolhead has
        # stopped: a saved Z the bed hasn't reached yet would bring the bed
        # up into the nozzle on the next recovery.
        last = self._last_snapshot
        if last is None:
            return
        toolhead = self.printer.lookup_object('toolhead')
        print_time, est_print_time, lookahead_empty = toolhead.check_busy(eventtime)
        if not lookahead_empty or est_print_time < print_time:
            return
        z = toolhead.get_position()[2]
        if last.get('toolhead_z') is not None and abs(z - last['toolhead_z']) < .001:
            return
        # The print goes on from another Z than this: save again once it does
        self._bed_moved = True
        self._last_snapshot = dict(last, toolhead_z=z)
        self._write_state(self._last_snapshot)

    def _snapshot(self, eventtime, print_stats_status):
        virtual_sdcard = self.printer.lookup_object('virtual_sdcard', None)
        gcode_move = self.printer.lookup_object('gcode_move')
        if virtual_sdcard is None:
            return
        sd_status = virtual_sdcard.get_status(eventtime)
        gm_status = gcode_move.get_status(eventtime)
        file_position = sd_status.get('file_position', 0)
        if not file_position:
            # Nothing has actually been streamed yet for this file.
            return
        pos = gm_status['position']
        heater_targets = {}
        heaters = self.printer.lookup_object('heaters', None)
        if heaters is not None:
            for name in heaters.get_status(eventtime)['available_heaters']:
                short_name = name.split()[-1]
                heater = heaters.lookup_heater(short_name)
                heater_targets[short_name] = heater.get_status(eventtime)['target']
        fan_speed = 0.
        fan = self.printer.lookup_object('fan', None)
        if fan is not None:
            fan_speed = fan.get_status(eventtime).get('speed', 0.)
        tool = None
        toolchanger = self.printer.lookup_object(self.toolchanger_name, None)
        if toolchanger is not None:
            tool = toolchanger.get_status(eventtime).get('active_tool')
        info = print_stats_status.get('info') or {}
        state = {
            'in_progress': True,
            'filename': print_stats_status['filename'],
            'file_position': file_position,
            'file_size': sd_status.get('file_size', 0),
            'tool': tool,
            # Toolhead coordinates (G-code offsets included), and the same
            # point in G-code coordinates (what the file's E values count in).
            'position': [pos.x, pos.y, pos.z, pos.e],
            # Z the motors were at, after the bed mesh
            'toolhead_z': self.printer.lookup_object('toolhead').get_position()[2],
            'bed_mesh': self._mesh(),
            'print_duration': print_stats_status.get('print_duration', 0.),
            'total_duration': print_stats_status.get('total_duration', 0.),
            'filament_used': print_stats_status.get('filament_used', 0.),
            'total_layer': info.get('total_layer'),
            'current_layer': info.get('current_layer'),
            'gcode_position': list(gm_status['gcode_position'][:4]),
            'speed_factor': gm_status['speed_factor'],
            'extrude_factor': gm_status['extrude_factor'],
            'absolute_coord': gm_status['absolute_coordinates'],
            'absolute_extrude': gm_status['absolute_extrude'],
            'heater_targets': heater_targets,
            'fan_speed': fan_speed,
            'macro_variables': self._macro_variables(),
            'timestamp': time.time(),
        }
        return state

    def _mesh(self):
        bed_mesh = self.printer.lookup_object('bed_mesh', None)
        z_mesh = bed_mesh.get_mesh() if bed_mesh is not None else None
        if z_mesh is None:
            return None
        if self._saved_mesh[0] is not z_mesh:
            self._saved_mesh = (z_mesh, {
                'name': z_mesh.get_profile_name(),
                'params': z_mesh.get_mesh_params(),
                # To a hundredth of a micron, which keeps a save in one block
                'points': [[round(z, 5) for z in row]
                           for row in z_mesh.get_probed_matrix()]})
        return self._saved_mesh[1]

    # -- resume ---------------------------------------------------------
    cmd_RECOVER_PRINT_help = 'Resume the print interrupted at the last abnormal shutdown'
    def cmd_RECOVER_PRINT(self, gcmd):
        print_stats = self.printer.lookup_object('print_stats')
        if print_stats.get_status(self.reactor.monotonic())['state'] in (
                'printing', 'paused'):
            raise gcmd.error('A print is already active')
        state = self.pending
        if state is None or not state.get('in_progress'):
            raise gcmd.error('No pending power-loss-recovery state')
        virtual_sdcard = self.printer.lookup_object('virtual_sdcard')
        filename = state['filename']
        full_path = os.path.join(virtual_sdcard.sdcard_dirname, filename)
        if not os.path.isfile(full_path):
            raise gcmd.error('Recovery file no longer exists: %s' % filename)
        actual_size = os.path.getsize(full_path)
        if state.get('file_size') and actual_size != state['file_size']:
            raise gcmd.error(
                'Recovery file size changed (%d -> %d bytes); refusing to '
                'resume %s' % (state['file_size'], actual_size, filename))
        file_position = state['file_position']
        if not (0 <= file_position < actual_size):
            raise gcmd.error('Recovery file position out of range')

        gcmd.respond_info('Recovering print %s at byte %d/%d'
                          % (filename, file_position, actual_size))
        # The resume below sets every heater itself.
        self._stop_holding_bed()
        # Never home Z with the part on the bed: Z homes on the probe,
        # wherever the nozzle is, i.e. into the print. The bed stays where it
        # stopped, so take Z from the snapshot, back the bed off the part,
        # then home only X and Y.
        x, y, z, e = state['position']
        self._restore_mesh(gcmd, state.get('bed_mesh'))
        self.gcode.run_script_from_command(
            'SET_KINEMATIC_POSITION Z=%.3f SET_HOMED=z'
            % state.get('toolhead_z', z))
        self.gcode.run_script_from_command('G91')
        self.gcode.run_script_from_command(
            'G1 Z%.3f F600' % self.min_z_clearance)
        self.gcode.run_script_from_command('G90')
        # Record the lift once the bed has made it, so a recovery cut short
        # from here on starts from where the bed is, not 5 mm off (#29)
        state = self._note_recovery_z(state)
        # The MCUs have only just booted; homing straight away left Y
        # slightly off. Let everything settle after the lift first.
        if self.home_delay > 0.:
            self.gcode.run_script_from_command('G4 P%d' % (self.home_delay * 1000.))
        self.gcode.run_script_from_command('G28 X Y')
        tool = state.get('tool')
        if tool is not None:
            heater = 'extruder' if tool == 0 else 'extruder%d' % tool
            self.gcode.run_script_from_command(
                'AFC_SELECT_TOOL TOOL=%s' % heater)
        self._heat_up(state.get('heater_targets', {}))
        toolhead = self.printer.lookup_object('toolhead')
        cur_z = toolhead.get_position()[2]
        safe_z = max(z + self.min_z_clearance, cur_z)
        # x, y, z are toolhead coordinates, but G1 adds the G-code offsets
        # the tool select just applied: take them off so the nozzle goes
        # back to exactly where it was.
        gm_status = self.printer.lookup_object('gcode_move').get_status(
            self.reactor.monotonic())
        off = [gm_status['position'][i] - gm_status['gcode_position'][i]
               for i in range(3)]
        self.gcode.run_script_from_command('G90')
        self.gcode.run_script_from_command('G1 Z%.3f F600' % (safe_z - off[2]))
        self._travel_to(x - off[0], y - off[1])
        self.gcode.run_script_from_command('G1 Z%.3f F600' % (z - off[2]))
        # The file's E values are in G-code coordinates (after its own G92).
        gcode_e = state.get('gcode_position', [None] * 4)[3]
        self.gcode.run_script_from_command(
            'G92 E%.5f' % (e if gcode_e is None else gcode_e))
        if not state.get('absolute_coord', True):
            self.gcode.run_script_from_command('G91')
        if state.get('absolute_extrude', True):
            self.gcode.run_script_from_command('M82')
        else:
            self.gcode.run_script_from_command('M83')
        self.gcode.run_script_from_command(
            'M220 S%.1f' % (state.get('speed_factor', 1.) * 100.))
        self.gcode.run_script_from_command(
            'M221 S%.1f' % (state.get('extrude_factor', 1.) * 100.))
        fan_speed = state.get('fan_speed', 0.)
        self.gcode.run_script_from_command('M106 S%d' % round(fan_speed * 255))
        self._restore_macro_variables(gcmd, state.get('macro_variables') or {})
        # Kept until the first snapshot replaces it, in case the power goes
        # again before. The bed is at the print now, no longer lifted.
        self._last_snapshot = self._note_recovery_z(state)
        self.gcode.run_script_from_command('M23 %s' % filename)
        self._restore_print_stats(print_stats, state)
        self.gcode.run_script_from_command('M26 S%d' % file_position)
        virtual_sdcard.note_resumed_print()
        self._arm_next_print = True
        self.gcode.run_script_from_command('M24')
        self.pending = None

    def _note_recovery_z(self, state):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()
        state = dict(state, toolhead_z=toolhead.get_position()[2])
        self.pending = state
        self._write_state(state)
        return state

    def _heat_up(self, heater_targets):
        # The bed and other heaters first, then the hotends two at a time,
        # each group up to temperature before the next: all four hotends
        # heating at once draw more than the power supply gives and it shuts off
        heaters = self.printer.lookup_object('heaters')
        sensors = dict((n.split()[-1], n) for n in
                       heaters.get_status(self.reactor.monotonic())
                       ['available_heaters'])
        on = [(n, t) for n, t in heater_targets.items() if t > 0]
        others = [(n, t) for n, t in on if not n.startswith('extruder')]
        tools = sorted((h for h in on if h[0].startswith('extruder')),
                       key=lambda h: int(h[0][len('extruder'):] or 0))
        for group in [others] + [tools[i:i + 2] for i in range(0, len(tools), 2)]:
            for name, target in group:
                self.gcode.run_script_from_command(
                    'SET_HEATER_TEMPERATURE HEATER=%s TARGET=%.1f' % (name, target))
            for name, target in group:
                self.gcode.run_script_from_command(
                    'TEMPERATURE_WAIT SENSOR="%s" MINIMUM=%.1f'
                    % (sensors.get(name, name), target - 2.))

    def _travel_to(self, x, y):
        # G-code X/Y. Beside the docks (past prep_approach_x) the way back is
        # RESUME's: out of the purge bucket, inboard to prep_approach_x, and a
        # point past it along that lane, Y first, so the head never cuts
        # across a parked tool (#28).
        toolchanger = self.printer.lookup_object(self.toolchanger_name, None)
        if toolchanger is None:
            self.gcode.run_script_from_command('G1 X%.3f Y%.3f F6000' % (x, y))
            return
        now = self.reactor.monotonic()
        lane = toolchanger.get_status(now)['prep_approach_x']
        cur_x = self.printer.lookup_object('gcode_move').get_status(now)[
            'gcode_position'][0]
        if cur_x > lane + .001:
            self.gcode.run_script_from_command('C5_LEAVE_PURGE_BUCKET')
            self.gcode.run_script_from_command('G1 X%.3f F6000' % lane)
        if x > lane + .001:
            self.gcode.run_script_from_command('G1 Y%.3f F6000' % y)
            self.gcode.run_script_from_command('G1 X%.3f F6000' % x)
        else:
            self.gcode.run_script_from_command('G1 X%.3f Y%.3f F6000' % (x, y))

    def _macro_variables(self):
        saved = {}
        for macro, variable in self.macro_variables:
            obj = self.printer.lookup_object('gcode_macro ' + macro, None)
            if obj is None or variable not in obj.variables:
                continue
            value = obj.variables[variable]
            try:
                json.dumps(value)
            except (TypeError, ValueError):
                continue
            saved['%s:%s' % (macro, variable)] = value
        return saved

    def _restore_macro_variables(self, gcmd, saved):
        # As SET_GCODE_VARIABLE does it, without parsing the value again
        for key, value in saved.items():
            macro, _, variable = key.partition(':')
            obj = self.printer.lookup_object('gcode_macro ' + macro, None)
            if obj is None or variable not in obj.variables:
                gcmd.respond_info('Could not restore %s' % key)
                continue
            variables = dict(obj.variables)
            variables[variable] = value
            obj.variables = variables

    def _restore_mesh(self, gcmd, mesh):
        bed_mesh = self.printer.lookup_object('bed_mesh', None)
        if not mesh or bed_mesh is None:
            return
        try:
            z_mesh = ZMesh(mesh['params'], mesh.get('name'))
            z_mesh.build_mesh(mesh['points'])
            bed_mesh.set_mesh(z_mesh)
        except Exception as e:
            gcmd.respond_info('Could not restore the bed mesh: %s' % e)

    def _restore_print_stats(self, print_stats, state):
        # M23 reset these; note_start keeps a start time already set
        total = state.get('total_duration') or 0.
        printed = state.get('print_duration') or 0.
        print_stats.print_start_time = self.reactor.monotonic() - total
        print_stats.prev_pause_duration = max(0., total - printed)
        print_stats.init_duration = 0.
        print_stats.filament_used = state.get('filament_used') or 0.
        print_stats.info_total_layer = state.get('total_layer')
        print_stats.info_current_layer = state.get('current_layer')

    cmd_CLEAR_POWER_LOSS_RECOVERY_help ='Discard any pending power-loss-recovery state'
    def cmd_CLEAR_POWER_LOSS_RECOVERY(self, gcmd):
        holding = self._bed_target is not None
        self._write_state({'in_progress': False})
        self.pending = None
        self._stop_holding_bed()
        if holding:
            # The bed was only kept hot for the resume that was just declined.
            self.printer.lookup_object('heaters').turn_off_all_heaters()
            gcmd.respond_info('Power-loss-recovery state cleared; heaters off')
        else:
            gcmd.respond_info('Power-loss-recovery state cleared')


def load_config(config):
    return PowerLossRecovery(config)
