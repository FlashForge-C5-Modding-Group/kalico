# Flash an ACE 2 Pro from the printer: AFC_ACE_FLASH UNIT=<unit> FILE=<file>
#
# Runs scripts/ace2-ota-update.py (the AFC add-on's updater: hakimio's IAP
# sequence, as the Kobra S1 does it) on the unit's serial port while AFC's
# connection to the unit is closed, and streams the updater's output to the
# console. Firmware files (.bin, or a Kobra S1 .swu) go in ace_firmware/ next
# to printer.cfg, so they can be uploaded from Fluidd or Mainsail.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os
import re
import subprocess
import sys
import threading

FIRMWARE_DIR = 'ace_firmware'
FIRMWARE_SUFFIXES = ('.bin', '.swu')
UPDATER = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'scripts',
    'ace2-ota-update.py'))
_PROGRESS = re.compile(r'\]\s*(\d+(?:\.\d+)?)%')


def firmware_dir(printer):
    config_file = printer.get_start_args().get('config_file', '')
    return os.path.join(os.path.dirname(os.path.abspath(config_file)), FIRMWARE_DIR)


def list_firmware(folder):
    try:
        names = os.listdir(folder)
    except OSError:
        return []
    return sorted(n for n in names if n.lower().endswith(FIRMWARE_SUFFIXES)
                  and os.path.isfile(os.path.join(folder, n)))


def resolve_firmware(folder, name):
    # Only a file directly in the firmware folder: FILE is never a path
    if not name or os.path.basename(name) != name or name in ('.', '..'):
        return None
    path = os.path.join(folder, name)
    if not name.lower().endswith(FIRMWARE_SUFFIXES) or not os.path.isfile(path):
        return None
    return path


class ProgressFilter:
    """Turns the updater's output into console lines: the progress bar (one
    \\r-separated update per chunk) only every 10%, everything else as is."""

    def __init__(self):
        self.next_pct = 10.

    def __call__(self, line):
        line = line.strip()
        if not line:
            return None
        match = _PROGRESS.search(line)
        if match is None:
            return line
        pct = float(match.group(1))
        if pct < self.next_pct:
            return None
        while self.next_pct <= pct:
            self.next_pct += 10.
        return 'ACE flash: %.0f%%' % pct


class ACE2Flash:
    cmd_help = 'Flash ACE 2 Pro firmware from the ace_firmware folder (no FILE lists it)'

    def __init__(self, unit):
        self.unit = unit
        self.printer = unit.printer
        self.gcode = unit.gcode
        self.reactor = self.printer.get_reactor()
        self.proc = None

    def cmd(self, gcmd):
        folder = firmware_dir(self.printer)
        name = gcmd.get('FILE', None)
        if name is None:
            os.makedirs(folder, exist_ok=True)
            files = list_firmware(folder)
            if files:
                gcmd.respond_info('ACE firmware in %s:\n%s\nFlash one with AFC_ACE_FLASH '
                                  'UNIT=%s FILE=<name>' % (folder, '\n'.join(files), self.unit.name))
            else:
                gcmd.respond_info('No ACE firmware yet: upload a .bin (or a Kobra S1 .swu) '
                                  'to %s' % folder)
            return
        if self.proc is not None:
            raise gcmd.error('An ACE flash is already running')
        stats = self.printer.lookup_object('print_stats', None)
        if stats is not None and stats.get_status(self.reactor.monotonic())['state'] in (
                'printing', 'paused'):
            raise gcmd.error('Finish or cancel the print before flashing the ACE')
        path = resolve_firmware(folder, name)
        if path is None:
            raise gcmd.error('No firmware %r in %s (a .bin or .swu file name)' % (name, folder))
        if not os.path.isfile(UPDATER):
            raise gcmd.error('ACE updater missing: %s' % UPDATER)
        conn = self.unit._ace
        port = gcmd.get('PORT', None) or getattr(conn, '_resolved_port', None)
        if not port and self.unit.serial_port.strip().lower() != 'auto':
            port = self.unit.serial_port
        if not port:
            raise gcmd.error('ACE %s is not connected, so its port is unknown: give '
                             'PORT=/dev/ttyACM0 (or whichever it is)' % self.unit.name)
        # The updater only sends this in the upgrade announcement and skips the
        # flash when the unit already reports it; the image keeps its own.
        args = [sys.executable, '-u', UPDATER, port, path,
                '--version', gcmd.get('VERSION', '1.0.0'), '--yes']
        if gcmd.get_int('FORCE', 0, minval=0, maxval=1):
            args.append('--force')
        if gcmd.get_int('DRY_RUN', 0, minval=0, maxval=1):
            args.append('--dry-run')
        # Free the port, and keep AFC off it until the updater is done
        if conn is not None:
            conn._reconnect_enabled = False
            if conn._reconnect_timer is not None:
                self.reactor.unregister_timer(conn._reconnect_timer)
                conn._reconnect_timer = None
            conn.disconnect()
        try:
            self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL)
        except OSError as e:
            self._resume(conn)
            raise gcmd.error('Could not start the ACE updater: %s' % e)
        gcmd.respond_info('ACE %s: flashing %s on %s. AFC leaves this unit alone until it '
                          'finishes; do not restart Klipper meanwhile.' % (self.unit.name, name, port))
        threading.Thread(target=self._pump, args=(self.proc, conn), daemon=True).start()

    def _post(self, fn):
        self.reactor.register_async_callback(lambda eventtime: fn())

    def _pump(self, proc, conn):
        # Updater thread: never touches Klipper directly, only through _post
        progress = ProgressFilter()
        pending = b''
        while True:
            data = proc.stdout.read1(4096)
            if not data:
                break
            parts = re.split(rb'[\r\n]', pending + data)
            pending = parts.pop()
            for part in parts:
                msg = progress(part.decode('utf-8', 'replace'))
                if msg:
                    self._post(lambda m=msg: self.gcode.respond_info(m))
        msg = progress(pending.decode('utf-8', 'replace'))
        if msg:
            self._post(lambda m=msg: self.gcode.respond_info(m))
        code = proc.wait()
        self._post(lambda: self._finished(code, conn))

    def _finished(self, code, conn):
        self.proc = None
        if code == 0:
            self.gcode.respond_info('ACE %s: updater finished; AFC reconnects once the ACE '
                                    'is back on' % self.unit.name)
        else:
            self.gcode.respond_info('ACE %s: flash FAILED (updater exit %d). Power cycle the '
                                    'ACE and flash again with FORCE=1' % (self.unit.name, code))
        self._resume(conn)

    def _resume(self, conn):
        if conn is not None:
            conn._reconnect_enabled = True
            conn.reconnect()
        else:
            self.reactor.register_callback(self.unit._watch_for_ace)
