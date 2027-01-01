"""AFC_ACE_FLASH: frees the ACE's port, runs the updater, hands the port back."""

import importlib.util
import os
import pathlib
import tempfile
import textwrap
import time
import types
import unittest

_PATH = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'AFC_ACE_flash.py'
_SPEC = importlib.util.spec_from_file_location('AFC_ACE_flash', _PATH)
flash = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(flash)


ACE_PRO_IMAGE = b'\0' * 32 + b'iap_upgrade' + b'\0' * 21


class CommandError(Exception):
    pass


class GCmd:
    error = CommandError

    def __init__(self, **params):
        self.params = params
        self.messages = []

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_int(self, name, default, minval=None, maxval=None):
        return int(self.params.get(name, default))

    def respond_info(self, msg):
        self.messages.append(msg)


class Reactor:
    def __init__(self):
        self.posted = []

    def monotonic(self):
        return 0.

    def register_async_callback(self, fn):
        self.posted.append(fn)

    def register_callback(self, fn):
        self.posted.append(fn)

    def unregister_timer(self, timer):
        pass


class Conn:
    def __init__(self, port):
        self._resolved_port = port
        self._reconnect_enabled = True
        self._reconnect_timer = None
        self.events = []

    def disconnect(self):
        self.events.append(('disconnect', self._reconnect_enabled))

    def reconnect(self):
        self.events.append(('reconnect', self._reconnect_enabled))


class FlashTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        root = pathlib.Path(self.tmp.name)
        self.folder = root / 'ace_firmware'
        self.reactor = Reactor()
        self.state = 'standby'
        self.console = []
        self.conn = Conn('/dev/ttyACM0')
        printer = types.SimpleNamespace(
            get_start_args=lambda: {'config_file': str(root / 'printer.cfg')},
            get_reactor=lambda: self.reactor,
            lookup_object=lambda name, default=None: types.SimpleNamespace(
                get_status=lambda eventtime: {'state': self.state}))
        unit = types.SimpleNamespace(
            printer=printer, name='ACE_1', serial_port='auto', _ace=self.conn,
            gcode=types.SimpleNamespace(respond_info=self.console.append))
        self.unit = unit
        self.flasher = flash.ACE2Flash(unit)

    def fake_updater(self, code):
        script = pathlib.Path(self.tmp.name) / 'updater.py'
        script.write_text(textwrap.dedent('''
            import sys
            print("args " + " ".join(sys.argv[1:]))
            for i in range(1, 21):
                sys.stdout.write("\\r  [###] %%5.1f%%%%  chunk %%d/20" %% (i * 5, i))
            print()
            print("[done] Flash complete")
            sys.exit(%d)
        ''' % code))
        self.flasher.UPDATER = str(script)

    def run_flash(self, image=b'\0' * 64, **params):
        self.folder.mkdir(exist_ok=True)
        (self.folder / 'fw.bin').write_bytes(image)
        gcmd = GCmd(FILE='fw.bin', **params)
        self.flasher.cmd(gcmd)
        deadline = time.time() + 20
        while self.flasher.proc is not None and time.time() < deadline:
            for fn in self.reactor.posted[:]:
                self.reactor.posted.remove(fn)
                fn(0.)
            time.sleep(0.02)
        self.assertIsNone(self.flasher.proc, 'updater did not finish')
        return gcmd

    def test_flash_frees_the_port_then_hands_it_back(self):
        self.fake_updater(0)
        self.run_flash(FORCE='1')
        self.assertEqual(self.conn.events, [('disconnect', False), ('reconnect', True)])
        args = next(m for m in self.console if m.startswith('args '))
        self.assertIn('/dev/ttyACM0 %s --version 1.0.0 --yes --force'
                      % (self.folder / 'fw.bin'), args)
        progress = [m for m in self.console if m.startswith('ACE flash: ')]
        self.assertEqual(progress, ['ACE flash: %d%%' % p for p in range(10, 101, 10)])
        self.assertIn('[done] Flash complete', self.console)
        self.assertIn('updater finished', self.console[-1])

    def test_failed_flash_is_reported_and_afc_reconnects(self):
        self.fake_updater(1)
        self.run_flash()
        self.assertIn('flash FAILED (updater exit 1)', self.console[-1])
        self.assertEqual(self.conn.events[-1], ('reconnect', True))

    def test_ace_pro_has_its_own_updater(self):
        self.assertTrue(os.path.isfile(flash.ACEFlash.UPDATER))
        self.assertTrue(os.path.isfile(flash.ACE2Flash.UPDATER))
        self.flasher = flash.ACEFlash(self.unit)
        self.fake_updater(1)
        self.run_flash(image=ACE_PRO_IMAGE, FORCE='1')
        args = next(m for m in self.console if m.startswith('args '))
        self.assertTrue(args.endswith('fw.bin --version 1.3.863 --yes'), args)
        self.assertNotIn('FORCE', self.console[-1])

    def test_firmware_of_the_other_kind_never_reaches_the_port(self):
        for kind, image in ((flash.ACE2Flash, ACE_PRO_IMAGE), (flash.ACEFlash, b'\0' * 64)):
            self.flasher = kind(self.unit)
            with self.assertRaisesRegex(CommandError, 'is not for this ACE'):
                self.run_flash(image=image)
        self.assertEqual(self.conn.events, [])

    def test_refuses_during_a_print(self):
        self.state = 'paused'
        with self.assertRaises(CommandError):
            self.run_flash()
        self.assertEqual(self.conn.events, [])

    def test_file_must_be_in_the_firmware_folder(self):
        self.folder.mkdir()
        (self.folder / 'fw.bin').write_bytes(b'\0')
        (self.folder / 'notes.txt').write_text('x')
        both = ('.bin', '.swu')
        self.assertEqual(flash.resolve_firmware(str(self.folder), 'fw.bin', both),
                         os.path.join(str(self.folder), 'fw.bin'))
        for name in ('../printer.cfg', 'sub/fw.bin', 'notes.txt', 'missing.bin', '..', ''):
            self.assertIsNone(flash.resolve_firmware(str(self.folder), name, both), name)

    def test_listing_creates_the_folder_and_shows_firmware(self):
        gcmd = GCmd()
        self.flasher.cmd(gcmd)
        self.assertTrue(self.folder.is_dir())
        self.assertIn('No ACE firmware yet', gcmd.messages[-1])
        (self.folder / 'AFC_ACE2PRO.bin').write_bytes(b'\0')
        (self.folder / 'stock.swu').write_bytes(b'\0')
        self.flasher.cmd(gcmd)
        self.assertIn('AFC_ACE2PRO.bin\nstock.swu', gcmd.messages[-1])


_TPATH = pathlib.Path(__file__).resolve().parents[1] / 'klippy' / 'extras' / 'temperature_ace.py'
_TSPEC = importlib.util.spec_from_file_location('temperature_ace', _TPATH)
temperature_ace = importlib.util.module_from_spec(_TSPEC)
_TSPEC.loader.exec_module(temperature_ace)


class StaleWarningTests(unittest.TestCase):
    def test_no_stale_warning_while_flashing_but_kept_for_a_dropout(self):
        errors = []
        sensor = temperature_ace.TemperatureACE.__new__(temperature_ace.TemperatureACE)
        sensor._stale_logged = False
        sensor._log = lambda: types.SimpleNamespace(error=errors.append)
        flash_job = types.SimpleNamespace(proc=object())
        sensor._ace_unit = types.SimpleNamespace(_flash=flash_job)
        sensor._report_stale_cache(5.)
        self.assertEqual(errors, [])
        flash_job.proc = None
        sensor._report_stale_cache(5.)
        self.assertEqual(len(errors), 1)
        self.assertIn('ACE temperature data is stale', errors[0])


if __name__ == '__main__':
    unittest.main()
