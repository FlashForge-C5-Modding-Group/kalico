"""The ACE Pro's updater, against a pretend ACE Pro on a pseudo terminal."""
import importlib.util
import json
import os
import pathlib
import select
import struct
import subprocess
import sys
import tempfile
import threading
import tty
import unittest

UPDATER = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'ace1-ota-update.py'
_SPEC = importlib.util.spec_from_file_location('ace1_ota_update', UPDATER)
ota = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(ota)


def image(size=1001, tail=b''):
    head = struct.pack('<II', 0x20009b50, ota.APP + 0x81) + b'iap_upgrade'
    return head + bytes(i * 7 % 251 for i in range(size - len(head) - len(tail))) + tail


class Ace(threading.Thread):
    """Erases, writes only what is erased, and runs the staged image only once
    its CRC is right. Each fault happens once."""

    def __init__(self, port, **faults):
        super().__init__(daemon=True)
        self.port = port
        self.faults = faults
        self.running = b'old'
        self.seen = []
        self.master = None
        self.stop = False
        self.plug_in()

    def plug_in(self):
        if self.master is not None:
            os.close(self.master)
        self.master, slave = os.openpty()
        tty.setraw(slave)
        if os.path.lexists(self.port):
            os.unlink(self.port)
        os.symlink(os.ttyname(slave), self.port)
        os.close(slave)
        self.buf = bytearray()
        self.staged = None

    def answer(self, request, msg='success', code=0, **result):
        os.write(self.master, b'noise\xff' + ota.frame(json.dumps(
            {'id': request, 'code': code, 'msg': msg, 'result': result}).encode()))

    def run(self):
        while not self.stop:
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            try:
                self.buf += os.read(self.master, 4096)
            except OSError:
                continue  # nobody has it open
            for payload in ota.take_frames(self.buf):
                if payload[:1] == b'\x55':
                    self.block(payload)
                else:
                    self.command(json.loads(payload))

    def block(self, payload):
        address, count = struct.unpack_from('<IB', payload, 1)
        at, data = address - ota.STAGING, payload[6:]
        fault = self.faults if at == 512 else {}
        if fault.pop('unplugged', None):
            return self.plug_in()
        if fault.pop('silent', None):
            return None
        if (fault.pop('bad_block', None) or len(data) != count or count % 4
                or set(self.staged[at:at + count]) != {0xFF}):
            return self.answer(0, ' write_error1')
        self.staged[at:at + count] = data
        self.answer(0, 'write_success')

    def command(self, request):
        method, number = request['method'], request['id']
        self.seen.append(method)
        if method == 'get_info':
            self.answer(number, firmware=self.running.decode('latin-1')[-3:])
        elif method == 'iap_upgrade':
            if self.faults.get('engineer'):
                return self.answer(number, 'FORBBIDEN: Engineer Mode')
            self.want = request['params']
            self.staged = bytearray(b'\xff' * ota.MOST)
            self.answer(number, 'upgrading')
        elif method == 'iap_upgrade_finish':
            new = bytes(self.staged[:self.want['size']])
            if self.faults.get('bad_image') or ota.crc16(new) != self.want['crc']:
                return self.answer(number, ' Upgrade_error')
            self.running = new
            if not self.faults.get('no_goodbye'):
                self.answer(number, 'Upgrade_success')
                select.select([], [], [], 0.2)
            self.plug_in()
        else:
            self.answer(number)


class UpdaterTests(unittest.TestCase):
    def flash(self, data, *more, **faults):
        with tempfile.TemporaryDirectory() as folder:
            file = os.path.join(folder, 'ACE_V1.bin')
            pathlib.Path(file).write_bytes(data)
            self.ace = ace = Ace(os.path.join(folder, 'ace'), **faults)
            ace.start()
            try:
                out = subprocess.run([sys.executable, str(UPDATER), ace.port, file, '--yes', *more],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=100)
            finally:
                ace.stop = True
                ace.join()
                os.close(ace.master)
            return out.returncode, out.stdout.decode()

    def test_the_new_firmware_runs_afterwards(self):
        new = image(tail=b'new')
        code, out = self.flash(new)
        self.assertEqual((code, self.ace.running), (0, new), out)
        self.assertIn('The ACE runs old', out)
        self.assertIn('[done] The ACE runs new', out)
        self.assertIn('drying_stop', self.ace.seen)

    def test_it_starts_over_after_a_problem(self):
        new = image(tail=b'new')
        for fault in ('unplugged', 'silent', 'bad_block'):
            with self.subTest(fault):
                code, out = self.flash(new, **{fault: True})
                self.assertEqual((code, self.ace.running), (0, new), out)
                self.assertEqual(self.ace.seen.count('iap_upgrade'), 2)

    def test_the_restart_can_swallow_the_answer(self):
        code, out = self.flash(image(tail=b'new'), no_goodbye=True)
        self.assertEqual(code, 0, out)
        self.assertIn('without confirming', out)
        self.assertIn('[done] The ACE runs new', out)

    def test_a_refusal_is_a_failure(self):
        for fault, said in (('engineer', 'refused the update'), ('bad_image', 'Upgrade_error')):
            with self.subTest(fault):
                code, out = self.flash(image(), **{fault: True})
                self.assertEqual((code, self.ace.running), (1, b'old'), out)
                self.assertIn(said, out)
                self.assertEqual(self.ace.seen.count('iap_upgrade'), 1)

    def test_dry_run_writes_nothing(self):
        code, out = self.flash(image(), '--dry-run')
        self.assertEqual((code, self.ace.seen), (0, ['get_info']), out)

    def test_wrong_files_never_reach_the_ace(self):
        for data in (b'', b'\0' * 500, image(ota.MOST + 4), b'\0' * 100 + image()):
            code, out = self.flash(data)
            self.assertEqual((code, self.ace.seen), (1, []), out)
            self.assertIn('[FAILED]', out)


if __name__ == '__main__':
    unittest.main()
