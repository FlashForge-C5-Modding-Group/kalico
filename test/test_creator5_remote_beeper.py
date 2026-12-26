import http.server
import importlib.util
import json
import os
import pty
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

EXTRAS = Path(__file__).resolve().parents[1] / 'klippy' / 'extras'
package = types.ModuleType('c5_extras')
package.__path__ = [str(EXTRAS)]
sys.modules['c5_extras'] = package
SPEC = importlib.util.spec_from_file_location(
    'c5_extras.creator5_remote_beeper', EXTRAS / 'creator5_remote_beeper.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class CommandError(Exception):
    pass


class GCmd:
    def __init__(self, **params):
        self.params = params
        self.messages = []

    def get_int(self, name, default, **kwargs):
        return self.params.get(name, default)

    def respond_info(self, message):
        self.messages.append(message)


class RemoteBeeperTest(unittest.TestCase):
    def setUp(self):
        self.bridge, slave = pty.openpty()
        self.addCleanup(os.close, self.bridge)
        self.addCleanup(os.close, slave)
        b = self.beeper = MODULE.Creator5RemoteBeeper.__new__(
            MODULE.Creator5RemoteBeeper)
        b.printer = mock.Mock(command_error=CommandError)
        b.serial, b.baud, b.timeout = os.ttyname(slave), 115200, .2
        b.network_host, b.network_port = None, 8411
        b._told_missing, b._down_until = False, 0.
        patcher = mock.patch.object(MODULE, 'LINK_PORT', 1)     # not linked
        patcher.start()
        self.addCleanup(patcher.stop)
        b.reactor = mock.Mock(monotonic=time.monotonic)
        b.executor = mock.Mock()
        b.executor.submit.side_effect = lambda fn, *args: fn(*args)

    def answer(self, reply, after):
        def run():
            os.read(self.bridge, 256)
            time.sleep(after)
            os.write(self.bridge, reply)
        thread = threading.Thread(target=run)
        thread.start()
        self.addCleanup(thread.join)

    def test_waits_for_a_tone_longer_than_the_timeout(self):
        self.answer(b'OK\n', .6)
        self.beeper.cmd_C5_BUZZER(GCmd(DURATION=600))

    def test_a_dead_bridge_doesnt_hold_up_every_note_of_a_tune(self):
        gcmd = GCmd(DURATION=1, OPTIONAL=1)
        start = time.monotonic()
        for _ in range(16):
            self.beeper.cmd_C5_BUZZER(gcmd)
        self.assertLess(time.monotonic() - start, .5)
        self.assertEqual(len(gcmd.messages), 1)
        with self.assertRaisesRegex(CommandError, 'did not respond'):
            self.beeper.cmd_C5_BUZZER(GCmd(DURATION=1))

    def test_a_dead_serial_port_uses_the_network(self):
        self.beeper.network_host = 'printer'
        with mock.patch.object(self.beeper, '_send_network') as send:
            self.beeper.cmd_C5_BUZZER(GCmd(DURATION=1))
        send.assert_called_once_with(1, 2500, 100)

    def link(self, status, body):
        got = []

        class Link(http.server.BaseHTTPRequestHandler):
            def do_POST(self):
                size = int(self.headers['Content-Length'])
                got.append((self.path, json.loads(self.rfile.read(size))))
                self.send_response(status)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass
        server = http.server.HTTPServer(('127.0.0.1', 0), Link)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        patcher = mock.patch.object(MODULE, 'LINK_PORT', server.server_port)
        patcher.start()
        self.addCleanup(patcher.stop)
        return got

    def test_no_serial_port_uses_the_link(self):
        got = self.link(200, b'{"ok": true}')
        self.beeper.serial = '/dev/not-there'
        gcmd = GCmd(DURATION=5, LEVEL=40)
        self.beeper.cmd_C5_BUZZER(gcmd)
        self.assertEqual(got, [('/peer/beep', {
            'duration': 5, 'frequency': 2500, 'level': 40})])
        self.assertEqual(gcmd.messages, [])

    def test_a_link_error_is_shown(self):
        self.link(502, b'{"error": "couldn\'t reach the printer"}')
        self.beeper.serial = '/dev/not-there'
        with self.assertRaisesRegex(CommandError, "couldn't reach"):
            self.beeper.cmd_C5_BUZZER(GCmd(DURATION=5))

    def test_works_again_once_the_port_is_there(self):
        there, self.beeper.serial = self.beeper.serial, '/dev/not-there'
        gcmd = GCmd(DURATION=1)
        self.beeper.cmd_C5_BUZZER(gcmd)
        self.beeper.cmd_C5_BUZZER(gcmd)
        self.assertEqual(len(gcmd.messages), 1)
        self.beeper.serial = there
        self.answer(b'OK\n', 0)
        self.beeper.cmd_C5_BUZZER(gcmd)
        self.assertEqual(len(gcmd.messages), 1)

    def test_an_error_from_the_printer_is_shown(self):
        self.answer(b'ERROR cmd_pwm failed\n', 0)
        with self.assertRaisesRegex(CommandError, 'cmd_pwm failed'):
            self.beeper.cmd_C5_BUZZER(GCmd(DURATION=1))


if __name__ == '__main__':
    unittest.main()
