# Creator 5 host PWM buzzer. Works unmodified in either deployment:
# - Printer SoC (Klipper runs on the printer's own Linux board): the
#   cmd_pwm binary is on PATH there, so this calls it directly, with
#   the exact same programming sequence as creator5_beeper.py.
# - Tunneled (Klipper runs on an SBC, see opencreator-tunnel): cmd_pwm
#   doesn't exist on the SBC, so this forwards one line over the
#   gadget's 5th serial port (ttyGS4, USB interface 1.4) to the tunnel
#   bridge's beep control channel instead (printer/c5_bridge.py or
#   printer-socat/c5_socat.py's BeepServer/run_beep_server, which runs
#   the same sequence locally on the printer). Riding the USB link
#   itself, not the network, means it still works with no Wi-Fi/LAN on
#   the printer.
# Which path is used is auto-detected once at startup by checking
# whether cmd_pwm is on this host's PATH (then creator5_beeper.py does the
# work), so the same [section] works for both installs; the other options
# only matter for the tunneled case.
# Copyright (C) 2026
# This file may be distributed under the terms of the GNU GPLv3 license.
import http.client
import json
import os
import select
import shutil
import socket
import termios

from . import creator5_beeper

RETRY_TIME = 30.    # s without optional beeps after the bridge didn't answer
LINK_PORT = 7135    # OpenCreator's link with the printer (oc-plugin link)


class BeeperPortMissing(Exception):
    # Raised (instead of printer.command_error) when the tunnel's beep
    # serial port doesn't exist: that means this gadget was deliberately
    # set up without the 5th port (some boards' USB controllers can't
    # sustain 5 active gser functions under sustained traffic -- see
    # pi/c5-tunnel-gadget.sh), not that something is actually broken. It
    # is always treated as a silent skip, regardless of OPTIONAL=.
    pass


class BeeperUnreachable(Exception):
    # The printer's side didn't answer, as opposed to answering with an error
    pass


class Creator5RemoteBeeper:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.serial = config.get('serial', '/dev/ttyGS4')
        self.baud = config.getint('baud', 115200)
        self.timeout = config.getfloat('timeout', 4., above=0.)
        # When the serial port is missing (boards pinned to 4 tunnel ports
        # -- see BeeperPortMissing/pi/c5-tunnel-gadget.sh) or doesn't
        # answer, beeps go over the network: through OpenCreator's link if
        # the SBC and the printer are linked, or straight to the tunnel
        # bridge's beep listener (BEEP_NET_PORT in printer-socat/
        # c5_socat.py or printer/c5_bridge.py) if its address is set here.
        self.network_host = config.get('network_host', None)
        self.network_port = config.getint('network_port', 8411)
        self.reactor = self.printer.get_reactor()
        self._told_missing = False
        self._down_until = 0.
        aio = self.printer.load_object(config, 'aio_executor')
        self.executor = aio.allocate_executor('creator5_remote_beeper')
        self.gcode.register_command('C5_BUZZER', self.cmd_C5_BUZZER,
                                    desc='Sound the Creator 5 host PWM buzzer')

    def _open_serial(self):
        try:
            fd = os.open(self.serial, os.O_RDWR | os.O_NOCTTY)
        except FileNotFoundError:
            raise BeeperPortMissing(
                'tunnel serial %s not present' % (self.serial,))
        except OSError as exc:
            raise BeeperUnreachable(
                'cannot open tunnel serial %s: %s'
                % (self.serial, exc))
        try:
            speed = getattr(termios, 'B%d' % self.baud)
            iflag, oflag, cflag, lflag, ispeed, ospeed, cc = (
                termios.tcgetattr(fd))
            iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK
                       | termios.ISTRIP | termios.INLCR | termios.IGNCR
                       | termios.ICRNL | termios.IXON)
            oflag &= ~termios.OPOST
            lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                       | termios.ISIG | termios.IEXTEN)
            cflag &= ~(termios.CSIZE | termios.PARENB)
            cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
            cc[termios.VMIN] = 0
            cc[termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW,
                              [iflag, oflag, cflag, lflag, speed, speed, cc])
            # A tty's kernel read buffer outlives any one open()/close():
            # a reply that arrived after a previous call gave up and
            # closed its fd would otherwise sit here and be mistaken
            # for this call's reply. Discard it before writing.
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        return fd

    def _send_remote(self, duration_ms, frequency, level):
        line = "BEEP DURATION=%d FREQUENCY=%d LEVEL=%d\n" % (
            duration_ms, frequency, level)
        fd = self._open_serial()
        try:
            view = memoryview(line.encode('ascii'))
            deadline = self.reactor.monotonic() + self.timeout
            while view:
                ready = select.select([], [fd], [],
                                      max(0., deadline - self.reactor.monotonic()))
                if not ready[1]:
                    raise BeeperUnreachable('bridge write timed out')
                n = os.write(fd, view)
                view = view[n:]
            data = b""
            # The answer comes once the tone is over
            deadline = (self.reactor.monotonic() + self.timeout
                        + duration_ms / 1000.)
            while b"\n" not in data and len(data) < 256:
                remaining = deadline - self.reactor.monotonic()
                if remaining <= 0:
                    raise BeeperUnreachable('bridge did not respond')
                ready = select.select([fd], [], [], remaining)
                if not ready[0]:
                    continue
                chunk = os.read(fd, 256)
                if not chunk:
                    break
                data += chunk
        finally:
            os.close(fd)
        self._check_reply(data)

    def _check_reply(self, data):
        reply = data.split(b"\n", 1)[0].decode('utf-8', 'replace').strip()
        if reply != 'OK':
            raise self.printer.command_error(
                'Creator 5 buzzer command failed: %s'
                % (reply or 'no response',))

    def _send_network(self, duration_ms, frequency, level):
        line = "BEEP DURATION=%d FREQUENCY=%d LEVEL=%d\n" % (
            duration_ms, frequency, level)
        try:
            with socket.create_connection(
                    (self.network_host, self.network_port),
                    timeout=self.timeout) as sock:
                sock.sendall(line.encode('ascii'))
                # The answer comes once the tone is over
                sock.settimeout(self.timeout + duration_ms / 1000.)
                data = b""
                while b"\n" not in data and len(data) < 256:
                    chunk = sock.recv(256)
                    if not chunk:
                        break
                    data += chunk
        except OSError as exc:
            raise BeeperUnreachable(
                'network bridge unreachable at %s:%d: %s'
                % (self.network_host, self.network_port, exc))
        self._check_reply(data)

    def _send_link(self, duration_ms, frequency, level):
        """Beep through OpenCreator's link; False when there is none."""
        conn = http.client.HTTPConnection('127.0.0.1', LINK_PORT,
                                          timeout=self.timeout)
        try:
            try:
                conn.connect()
            except OSError:
                return False
            conn.sock.settimeout(2. * self.timeout + duration_ms / 1000.)
            conn.request('POST', '/peer/beep', json.dumps({
                'duration': duration_ms, 'frequency': frequency,
                'level': level}), {'Content-Type': 'application/json'})
            response = conn.getresponse()
            data = response.read(1024).decode('utf-8', 'replace')
        except (OSError, http.client.HTTPException) as exc:
            raise BeeperUnreachable('link to the printer: %s' % (exc,))
        finally:
            conn.close()
        if response.status != 200:
            try:
                data = json.loads(data)['error']
            except (ValueError, KeyError, TypeError):
                pass
            raise BeeperUnreachable('link to the printer: %s' % (data,))
        return True

    def _beep(self, duration_ms, frequency, level):
        try:
            self._send_remote(duration_ms, frequency, level)
        except (BeeperPortMissing, BeeperUnreachable):
            # No gadget serial port for the beep channel (board pinned to 4
            # tunnel ports), or nobody at its other end
            if self.network_host:
                self._send_network(duration_ms, frequency, level)
            elif not self._send_link(duration_ms, frequency, level):
                raise

    def cmd_C5_BUZZER(self, gcmd):
        duration_ms = gcmd.get_int('DURATION', 5000, minval=1,
                                   maxval=30000)
        frequency = gcmd.get_int('FREQUENCY', 2500, minval=20, maxval=20000)
        level = gcmd.get_int('LEVEL', 100, minval=0, maxval=100)
        optional = gcmd.get_int('OPTIONAL', 0, minval=0, maxval=1)
        if optional and self.reactor.monotonic() < self._down_until:
            return      # each note of a tune would wait for its own timeout
        try:
            self.executor.submit(self._beep, duration_ms, frequency, level)
            self._down_until = 0.
        except BeeperPortMissing as exc:
            if not self._told_missing:
                self._told_missing = True
                gcmd.respond_info(
                    'Creator 5 buzzer: %s; beeps are skipped. To send them'
                    ' over the network, run oc-plugin link on the printer'
                    % (exc,))
        except (BeeperUnreachable, self.printer.command_error) as exc:
            if isinstance(exc, BeeperUnreachable):
                self._down_until = self.reactor.monotonic() + RETRY_TIME
            if not optional:
                raise self.printer.command_error(
                    'Creator 5 buzzer: %s' % (exc,))
            gcmd.respond_info('Creator 5 buzzer unavailable; tune skipped: %s'
                              % (exc,))


def load_config(config):
    if shutil.which(config.get('command', 'cmd_pwm')):
        # The tunneled options are allowed here too, just not used
        for option in ('serial', 'baud', 'timeout', 'network_host',
                       'network_port'):
            config.get(option, None)
        return creator5_beeper.Creator5Beeper(config)
    config.get('channel', None)
    return Creator5RemoteBeeper(config)
