#!/usr/bin/env python3
"""
Anycubic ACE Pro (the first one) firmware updater, over its own USB cable

  1. iap_upgrade         size, CRC-16 and version: the ACE erases its staging area
  2. blocks of 64 bytes  each with its address, each confirmed with write_success
  3. iap_upgrade_finish  the ACE checks the CRC of it all, then restarts into it

The firmware that runs is only replaced after step 3, so an update that breaks
off before it leaves the old firmware in place. The ACE Pro also restarts by
itself when nothing talks to it for about 3 seconds, and can come back under
another tty name: it is looked up again by its USB port.

The protocol was worked out by Godless50 (ACE-PRO-v1.-NFC-UID) and Kobra-S1
(ACEPRO-katapult-bootloader), and used by decay71's multiACE, all GPLv3.

This file may be distributed under the terms of the GNU GPLv3 license.
"""
import argparse
import glob
import json
import os
import struct
import sys
import time

import serial

BAUD = 115200
STAGING = 0x08024000
APP = 0x08008000
MOST = STAGING - APP  # what fits in the staging area, and where it is copied to
BLOCK = 64
TRIES = 3


class Refused(Exception):
    """Trying again would not help."""


class Lost(Exception):
    """The ACE stopped answering, or a block went wrong: start over."""


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        byte ^= crc & 0xFF
        byte ^= (byte & 0x0F) << 4
        crc = ((byte << 8) | (crc >> 8)) ^ (byte >> 4) ^ (byte << 3)
    return crc & 0xFFFF


def frame(payload):
    return (b'\xff\xaa' + struct.pack('<H', len(payload)) + payload
            + struct.pack('<H', crc16(payload)) + b'\xfe')


def take_frames(buf):
    """Takes the complete frames out of buf and returns their payloads."""
    out = []
    while True:
        start = buf.find(b'\xff\xaa')
        if start < 0:
            del buf[:-1]  # the last byte can be half of a header
            return out
        del buf[:start]
        if len(buf) < 4:
            return out
        end = 4 + struct.unpack_from('<H', buf, 2)[0]
        if end > 4096:
            del buf[:2]
            continue
        if len(buf) < end + 3:
            return out
        payload = bytes(buf[4:end])
        if (struct.unpack_from('<H', buf, end)[0] != crc16(payload)
                or buf[end + 2] != 0xFE):
            del buf[:2]
            continue
        out.append(payload)
        del buf[:end + 3]


def check_image(data):
    """Raises Refused unless this is firmware for an ACE Pro."""
    if b'iap_upgrade' not in data:
        raise Refused('this is not firmware for an ACE Pro. Its file name starts '
                      'with ACE_, the one for an ACE 2 Pro with ACE2_')
    if len(data) > MOST:
        raise Refused('%d bytes do not fit, %d do' % (len(data), MOST))
    stack, entry = struct.unpack_from('<II', data)
    if stack >> 16 != 0x2000 or not APP <= entry < APP + len(data):
        raise Refused('the file is damaged: it does not start like ACE Pro firmware')


class Ace:
    def __init__(self, port):
        self.port = port
        self.usb = None  # sysfs folder of the USB device, when there is one
        self.ser = None
        self.buf = bytearray()
        self.last_id = 0

    def _tty(self):
        if self.usb is None:
            path = os.path.realpath('/sys/class/tty/%s/device'
                                    % os.path.basename(os.path.realpath(self.port)))
            while len(path) > 1 and os.path.dirname(path) != path:
                if os.path.exists(os.path.join(path, 'idVendor')):
                    self.usb = path
                    break
                path = os.path.dirname(path)
        if self.usb is None:
            return self.port
        names = glob.glob(self.usb + '/*/tty/tty*')
        return '/dev/' + os.path.basename(names[0]) if names else None

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def wait(self, seconds):
        """Opens the port again and again until the ACE answers: its get_info."""
        end = time.monotonic() + seconds
        why = 'it is not on USB'
        while time.monotonic() < end:
            self.close()
            self.buf = bytearray()
            try:
                tty = self._tty()
                if tty is not None:
                    self.ser = serial.Serial(tty, BAUD, timeout=0.02, write_timeout=2.,
                                             exclusive=True)
                    why = 'it does not answer on %s' % tty
                    return self.ask('get_info', timeout=1.5).get('result') or {}
            except (Lost, serial.SerialException, OSError) as e:
                if self.ser is None:
                    why = str(e)
            time.sleep(0.2)
        raise Refused('no ACE Pro found: %s' % why)

    def _reply(self, wanted, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                self.buf += self.ser.read(max(1, self.ser.in_waiting))
            except (serial.SerialException, OSError) as e:
                raise Lost('the ACE left USB (%s)' % e)
            for payload in take_frames(self.buf):
                try:
                    reply = json.loads(payload.decode('utf-8'))
                except ValueError:
                    continue
                if isinstance(reply, dict) and wanted(reply):
                    return reply
        raise Lost('no answer')

    def _send(self, payload):
        try:
            self.ser.write(frame(payload))
        except (serial.SerialException, OSError) as e:
            raise Lost('the ACE left USB (%s)' % e)

    def ask(self, method, params=None, timeout=4.):
        self.last_id += 1
        request = {'id': self.last_id, 'method': method}
        if params is not None:
            request['params'] = params
        self._send(json.dumps(request, separators=(',', ':')).encode('utf-8'))
        return self._reply(lambda reply: reply.get('id') == request['id'], timeout)

    def write_block(self, address, data):
        data += b'\xff' * (-len(data) % 4)  # it writes whole words
        self._send(b'\x55' + struct.pack('<IB', address, len(data)) + data)
        said = self._reply(lambda reply: 'write_' in str(reply.get('msg')), 3.)['msg'].strip()
        if said != 'write_success':
            raise Lost('the ACE could not write a block (%s)' % said)


def agreed(reply, *words):
    return not reply.get('code') and str(reply.get('msg')).strip() in words


def send(ace, data, version):
    """Steps 1 and 2."""
    reply = ace.ask('iap_upgrade', {'size': len(data), 'crc': crc16(data), 'version': version},
                    timeout=20.)
    if not agreed(reply, 'success', 'upgrading'):
        raise Refused('the ACE refused the update: %s' % reply)
    for at in range(0, len(data), BLOCK):
        ace.write_block(STAGING + at, data[at:at + BLOCK])
        sys.stdout.write('\r  [flash] %5.1f%%' % (min(at + BLOCK, len(data)) * 100. / len(data)))
        sys.stdout.flush()
    print()


def update(ace, data, version):
    for left in reversed(range(TRIES)):
        try:
            send(ace, data, version)
            break
        except Lost as e:
            print()
            if not left:
                raise Refused('%s. The ACE keeps the firmware it had' % e)
            print('[retry] %s, starting over' % e)
            ace.wait(30.)
    try:
        reply = ace.ask('iap_upgrade_finish', {}, timeout=10.)
    except Lost:
        # it can restart before its answer is out
        print('[finish] The ACE restarted without confirming, check its version')
    else:
        if not agreed(reply, 'success', 'Upgrade_success'):
            raise Refused('the ACE did not accept the image (%s). It keeps the firmware it had'
                          % str(reply.get('msg')).strip())
        print('[finish] The ACE checked the image, now it restarts')
    # So that the one that still runs isn't taken for the new one
    time.sleep(2.)


def main():
    parser = argparse.ArgumentParser(description='ACE Pro firmware updater')
    parser.add_argument('port', help='serial port, such as /dev/ttyACM0')
    parser.add_argument('firmware', help='ACE Pro firmware (.bin)')
    parser.add_argument('--version', default='1.3.863',
                        help='version to announce (default: %(default)s, as all known images do)')
    parser.add_argument('--dry-run', action='store_true',
                        help='check the file and the connection, write nothing')
    parser.add_argument('--yes', '-y', action='store_true', help="don't ask first")
    args = parser.parse_args()

    ace = Ace(args.port)
    try:
        with open(args.firmware, 'rb') as f:
            data = f.read()
        check_image(data)
        print('[firmware] %d bytes, CRC 0x%04X' % (len(data), crc16(data)))
        print('[version] The ACE runs %s' % ace.wait(20.).get('firmware', 'an unknown version'))
        if args.dry_run:
            print('[dry-run] The file and the connection are fine, nothing was written')
            return 0
        if not args.yes:
            if input('Flash it? [y/N] ').strip().lower() not in ('y', 'yes'):
                return 0
            ace.wait(20.)
        ace.ask('drying_stop')
        update(ace, data, args.version)
        try:
            new = ace.wait(40.)
        except Refused as e:
            raise Refused('the image is in, but after the restart %s. Switch the ACE off and on'
                          % e)
        print('[done] The ACE runs %s' % new.get('firmware', 'an unknown version'))
        return 0
    except (Refused, Lost) as e:
        print('[FAILED] %s' % e)
        return 1
    finally:
        ace.close()


if __name__ == '__main__':
    sys.exit(main())
