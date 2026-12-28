"""A missing ACE: what the wait for it may not hold up, and what the log says."""

import ast
import contextlib
import glob
import os
import pathlib
import tempfile
import time
import types
import unittest
from typing import Callable, List
from unittest import mock

SOURCE = (pathlib.Path(__file__).resolve().parents[1]
          / 'klippy' / 'extras' / 'AFC_ACE.py').read_text(encoding='utf-8')


def load(*names, **namespace):
    """The named functions and methods, without importing Linux-only Klippy."""
    found = [n for n in ast.walk(ast.parse(SOURCE))
             if isinstance(n, ast.FunctionDef) and n.name in names]
    namespace.update(os=os, glob=glob, time=time, contextlib=contextlib,
                     List=List, Callable=Callable)
    exec(compile(ast.Module(body=found, type_ignores=[]), 'AFC_ACE.py', 'exec'), namespace)
    return namespace


class Reactor:
    """Time passes only in pause(), as nothing else runs in between."""

    def __init__(self):
        self.now = 50.
        self.longest = 0.

    def monotonic(self):
        return self.now

    def pause(self, waketime):
        self.longest = max(self.longest, waketime - self.now)
        self.now = waketime


class MissingAceTest(unittest.TestCase):
    def wait(self, appears_at, uptime='50.0 1.0', wait=20.):
        reactor = Reactor()
        unit = types.SimpleNamespace(
            missing_ace_wait=wait,
            printer=types.SimpleNamespace(get_reactor=lambda: reactor),
            _ace_hardware_present=lambda: reactor.now >= appears_at)
        method = load('_wait_for_ace_hardware')['_wait_for_ace_hardware']
        with mock.patch('builtins.open', mock.mock_open(read_data=uptime)), \
                mock.patch('time.sleep', side_effect=AssertionError('Klippy stands still')):
            return method(unit), reactor

    def test_the_mcu_clocks_are_read_while_it_waits(self):
        # A 32 bit clock is extended by reading it at least every half turn:
        # 3.58 s on the 600 MHz mainboard, asked for every 0.98 s
        found, reactor = self.wait(appears_at=1e9)
        self.assertFalse(found)
        self.assertEqual(reactor.now, 70.)
        self.assertLess(reactor.longest, 2 ** 31 / 600e6 - 0.9839)

    def test_an_ace_that_shows_up_late_is_used(self):
        found, reactor = self.wait(appears_at=57.)
        self.assertTrue(found)
        self.assertLess(reactor.now, 58.)

    def test_no_wait_long_after_the_boot(self):
        found, reactor = self.wait(appears_at=1e9, uptime='500.0 1.0')
        self.assertFalse(found)
        self.assertEqual(reactor.now, 50.)

    def test_both_kinds_of_usb_serial_chip_are_found(self):
        # CH343: cdc-acm, whose tty is the interface's. CH340: ch341, a
        # usb-serial driver, whose tty belongs to a port of the interface.
        with tempfile.TemporaryDirectory() as tmp:
            def device(name, tty, vendor, number='00'):
                iface = os.path.join(tmp, name, name + ':1.0')
                owner = iface if tty.startswith('ttyACM') else os.path.join(iface, tty)
                os.makedirs(os.path.join(owner, 'tty', tty))
                for path, value in ((os.path.join(tmp, name, 'idVendor'), vendor),
                                    (os.path.join(iface, 'bInterfaceNumber'), number)):
                    with open(path, 'w') as f:
                        f.write(value + '\n')
                os.symlink(owner, os.path.join(owner, 'tty', tty, 'device'))
                os.makedirs(os.path.join(tmp, 'class'), exist_ok=True)
                os.symlink(os.path.join(owner, 'tty', tty), os.path.join(tmp, 'class', tty))
            device('1-1.1', 'ttyUSB0', '1a86')
            device('1-1.3', 'ttyACM0', '1a86')
            device('1-1.4', 'ttyUSB1', '0403')
            device('1-1.5', 'ttyACM1', '1a86', number='02')
            real = glob.glob
            space = load('_sysfs_usb_ttys', '_usb_attr')
            space['glob'] = types.SimpleNamespace(
                glob=lambda p: real(p.replace('/sys/class/tty', os.path.join(tmp, 'class'))))
            self.assertEqual(
                space['_sysfs_usb_ttys'](lambda dev: space['_usb_attr'](dev, 'idVendor') == '1a86'),
                ['/dev/ttyACM0', '/dev/ttyUSB0'])

    def test_the_log_names_what_is_on_usb(self):
        with tempfile.TemporaryDirectory() as tmp:
            def device(name, tty=None, **attrs):
                for key, value in attrs.items():
                    path = os.path.join(tmp, name, key)
                    os.makedirs(os.path.dirname(path), exist_ok=True)
                    with open(path, 'w') as f:
                        f.write(value + '\n')
                if tty:
                    os.makedirs(os.path.join(tmp, name, name + '_1.0', 'tty', tty))
            device('1-1', idVendor='05e3', idProduct='0610', product='USB2.0 Hub', bDeviceClass='09')
            device('1-1.1', tty='ttyACM0', idVendor='1a86', idProduct='55d3',
                   product='USB Single Serial', bDeviceClass='02')
            device('1-1.2', idVendor='1a86', idProduct='55d3', bDeviceClass='02')
            device('1-1.1_1.0', bInterfaceNumber='00')
            real = glob.glob
            space = load('_usb_devices', '_usb_attr')
            space['glob'] = types.SimpleNamespace(
                glob=lambda p: real(p.replace('/sys/bus/usb/devices', tmp)))
            self.assertEqual(space['_usb_devices'](),
                             ['1a86:55d3 USB Single Serial (ttyACM0)', '1a86:55d3'])


if __name__ == '__main__':
    unittest.main()
