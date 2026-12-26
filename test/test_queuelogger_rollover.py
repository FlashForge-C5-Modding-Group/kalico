import importlib.util
import logging
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock


SPEC = importlib.util.spec_from_file_location(
    'queuelogger', Path(__file__).resolve().parents[1]
    / 'klippy' / 'queuelogger.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class QueueLoggerRolloverTests(unittest.TestCase):
    def test_banner_does_not_reenter_rotating_emit(self):
        with tempfile.TemporaryDirectory() as directory:
            log_path = Path(directory) / 'printer.log'
            listener = MODULE.QueueListener(str(log_path), False)
            try:
                listener.set_rollover_info('config', 'saved config')
                listener.setFormatter(logging.Formatter('%(message)s'))
                with mock.patch.object(listener, 'shouldRollover',
                                       return_value=True):
                    listener.doRollover()
                self.assertIn('saved config', log_path.read_text())
                self.assertIn('Log rollover', log_path.read_text())
            finally:
                listener.stop()
                listener.close()

    def test_stale_rollover_clock_does_not_repeat_same_day(self):
        with tempfile.TemporaryDirectory() as directory:
            listener = MODULE.QueueListener(
                str(Path(directory) / 'printer.log'), False)
            try:
                listener.doRollover()
                listener.rolloverAt = 0
                record = logging.makeLogRecord({'msg': 'test'})
                self.assertFalse(listener.shouldRollover(record))
            finally:
                listener.stop()
                listener.close()

    def make(self, directory, max_log=1000, max_old=2500):
        for name, value in (('MAX_LOG_SIZE', max_log),
                            ('MAX_OLD_SIZE', max_old)):
            patch = mock.patch.object(MODULE, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        listener = MODULE.QueueListener(
            str(Path(directory) / 'printer.log'), False)
        listener.setFormatter(logging.Formatter('%(message)s'))
        return listener

    def test_full_log_rolls_over_again_and_again_on_one_day(self):
        with tempfile.TemporaryDirectory() as directory:
            listener = self.make(directory)
            listener.set_rollover_info('config', 'saved config')
            for i in range(120):
                listener.bg_queue.put(logging.makeLogRecord(
                    {'msg': 'line %03d %s' % (i, 'x' * 90)}))
            listener.stop()
            listener.close()
            old = sorted((p for p in Path(directory).iterdir()
                          if p.name != 'printer.log'),
                         key=lambda p: int(p.suffix[1:]))
            self.assertEqual(len(old), 2)
            self.assertLessEqual(sum(p.stat().st_size for p in old), 2500)
            text = ''.join(p.read_text() for p in old)
            text += (Path(directory) / 'printer.log').read_text()
            kept = [l[5:8] for l in text.splitlines()
                    if l.startswith('line')]
            # Only the oldest lines are gone, none in between
            self.assertEqual(kept, ['%03d' % i for i in range(
                120 - len(kept), 120)])
            self.assertIn('saved config',
                          (Path(directory) / 'printer.log').read_text())

    def test_old_logs_are_cleaned_up_at_start(self):
        with tempfile.TemporaryDirectory() as directory:
            def add(name, size, age):
                path = Path(directory) / name
                path.write_text('x' * size)
                os.utime(path, (1e9 - age, 1e9 - age))
            for age in range(1, 9):
                add('printer.log.2026-12-%02d' % (20 - age), 100, age)
            add('printer.log.2026-12-20_01-02-03.1', 2200, 0)
            others = ('printer.log.bak', 'moonraker.log.2026-12-01',
                      'printer.log.2026-12-01.txt')
            for name in others:
                add(name, 5000, 50)
            listener = self.make(directory)
            listener.stop()
            listener.close()
            self.assertEqual(
                {p.name for p in Path(directory).iterdir()},
                {'printer.log', 'printer.log.2026-12-20_01-02-03.1',
                 'printer.log.2026-12-19', 'printer.log.2026-12-18',
                 'printer.log.2026-12-17', *others})

    def test_newest_old_log_is_kept_whatever_its_size(self):
        with tempfile.TemporaryDirectory() as directory:
            big = Path(directory) / 'printer.log.2026-12-20'
            big.write_text('x' * 9000)
            listener = self.make(directory)
            listener.stop()
            listener.close()
            self.assertTrue(big.exists())


if __name__ == '__main__':
    unittest.main()
