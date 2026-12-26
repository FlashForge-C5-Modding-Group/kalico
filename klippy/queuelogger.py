# Code to implement asynchronous logging from a background thread
#
# Copyright (C) 2016-2019  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import logging.handlers
import os
import queue
import re
import threading
import time

# A log that reaches this size is rolled over before the day is over
MAX_LOG_SIZE = 10 * 1024 * 1024
# The old logs kept: this many, and this large together (the newest always)
MAX_OLD_LOGS = 5
MAX_OLD_SIZE = 25 * 1024 * 1024


# Class to forward all messages through a queue to a background thread
class QueueHandler(logging.Handler):
    def __init__(self, queue):
        logging.Handler.__init__(self)
        self.queue = queue

    def emit(self, record):
        try:
            self.format(record)
            record.msg = record.message
            record.args = None
            record.exc_info = None
            self.queue.put_nowait(record)
        except Exception:
            self.handleError(record)


# Class to poll a queue in a background thread and log each message
class QueueListener(logging.handlers.TimedRotatingFileHandler):
    def __init__(self, filename, rotate_log_at_restart):
        if rotate_log_at_restart:
            logging.handlers.TimedRotatingFileHandler.__init__(
                self, filename, when="S", interval=60 * 60 * 24,
                backupCount=MAX_OLD_LOGS
            )
        else:
            logging.handlers.TimedRotatingFileHandler.__init__(
                self, filename, when="midnight", backupCount=MAX_OLD_LOGS
            )
        self._delete_old_logs()
        self.bg_queue = queue.Queue()
        self.bg_thread = threading.Thread(target=self._bg_thread)
        self.bg_thread.start()
        self.rollover_info = {}
        self._last_rollover_date = None

    def _bg_thread(self):
        while True:
            record = self.bg_queue.get(True)
            if record is None:
                break
            self.handle(record)

    def stop(self):
        self.bg_queue.put_nowait(None)
        self.bg_thread.join()

    def set_rollover_info(self, name, info):
        if info is None:
            self.rollover_info.pop(name, None)
            return
        self.rollover_info[name] = info

    def clear_rollover_info(self):
        self.rollover_info.clear()

    def _old_logs(self):
        # (date, number, os.stat_result, path) of each old log
        dirname, basename = os.path.split(self.baseFilename)
        old_log = re.compile(
            re.escape(basename)
            + r"\.(\d{4}-\d\d-\d\d(?:_\d\d-\d\d-\d\d)?)(?:\.(\d+))?"
        )
        logs = []
        for entry in os.scandir(dirname):
            m = old_log.fullmatch(entry.name)
            if m and entry.is_file():
                logs.append(
                    (m[1], int(m[2] or 0), entry.stat(), entry.path)
                )
        return logs

    def rotation_filename(self, default_name):
        # A second rollover on one day must not replace the first one's file
        numbers = [
            number
            for date, number, st, path in self._old_logs()
            if default_name == "%s.%s" % (self.baseFilename, date)
        ]
        if not numbers:
            return default_name
        return "%s.%d" % (default_name, max(numbers) + 1)

    def getFilesToDelete(self):
        logs = self._old_logs()
        logs.sort(key=lambda log: (log[2].st_mtime_ns, log[1]), reverse=True)
        delete, total = [], 0
        for i, (date, number, st, path) in enumerate(logs):
            total += st.st_size
            if i and (i >= MAX_OLD_LOGS or total > MAX_OLD_SIZE):
                delete.append(path)
        return delete

    def _delete_old_logs(self):
        try:
            for path in self.getFilesToDelete():
                os.remove(path)
        except OSError:
            logging.exception("Unable to delete old logs")

    def shouldRollover(self, record):
        if (
            self.stream is not None
            and os.fstat(self.stream.fileno()).st_size >= MAX_LOG_SIZE
        ):
            return True
        today = time.localtime()[:3]
        if self._last_rollover_date == today:
            return False
        return logging.handlers.TimedRotatingFileHandler.shouldRollover(
            self, record
        )

    def doRollover(self):
        logging.handlers.TimedRotatingFileHandler.doRollover(self)
        now = int(time.time())
        self._last_rollover_date = time.localtime(now)[:3]
        if self.rolloverAt <= now:
            self.rolloverAt = self.computeRollover(now)
            if self.rolloverAt <= now:
                self.rolloverAt = now + self.interval
        lines = [
            self.rollover_info[name] for name in sorted(self.rollover_info)
        ]
        lines.append(
            "=============== Log rollover at %s ==============="
            % (time.asctime(),)
        )
        logging.FileHandler.emit(self,
            logging.makeLogRecord(
                {"msg": "\n".join(lines), "level": logging.INFO}
            )
        )


MainQueueHandler = None


def setup_bg_logging(filename, debuglevel, rotate_log_at_restart):
    global MainQueueHandler
    ql = QueueListener(
        filename=filename, rotate_log_at_restart=rotate_log_at_restart
    )
    MainQueueHandler = QueueHandler(ql.bg_queue)
    root = logging.getLogger()
    root.addHandler(MainQueueHandler)
    root.setLevel(debuglevel)
    return ql


def clear_bg_logging():
    global MainQueueHandler
    if MainQueueHandler is not None:
        root = logging.getLogger()
        root.removeHandler(MainQueueHandler)
        root.setLevel(logging.WARNING)
        MainQueueHandler = None
