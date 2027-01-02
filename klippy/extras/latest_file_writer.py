# Write the newest text for a file from a background thread
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import os
import threading
import zlib


class LatestFileWriter:
    """Persist the newest submitted text for one file off the reactor thread.

    eMMC writes, renames and fsyncs on the Creator 5 host can stall for
    hundreds of ms; on the reactor thread that starves step generation.
    Only the newest text matters, so it replaces any unwritten older text.
    Each write goes to a hidden '.<name>.tmp' beside the target, is fsynced,
    then atomically replaces the target, so readers never see a truncated file.

    Failures are logged and never raised.
    """

    def __init__(self, path, name):
        self.path = path
        self._lock = threading.Lock()  # guards _pending, _seq, _closed
        self._file_lock = threading.Lock()  # serializes writes to path
        self._wanted = threading.Event()
        self._pending = None  # (seq, text, backups) not yet written
        self._latest = None  # newest submitted text
        self._seq = 0
        self._written_seq = 0
        self._done_seq = 0  # newest seq that reached the disk
        self._closed = False
        self._thread = threading.Thread(
            target=self._run, name=name, daemon=True
        )
        self._thread.start()

    def submit(self, text, backup=None):
        """Queue text without blocking; a newer submit supersedes it.

        backup, a (path, text) pair, is written before the file. Backups of
        superseded texts are still written.
        """
        with self._lock:
            self._seq += 1
            backups = list(self._pending[2]) if self._pending else []
            if backup is not None:
                backups.append(backup)
            item = (self._seq, text, backups)
            self._latest = text
            if not self._closed:
                self._pending = item
        if self._closed:
            # After close (shutdown teardown) write synchronously.
            self._write(*item)
            return
        self._wanted.set()

    def pending(self):
        """The newest submitted text while it isn't on disk yet, else None.

        Read it instead of the file, which may still hold an older text.
        """
        with self._lock:
            return self._latest if self._seq > self._done_seq else None

    def flush(self):
        """Synchronously write any pending text (blocks the caller)."""
        with self._lock:
            item, self._pending = self._pending, None
        if item is not None:
            self._write(*item)

    def close(self):
        """Write pending text and stop the thread."""
        with self._lock:
            self._closed = True
        self.flush()
        self._wanted.set()
        self._thread.join()

    def _run(self):
        while True:
            self._wanted.wait()
            self._wanted.clear()
            with self._lock:
                item, self._pending = self._pending, None
                closed = self._closed
            if item is not None:
                self._write(*item)
            if closed:
                return

    def _write(self, seq, text, backups=()):
        with self._file_lock:
            for path, backup_text in backups:
                try:
                    with open(path, "w") as f:
                        f.write(backup_text)
                except Exception:
                    logging.exception("Could not write %s", path)
            if seq <= self._written_seq:
                return  # a newer text was already written
            self._written_seq = seq
            try:
                self._store(text)
                with self._lock:
                    self._done_seq = max(self._done_seq, seq)
            except Exception:  # a dead writer thread would lose saves
                logging.exception("Could not write %s", self.path)

    def _store(self, text):
        self._replace(text.encode())

    def _replace(self, data):
        directory, name = os.path.split(self.path)
        tmp_path = os.path.join(directory, "." + name + ".tmp")
        try:
            with open(tmp_path, "wb") as f:
                f.write(data)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp_path, self.path)
        except Exception:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
            raise


class SlotFileWriter(LatestFileWriter):
    """The same for a text that is saved over and over, easy on flash storage.

    A new file for every save makes ten writes of 103 KB on the Creator 5's
    eMMC: the text, its directory, its inode and the journal of it all. Here
    the file keeps its size and place, and only the blocks with the text are
    written: about 7 KB. It has two slots that take turns, so a power cut in
    the middle of a write leaves the text before it. read_slots() reads it.
    """

    SLOT = 65536
    BLOCK = 4096

    def __init__(self, path, name):
        self._fd = None
        self._count = None  # of the newest text in the file
        super().__init__(path, name)

    def close(self):
        super().close()
        with self._file_lock:
            self._close_file()

    def _close_file(self):
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    def _record(self, text):
        body = b"%010d %s" % (self._count, text.encode())
        record = b"%08x %s\n" % (zlib.crc32(body), body)
        if len(record) > self.SLOT:
            raise ValueError("%d bytes are too many for a slot" % len(record))
        # Whole blocks, or the filesystem has to read the rest of them first
        return record.ljust(-(-len(record) // self.BLOCK) * self.BLOCK)

    def _store(self, text):
        if self._count is None:
            self._count = _newest_slot(self.path)[0]
        self._count += 1
        record = self._record(text)
        try:
            if self._fd is None or not os.path.samestat(
                os.stat(self.path), os.fstat(self._fd)
            ):
                self._close_file()
                self._fd = os.open(
                    self.path, os.O_WRONLY | getattr(os, "O_DSYNC", 0)
                )
                if os.fstat(self._fd).st_size != 2 * self.SLOT:
                    raise FileNotFoundError("not in slots yet")
            at = self._count % 2 * self.SLOT
            os.lseek(self._fd, at, os.SEEK_SET)
            if os.write(self._fd, record) != len(record):
                raise OSError("only a part was written")
        except OSError:
            # Missing, in the old format or broken: make it anew
            self._close_file()
            slots = [b"", b""]
            slots[self._count % 2] = record
            self._replace(b"".join(slot.ljust(self.SLOT) for slot in slots))


def _newest_slot(path):
    """(count, text) of the newest whole slot, (0, None) without one."""
    newest = (0, None)
    try:
        with open(path, "rb") as f:
            data = f.read(2 * SlotFileWriter.SLOT)
    except OSError:
        return newest
    for at in (0, SlotFileWriter.SLOT):
        # JSON has no line breaks of its own, and the padding follows one
        crc, _, body = data[at : at + SlotFileWriter.SLOT].partition(b" ")
        body = body.partition(b"\n")[0]
        try:
            if int(crc, 16) != zlib.crc32(body):
                continue
            count, _, text = body.partition(b" ")
            if int(count) > newest[0]:
                newest = (int(count), text.decode())
        except ValueError:
            continue
    return newest


def read_slots(path):
    """The newest text SlotFileWriter wrote, or None.

    A file from before it was in slots is that text itself.
    """
    text = _newest_slot(path)[1]
    if text is None:
        try:
            with open(path, "r") as f:
                text = f.read(SlotFileWriter.SLOT)
        except (OSError, ValueError):
            return None
        if not text.startswith("{"):
            return None
    return text
