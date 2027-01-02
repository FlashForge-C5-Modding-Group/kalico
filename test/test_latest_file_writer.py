import os
import threading
import time

from klippy.extras import latest_file_writer as lfw


def test_submit_does_not_wait_for_disk_and_newest_text_wins(tmp_path, monkeypatch):
    path = str(tmp_path / "state.txt")
    release = threading.Event()
    real_fsync = os.fsync

    def slow_fsync(fd):
        release.wait(5.)
        real_fsync(fd)

    monkeypatch.setattr(lfw.os, "fsync", slow_fsync)
    writer = lfw.LatestFileWriter(path, "test_writer")
    start = time.monotonic()
    for text in ("first", "second", "third"):
        writer.submit(text)
    assert time.monotonic() - start < 1.  # fsync is blocked for up to 5s
    release.set()
    writer.close()
    with open(path) as f:
        assert f.read() == "third"
    assert os.listdir(tmp_path) == ["state.txt"]  # no leftover temp file


def test_failed_write_does_not_stop_later_writes(tmp_path, monkeypatch):
    target = tmp_path / "state.txt"
    real_replace = os.replace
    failed = threading.Event()

    def replace_fails_once(src, dst):
        if not failed.is_set():
            failed.set()
            raise OSError("disk full")
        real_replace(src, dst)

    monkeypatch.setattr(lfw.os, "replace", replace_fails_once)
    writer = lfw.LatestFileWriter(str(target), "test_fail")
    writer.submit("first")
    assert failed.wait(5.)  # failed on the writer thread
    writer.submit("second")
    writer.close()
    assert target.read_text() == "second"
    assert os.listdir(tmp_path) == ["state.txt"]  # failed temp file removed


def test_pending_is_the_newest_text_until_it_is_on_disk(tmp_path, monkeypatch):
    path = tmp_path / "state.txt"
    path.write_text("old")
    release = threading.Event()
    real_fsync = os.fsync

    def slow_fsync(fd):
        release.wait(5.)
        real_fsync(fd)

    monkeypatch.setattr(lfw.os, "fsync", slow_fsync)
    writer = lfw.LatestFileWriter(str(path), "test_pending")
    assert writer.pending() is None
    writer.submit("first")
    writer.submit("second")
    assert writer.pending() == "second"  # the file still says "old"
    release.set()
    writer.close()
    assert path.read_text() == "second"
    assert writer.pending() is None


def test_backup_of_a_superseded_text_is_still_written(tmp_path, monkeypatch):
    path = tmp_path / "state.txt"
    release = threading.Event()
    real_fsync = os.fsync

    def slow_fsync(fd):
        release.wait(5.)
        real_fsync(fd)

    monkeypatch.setattr(lfw.os, "fsync", slow_fsync)
    writer = lfw.LatestFileWriter(str(path), "test_backup")
    writer.submit("busy")  # holds the writer thread in fsync
    writer.submit("first", backup=(str(tmp_path / "a.bak"), "before first"))
    writer.submit("second", backup=(str(tmp_path / "b.bak"), "before second"))
    release.set()
    writer.close()
    assert path.read_text() == "second"
    assert (tmp_path / "a.bak").read_text() == "before first"
    assert (tmp_path / "b.bak").read_text() == "before second"


def slots(path, *texts):
    writer = lfw.SlotFileWriter(str(path), "test_slots")
    for text in texts:
        writer.submit(text)
        writer.flush()
    writer.close()


def test_slots_are_written_in_place(tmp_path):
    path = tmp_path / "state.json"
    slots(path, '{"n": 1}')
    inode, size = os.stat(path).st_ino, os.stat(path).st_size
    for n in range(2, 6):  # each time a new start of Klipper
        slots(path, '{"n": %d}' % n)
        assert lfw.read_slots(str(path)) == '{"n": %d}' % n
    assert (os.stat(path).st_ino, os.stat(path).st_size) == (inode, size)
    assert os.listdir(tmp_path) == ["state.json"]


def test_slots_survive_a_power_cut_in_a_write(tmp_path):
    path = tmp_path / "state.json"
    old, new = '{"n": "%s"}' % ("a" * 9000), '{"n": "%s"}' % ("b" * 9000)
    slots(path, old)
    before = path.read_bytes()
    slots(path, new)
    after = path.read_bytes()
    assert lfw.read_slots(str(path)) == new
    start = next(i for i in range(len(after)) if before[i] != after[i])
    start -= start % 4096
    for block in range(3):  # this many blocks of it made it
        at = start + block * 4096
        path.write_bytes(before[:start] + after[start:at] + before[at:])
        assert lfw.read_slots(str(path)) == old
        path.write_bytes(before[:start] + after[start:at] + b"\xff" * 4096 + before[at + 4096 :])
        assert lfw.read_slots(str(path)) == old


def test_slots_start_from_any_file(tmp_path):
    path = tmp_path / "state.json"
    assert lfw.read_slots(str(path)) is None
    path.write_text('{"in_progress": true}')  # as it was saved before
    assert lfw.read_slots(str(path)) == '{"in_progress": true}'
    slots(path, '{"n": 1}', '{"n": 2}')
    assert lfw.read_slots(str(path)) == '{"n": 2}'
    for junk in (b"", b"\0" * 4096, b"\xff" * 200000):
        path.write_bytes(junk)
        assert lfw.read_slots(str(path)) is None
        slots(path, '{"n": 3}')
        assert lfw.read_slots(str(path)) == '{"n": 3}'


def test_slots_notice_a_removed_file(tmp_path):
    path = tmp_path / "state.json"
    writer = lfw.SlotFileWriter(str(path), "test_slots")
    writer.submit("{1}")
    writer.flush()
    time.sleep(0.05)
    os.unlink(path)
    writer.submit("{2}")
    writer.close()
    assert lfw.read_slots(str(path)) == "{2}"
