import hashlib
import io
import json
from pathlib import Path
import sqlite3
from unittest.mock import patch

import pytest

from experiments.m6.sixth import replay_storage as storage


def checksum(raw):
    return hashlib.sha256(raw).hexdigest()


def write(path, obj):
    path.write_text(json.dumps(obj))


@pytest.fixture
def trial(tmp_path, monkeypatch):
    phase = tmp_path / ".cowork/m6/sixth/primary"
    phase.mkdir(parents=True)
    folder = phase / "000-synthetic-operational-01-attempt-0"
    folder.mkdir()
    (folder / "bag").mkdir()
    with sqlite3.connect(folder / "bag/bag_0.db3") as db:
        db.execute("CREATE TABLE messages(data BLOB)")
    protocol = tmp_path / "protocol.json"
    protocol.write_bytes(b'{"synthetic":true}')
    monkeypatch.setattr(storage, "__file__", str(tmp_path / "replay_storage.py"))
    ev = {"protocol_sha256": storage.sha(protocol)}
    run = {"status":"recorded", "run_id":"test-01", "id":"synthetic","seed":1,
           "comparison": {**ev, "arm":"operational"}}
    write(folder / "run.json", run)
    points = [[1.0000001 * i, -0.23 * i] for i in range(12)]
    raw = storage.path_line(points) + b'{"event":"custom","sensor":0.002e+00}\n'
    (folder / storage.TRACE).write_bytes(raw)
    row = {"directory": folder.name, "mission":run["id"],"repeat":1,"arm":"operational",
           "run_id":run["run_id"],"run_sha256":storage.sha(folder / "run.json"),
           "replay_bytes":len(raw),"replay_sha256":checksum(raw)}
    index = phase / "results.json"
    write(index, {"plan":{"mode":"primary","evidence":ev},"rows":[row]})
    return index, folder, row, ev, raw


def test_exact_mixed_formats_and_frames():
    raw = (storage.path_line([[0.0, -0.0], [1e200, 1e-250], [8.1, 14.2]])
           + b'{"event":"path","points":[[1,-0.0],[1.000,2.00]]}\n'
           + b'{"event":"path","points":[["1.2","nan"]]}\n'
           + b'{"event":"path","points":[[[1.0],[]]]}\n'
           + b'raw\x80' * 410000 + b'\nnot even JSON or a terminated line')
    dst = io.BytesIO()
    storage.encode(io.BytesIO(raw), dst)
    result = dst.getvalue()
    assert b"".join(storage.decoded(io.BytesIO(result))) == raw
    with pytest.raises(ValueError):
        list(storage.decoded(io.BytesIO(result[:-1])))


def test_plain_and_packed_score_views_and_restore(trial, tmp_path):
    index, folder, row, evidence, raw = trial
    frozen = index.read_bytes()
    bag = folder / "bag/bag_0.db3"
    bag_sha = storage.sha(bag)
    with storage.materialized(folder) as fresh:
        assert fresh.name == folder.name
        assert (fresh / storage.TRACE).read_bytes() == raw
        assert storage.store(*next(storage.indexed(index)))
        assert (fresh / storage.TRACE).read_bytes() == raw
    assert not (folder / storage.TRACE).exists()
    assert not storage.store(folder, row, evidence)
    with storage.materialized(folder) as restored:
        assert (restored / storage.TRACE).read_bytes() == raw
        assert storage.sha(restored / "bag/bag_0.db3") == bag_sha
        with sqlite3.connect((restored/"bag/bag_0.db3").as_uri()+"?mode=ro&immutable=1", uri=True) as db:
            assert db.execute("PRAGMA integrity_check").fetchone() == ("ok",)
    assert not restored.exists() and index.read_bytes() == frozen
    storage.restore(folder, tmp_path)
    assert (tmp_path / storage.TRACE).read_bytes() == raw
    with pytest.raises(FileExistsError):
        storage.restore(folder, tmp_path)


def test_indexed_identity_and_raw_required(trial):
    index, folder, row, ev, raw = trial
    assert [r for _, r, _ in storage.indexed(index)] == [row]
    doc = storage.read_json(index)
    doc["rows"].extend([{"arm":"b1"},{"arm":"operational","outcome":"unknown"}])
    write(index, doc)
    assert len(list(storage.indexed(index))) == 1
    for key, wrong in (("run_id", "another"), ("replay_bytes", 1), ("replay_sha256", "0"*64)):
        with pytest.raises(ValueError):
            storage.store(folder, {**row, key:wrong}, ev)
        assert (folder / storage.TRACE).read_bytes() == raw
    doc["plan"]["evidence"]["protocol_sha256"] = "a"*64
    write(index, doc)
    with pytest.raises(ValueError):
        list(storage.indexed(index))
    elsewhere = index.parent.parent.parent / "retired" / "primary" / "results.json"
    elsewhere.parent.mkdir(parents=True)
    elsewhere.write_bytes(index.read_bytes())
    with pytest.raises(ValueError):
        list(storage.indexed(elsewhere))


def test_interrupted_publication_and_recovery(trial):
    index, folder, row, ev, raw = trial
    with patch.object(Path, "unlink", side_effect=OSError("interrupted cleanup")):
        with pytest.raises(OSError):
            storage.store(folder, row, ev)
    receipt = folder / storage.STORAGE / "receipt.json"
    assert receipt.exists() and (folder / storage.TRACE).read_bytes() == raw
    with storage.materialized(folder) as source:
        assert (source / storage.TRACE).read_bytes() == raw
    assert storage.store(folder, row, ev)
    assert not (folder / storage.TRACE).exists()


def test_damaged_archive_is_never_published(trial, tmp_path):
    index, folder, row, ev, raw = trial
    with patch.object(storage, "decoded", return_value=iter((b"corrupt",))):
        with pytest.raises(ValueError):
            storage.store(folder, row, ev)
    assert (folder / storage.TRACE).read_bytes() == raw
    assert not (folder / storage.STORAGE).exists()
    assert storage.store(folder, row, ev)
    archive = folder / storage.STORAGE / storage.ARCHIVE
    archive.write_bytes(archive.read_bytes()[:-1])
    with pytest.raises(ValueError), storage.materialized(folder):
        pytest.fail("damaged archive reached a consumer")
    with pytest.raises(ValueError):
        storage.restore(folder, tmp_path)
    assert not (tmp_path / storage.TRACE).exists()


def test_surviving_native_bytes_and_missing_trial(trial):
    index, folder, row, ev, raw = trial
    missing = folder.parent / "missing-attempt"
    with storage.materialized(missing) as source:
        assert source == missing
    with patch.object(Path, "unlink", side_effect=OSError("interrupted cleanup")):
        with pytest.raises(OSError):
            storage.store(folder, row, ev)
    arc = folder / storage.STORAGE / storage.ARCHIVE
    arc.write_bytes(arc.read_bytes()[:-1])
    with storage.materialized(folder) as view:
        assert (view / storage.TRACE).read_bytes() == raw
    (folder / storage.TRACE).write_bytes(raw[:-1])
    with pytest.raises(ValueError), storage.materialized(folder):
        pytest.fail("neither remaining representation matches the native index")


def test_two_packers_and_two_readers(trial):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Barrier

    index, folder, row, ev, raw = trial
    start = Barrier(4)

    def pack():
        start.wait(timeout=5)
        return storage.store(folder, row, ev)

    def consume():
        start.wait(timeout=5)
        with storage.materialized(folder) as view:
            return (view / storage.TRACE).read_bytes()

    with ThreadPoolExecutor(max_workers=4) as pool:
        writers = [pool.submit(pack) for _ in range(2)]
        readers = [pool.submit(consume) for _ in range(2)]
        assert sorted(future.result(timeout=8) for future in writers) == [False, True]
        assert all(future.result(timeout=8) == raw for future in readers)


def test_recover_surviving_original_in_readonly_mount_alias(trial, tmp_path):
    import shutil

    index, folder, row, ev, raw = trial
    with patch.object(Path, "unlink", side_effect=OSError("interrupted cleanup")):
        with pytest.raises(OSError):
            storage.store(folder, row, ev)
    mounted = tmp_path / "raw-study" / "primary"
    shutil.copytree(folder.parent, mounted)
    copied = mounted / folder.name
    (copied / storage.STORAGE / storage.ARCHIVE).write_bytes(b"damaged archive")
    with pytest.raises(ValueError):
        list(storage.indexed(mounted / "results.json"))
    with storage.materialized(copied) as source:
        assert (source / storage.TRACE).read_bytes() == raw
    assert (copied / storage.TRACE).read_bytes() == raw
