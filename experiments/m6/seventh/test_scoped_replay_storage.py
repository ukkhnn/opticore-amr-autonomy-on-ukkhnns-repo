from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import shutil
import sqlite3
from threading import Barrier
from unittest.mock import patch

import pytest

from experiments.m6.sixth import replay_storage as sixth
from experiments.m6.seventh import replay_storage as seventh


def write(path, value):
    path.write_text(json.dumps(value))


def fixture(tmp_path, number="seventh"):
    phase = tmp_path / ".cowork/m6" / number / "primary"
    folder = phase / "000-fixture-operational-01-attempt-0"
    folder.mkdir(parents=True)
    evidence = {"protocol_sha256":seventh.PROTOCOL_SHA256, "preregistered_revision":seventh.REGISTRATION}
    if number == "sixth":
        evidence = {"protocol_sha256":sixth.sha(Path(sixth.__file__).with_name("protocol.json")),
                    "preregistered_revision":"3c9cc3f607ca0a406230d86faba1d634c8f655f5"}
    run = {"id":"fixture", "run_id":f"fixture-{number}", "seed":1, "status":"recorded",
           "comparison":{**evidence,"arm":"operational"}}
    write(folder / "run.json", run)
    raw = b'{"event":"custom"}\n' + sixth.path_line([[float(i), i * -.014] for i in range(200)])
    (folder / seventh.TRACE).write_bytes(raw)
    (folder / "bag").mkdir()
    with sqlite3.connect(folder / "bag/bag_0.db3") as db:
        db.execute("CREATE TABLE messages (topic_id, data)")
    row = {"directory":folder.name, "mission":"fixture", "run_id":run["run_id"], "repeat":1,
           "arm":"operational", "run_sha256":sixth.sha(folder/"run.json"),
           "replay_sha256":hashlib.sha256(raw).hexdigest(), "replay_bytes":len(raw)}
    index = phase/"results.json"
    write(index, {"plan":{"mode":"primary","evidence":evidence},"rows":[row]})
    return folder, index, row, evidence, raw


def test_old_codec_fingerprint_and_isolation(tmp_path):
    assert hashlib.sha256(Path(sixth.__file__).read_bytes()).hexdigest() == (
        "f25873accb122c815dd4b8c4463c163978b0be93ec4fb02685f062ba864a9df8")
    old, old_index, old_row, old_ev, raw = fixture(tmp_path, "sixth")
    new, index, row, evidence, _ = fixture(tmp_path)
    with pytest.raises(ValueError):
        list(seventh.index_rows(old_index, packing=True))
    with pytest.raises(ValueError), seventh.materialized(old):
        pytest.fail("seventh admitted a sixth native record")
    with pytest.raises(ValueError):
        list(sixth.indexed(index))
    with pytest.raises(ValueError):
        sixth.store(new, row, evidence)
    with pytest.raises(ValueError):
        seventh.store(old, old_row, old_ev)
    assert sixth.store(*next(sixth.indexed(old_index)))
    with pytest.raises(ValueError), seventh.materialized(old):
        pytest.fail("seventh admitted a sixth packed record")
    assert seventh.store(*next(seventh.index_rows(index, packing=True)))
    assert (old/sixth.STORAGE/sixth.ARCHIVE).read_bytes() == (new/seventh.STORAGE/seventh.ARCHIVE).read_bytes()
    # The immutable sixth reader cannot disclose or score the differently named seventh archive.
    with sixth.materialized(new) as view:
        assert not (view/sixth.TRACE).exists()
    with pytest.raises(FileNotFoundError):
        sixth.restore(new, tmp_path)
    with pytest.raises(FileNotFoundError):
        seventh.restore(old, tmp_path)
    with seventh.materialized(new) as view:
        assert (view/seventh.TRACE).read_bytes() == raw
        with sqlite3.connect((view/"bag/bag_0.db3").as_uri()+"?mode=ro&immutable=1",uri=True) as db:
            assert db.execute("PRAGMA quick_check").fetchone() == ("ok",)
    seventh.restore(new, tmp_path)
    with pytest.raises(FileExistsError):
        seventh.restore(new, tmp_path)


def test_readonly_mount_recovery_uses_registered_seventh_index(tmp_path):
    folder, index, row, ev, raw = fixture(tmp_path)
    with patch.object(Path, "unlink", side_effect=OSError("interrupted cleanup")):
        with pytest.raises(OSError):
            seventh.store(folder, row, ev)
    mount = tmp_path / "raw-study" / "primary"
    shutil.copytree(folder.parent, mount)
    trial = mount / folder.name
    (trial/seventh.STORAGE/seventh.ARCHIVE).write_bytes(b"damaged")
    with pytest.raises(ValueError):
        list(seventh.index_rows(mount/"results.json", packing=True))
    with seventh.materialized(trial) as view:
        assert (view/seventh.TRACE).read_bytes() == raw
    doc = seventh.read_json(mount/"results.json")
    doc["plan"]["evidence"]["protocol_sha256"] = "0"*64
    write(mount/"results.json", doc)
    with pytest.raises(ValueError), seventh.materialized(trial):
        pytest.fail("foreign index authorized recovery")
    assert seventh.store(folder, row, ev)
    assert not seventh.store(folder, row, ev)
    (folder/seventh.STORAGE/seventh.ARCHIVE).write_bytes(b"bad")
    with pytest.raises(ValueError), seventh.materialized(folder):
        pytest.fail("damaged sole representation reached scoring")


def test_two_concurrent_writers_and_readers(tmp_path):
    folder, _, row, ev, raw = fixture(tmp_path)
    barrier = Barrier(4)
    def pack():
        barrier.wait(timeout=5)
        return seventh.store(folder, row, ev)
    def read():
        barrier.wait(timeout=5)
        with seventh.materialized(folder) as view:
            return (view/seventh.TRACE).read_bytes()
    with ThreadPoolExecutor(max_workers=4) as pool:
        writers = [pool.submit(pack) for _ in range(2)]
        readers = [pool.submit(read) for _ in range(2)]
        assert sorted(f.result(timeout=10) for f in writers) == [False, True]
        assert all(f.result(timeout=10) == raw for f in readers)


def test_missing_input_and_foreign_native_identity(tmp_path):
    folder, index, row, ev, raw = fixture(tmp_path)
    missing = tmp_path/"missing"
    with seventh.materialized(missing) as source:
        assert source == missing
    with pytest.raises(ValueError):
        seventh.store(folder, {**row,"arm":"b1"}, ev)
    with pytest.raises(ValueError):
        seventh.store(folder, {**row,"replay_sha256":"1"*64}, ev)
    assert (folder/seventh.TRACE).read_bytes() == raw
    doc = seventh.read_json(index)
    doc["rows"] = [{"arm":"b1"},{"arm":"operational","outcome":"unknown"}]
    write(index, doc)
    assert list(seventh.index_rows(index, packing=True)) == []


def test_incomplete_native_record_keeps_original_scorer_error(tmp_path):
    folder, index, row, ev, raw = fixture(tmp_path)
    original = (folder/"run.json").read_bytes()
    (folder/"run.json").write_bytes(b'{"status":')
    with seventh.materialized(folder) as fresh:
        with pytest.raises(json.JSONDecodeError):
            seventh.read_json(fresh/"run.json")
        assert (fresh/seventh.TRACE).read_bytes() == raw
    (folder/"run.json").write_bytes(original)
    assert seventh.store(folder, row, ev)
    (folder/"run.json").write_bytes(b'{"status":')
    with pytest.raises(json.JSONDecodeError), seventh.materialized(folder):
        pytest.fail("corrupt sealed seventh source reached scoring")


def test_archives_cannot_be_substituted_between_runs(tmp_path):
    old, old_index, _, _, _ = fixture(tmp_path, "sixth")
    new, index, _, _, _ = fixture(tmp_path)
    assert sixth.store(*next(sixth.indexed(old_index)))
    assert seventh.store(*next(seventh.index_rows(index, packing=True)))
    # Both source traces intentionally contain the same bytes.
    with pytest.raises(ValueError):
        seventh.verify_archive(new, old/sixth.STORAGE)
    with pytest.raises(ValueError):
        sixth.verify_archive(old, new/seventh.STORAGE)
