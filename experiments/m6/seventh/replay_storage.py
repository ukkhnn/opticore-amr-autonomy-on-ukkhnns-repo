"""Pack a closed seventh primary index or restore one trace with the registered sixth-study codec."""
import argparse
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import shutil
import tempfile
import time

if __package__ and "." in __package__:
    from ..sixth import replay_storage as codec
else:
    if not __package__:
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sixth import replay_storage as codec


TRACE = codec.TRACE
ARCHIVE = codec.ARCHIVE
FORMAT = codec.FORMAT
STORAGE = ".seventh-replay"
PROTOCOL = Path(__file__).with_name("protocol.json")
PROTOCOL_SHA256 = "73682421455a1d1055bf446bdefa45915c8389cf5ce1a4c11d00b3c29f7677b2"
REGISTRATION = "c5d1376284ca2de1917fbc4906af259ad858a687"
read_json = codec.read_json


def registered(evidence):
    return (evidence.get("protocol_sha256") == PROTOCOL_SHA256
            and evidence.get("preregistered_revision") == REGISTRATION)


def index_rows(index, *, packing=False):
    index = index.resolve(strict=True)
    if packing and index.parts[-5:] != (".cowork", "m6", "seventh", "primary", "results.json"):
        raise ValueError("packing requires the seventh primary index on the host")
    roster = read_json(index)
    plan = roster["plan"]
    if plan["mode"] != "primary" or not registered(plan["evidence"]) or codec.sha(PROTOCOL) != PROTOCOL_SHA256:
        raise ValueError("index differs from the seventh preregistration")
    for row in roster["rows"]:
        if row.get("arm") != "operational" or not row.get("run_sha256"):
            continue
        name = row["directory"]
        if not name or Path(name).name != name or name in (".", ".."):
            raise ValueError("invalid seventh trial directory")
        folder = index.parent / name
        if folder.is_symlink() or (folder / "run.json").is_symlink():
            raise ValueError("seventh index points to a linked trial or run")
        yield folder, row, plan["evidence"]


def verify_archive(folder, storage, dst=None):
    receipt = read_json(storage / "receipt.json")
    if (receipt.get("seventh_protocol_sha256") != PROTOCOL_SHA256
            or not registered(read_json(folder / "run.json")["comparison"])):
        raise ValueError("archive belongs to a different study")
    return codec.verify_archive(folder, storage, dst)


def check_receipt(info, row):
    if (info["run_sha256"], info["bytes"], info["sha256"]) != (
            row["run_sha256"], row["replay_bytes"], row["replay_sha256"]):
        raise ValueError("seventh receipt differs from the native index")


def store(folder, row, evidence):
    if (folder.resolve().parent.parts[-4:] != (".cowork", "m6", "seventh", "primary")
            or not registered(evidence) or (folder / codec.STORAGE).exists()):
        raise ValueError("not a seventh primary source")
    run_path = folder / "run.json"
    raw, archive_dir = folder / TRACE, folder / STORAGE
    if folder.is_symlink() or any(p.is_symlink() for p in (raw, archive_dir, run_path)):
        raise ValueError("linked seventh source or archive")
    with run_path.open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        run = read_json(run_path)
        if (row.get("arm") != "operational" or folder.name != row["directory"] or run.get("status") != "recorded"
                or run["run_id"] != row["run_id"] or codec.sha(run_path) != row["run_sha256"]
                or run["id"] != row["mission"] or run["seed"] != row["repeat"]
                or run["comparison"] != {**evidence, "arm": "operational"}):
            raise ValueError("seventh native run differs from its indexed identity")
        if archive_dir.exists() and not raw.exists():
            info = read_json(archive_dir / "receipt.json")
            if info["seventh_protocol_sha256"] != PROTOCOL_SHA256:
                raise ValueError("foreign archive in the seventh trial")
            check_receipt(info, row)
            return False
        before = raw.stat()
        if (not raw.is_file() or not before.st_size or before.st_size != row["replay_bytes"]
                or codec.sha(raw) != row["replay_sha256"]):
            raise ValueError("raw seventh replay differs from its native index")
        if archive_dir.exists():
            check_receipt(verify_archive(folder, archive_dir), row)
        else:
            with tempfile.TemporaryDirectory(prefix=".replay-stage-", dir=folder) as tmp:
                stage = Path(tmp) / "verified"
                stage.mkdir()
                packed = stage / ARCHIVE
                with raw.open("rb") as src, packed.open("xb") as dst:
                    codec.encode(src, dst)
                receipt = stage / "receipt.json"
                receipt.write_text(json.dumps({
                    "format":FORMAT, "codec":"Zstandard", "codec_version":codec.zstd().ZSTD_versionString().decode(),
                    "level":6, "name":TRACE, "directory":folder.name, "run_id":run["run_id"],
                    "run_sha256":row["run_sha256"], "bytes":before.st_size, "sha256":row["replay_sha256"],
                    "archive_bytes":packed.stat().st_size, "archive_sha256":codec.sha(packed),
                    "seventh_protocol_sha256":PROTOCOL_SHA256,
                }, indent=2) + "\n")
                verify_archive(folder, stage)
                for path in (packed, receipt, stage):
                    codec.sync(path)
                stage.rename(archive_dir)
                codec.sync(folder)
        if codec.identity(raw.stat()) != codec.identity(before):
            raise ValueError("seventh trace changed during storage")
        raw.unlink()
        codec.sync(folder)
        return True


@contextmanager
def materialized(folder):
    folder = Path(folder).resolve()
    raw, archive = folder / TRACE, folder / STORAGE
    if (folder / codec.STORAGE).exists():
        raise ValueError("sixth replay in seventh input")
    run_path = folder / "run.json"
    if run_path.is_file():
        try:
            run = read_json(run_path)
        except (ValueError, OSError):
            if archive.exists():
                raise
            # The original scorer classifies incomplete, unsealed input.
            run = None
        evidence = run.get("comparison") if isinstance(run, dict) else None
        if isinstance(evidence, dict) and "protocol_sha256" in evidence and not registered(evidence):
            raise ValueError("foreign native trial in seventh input")
    try:
        src = raw.open("rb")
    except FileNotFoundError:
        src = None
    try:
        if src is None and not archive.exists():
            yield folder
            return
        with tempfile.TemporaryDirectory(prefix="seventh-trial-") as tmp:
            view = Path(tmp) / folder.name
            view.mkdir()
            for item in folder.iterdir():
                if item.name not in (TRACE, STORAGE) and not item.name.startswith(".replay-stage-"):
                    (view / item.name).symlink_to(item, target_is_directory=item.is_dir())
            with (view / TRACE).open("xb") as dst:
                if archive.exists():
                    try:
                        verify_archive(folder, archive, dst)
                    except (OSError, ValueError, KeyError, TypeError):
                        if src is None:
                            raise
                        row = next((r for f, r, _ in index_rows(folder.parent / "results.json") if f == folder), None)
                        if row is None or codec.sha(run_path) != row["run_sha256"]:
                            raise
                        dst.seek(0)
                        dst.truncate()
                        shutil.copyfileobj(src, dst, codec.BLOCK)
                        dst.flush()
                        if dst.tell() != row["replay_bytes"] or codec.sha(view / TRACE) != row["replay_sha256"]:
                            raise ValueError("neither seventh replay form verifies")
                else:
                    shutil.copyfileobj(src, dst, codec.BLOCK)
            yield view
    finally:
        if src is not None:
            src.close()


def restore(folder, destination):
    folder = folder.resolve()
    output = destination / TRACE if destination.is_dir() else destination
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        copy = Path(tmp) / TRACE
        with copy.open("xb") as dst:
            verify_archive(folder, folder / STORAGE, dst)
        os.link(copy, output)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest="command", required=True)
    pack = commands.add_parser("pack")
    pack.add_argument("index", type=Path)
    pack.add_argument("--watch", action="store_true")
    read = commands.add_parser("restore")
    read.add_argument("trial", type=Path)
    read.add_argument("destination", type=Path)
    args = cli.parse_args()
    if args.command == "restore":
        restore(args.trial, args.destination)
        return
    done = set()
    while True:
        closed = (args.index.parent / "assessment.json").is_file()
        if args.index.exists() or not args.watch or closed:
            for folder, row, evidence in index_rows(args.index, packing=True):
                if folder not in done:
                    if store(folder, row, evidence):
                        print(folder.name, flush=True)
                    done.add(folder)
        if not args.watch or closed:
            break
        time.sleep(25)


if __name__ == "__main__":
    main()
