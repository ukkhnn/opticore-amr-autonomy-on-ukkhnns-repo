"""Lossless storage for closed operational replay.jsonl files of the sixth study.

pack ROOT/primary/results.json [--watch] stores indexed files on the acquisition host.
restore TRIAL OUTPUT writes the original bytes to a new OUTPUT (a file or directory).
materialized(TRIAL) yields a read-only-source-compatible view for the original scorer.
Only pack removes the redundant plaintext, after verifying a complete round trip.
"""
import argparse
from contextlib import contextmanager
import ctypes
from ctypes.util import find_library
from functools import lru_cache
import fcntl
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import struct
import tempfile
import time

import numpy as np


TRACE = "replay.jsonl"
STORAGE = ".sixth-replay"
FORMAT = "amr-sixth-replay-v1"
ARCHIVE = "replay.bin"
MAGIC = b"AMR6TRACE\x01"
BLOCK = 2 ** 20
FRAME = struct.Struct("<II")
RECORD = struct.Struct("<cI")
PREFIX = b'{"event":"path","points":[['


def sha(path):
    with path.open("rb") as src:
        result = hashlib.sha256()
        for data in iter(lambda: src.read(BLOCK), b""):
            result.update(data)
        return result.hexdigest()


def read_json(path):
    return json.loads(path.read_bytes())


def fail(message):
    raise ValueError(message)


@lru_cache(maxsize=1)
def zstd():
    name = find_library("zstd")
    if not name:
        raise RuntimeError("libzstd is required to store or restore sixth-study traces")
    lib = ctypes.CDLL(name)
    size, ptr = ctypes.c_size_t, ctypes.c_void_p
    signatures = {
        "ZSTD_compressBound": (size, [size]),
        "ZSTD_compress": (size, [ptr, size, ptr, size, ctypes.c_int]),
        "ZSTD_decompress": (size, [ptr, size, ptr, size]),
        "ZSTD_isError": (ctypes.c_uint, [size]),
        "ZSTD_getErrorName": (ctypes.c_char_p, [size]),
        "ZSTD_versionString": (ctypes.c_char_p, []),
    }
    for symbol, (result, arguments) in signatures.items():
        routine = getattr(lib, symbol)
        routine.restype = result
        routine.argtypes = arguments
    return lib


def transform(data, out_size=None):
    lib = zstd()
    capacity = lib.ZSTD_compressBound(len(data)) if out_size is None else out_size
    output = ctypes.create_string_buffer(capacity)
    if out_size is None:
        size = lib.ZSTD_compress(output, capacity, data, len(data), 6)
    else:
        size = lib.ZSTD_decompress(output, capacity, data, len(data))
    if lib.ZSTD_isError(size):
        fail(lib.ZSTD_getErrorName(size).decode())
    if out_size is not None and size != out_size:
        fail("wrong decompressed block size")
    return output.raw[:size]


def path_line(points):
    return (json.dumps({"event": "path", "points": points}, separators=(",", ":")) + "\n").encode()


def path_record(line):
    if not line.startswith(PREFIX):
        return None
    try:
        points = np.asarray(json.loads(line)["points"], dtype="<f8")
        if points.ndim != 2 or points.shape[1] != 2 or path_line(points.tolist()) != line:
            return None
    except (ValueError, TypeError, KeyError, OverflowError, RecursionError):
        return None
    # Unsigned differences wrap modulo 2**64 and preserve every floating-point bit.
    words = points.view("<u8").T.copy()
    words[:, 1:] = words[:, 1:] - words[:, :-1]
    words[:, 2:] = words[:, 2:] - words[:, 1:-1]
    planes = words.view("u1").reshape(2, -1, 8).transpose(0, 2, 1)
    return RECORD.pack(b"P", len(points)) + planes.tobytes()


def records(src):
    # Bound memory even for an unknown record with no line terminator.
    for line in iter(lambda: src.readline(BLOCK - RECORD.size), b""):
        encoded = path_record(line)
        yield encoded if encoded is not None else RECORD.pack(b"R", len(line)) + line


def encode(src, dst):
    def flush(chunk):
        compressed = transform(bytes(chunk))
        dst.write(FRAME.pack(len(compressed), len(chunk)) + compressed)

    dst.write(MAGIC)
    chunk = bytearray()
    for record in records(src):
        if chunk and len(chunk) + len(record) > BLOCK:
            flush(chunk)
            chunk.clear()
        chunk.extend(record)
    if chunk:
        flush(chunk)


def exact(src, size):
    data = src.read(size)
    if len(data) != size:
        fail("truncated sixth replay archive")
    return data


def decoded(src):
    if exact(src, len(MAGIC)) != MAGIC:
        fail("unknown sixth replay format")
    while header := src.read(FRAME.size):
        if len(header) != FRAME.size:
            fail("truncated sixth replay frame header")
        compressed, plain = FRAME.unpack(header)
        # A short canonical coordinates line can encode to more bytes than its text.
        if not 0 < plain <= 4 * BLOCK or not 0 < compressed <= zstd().ZSTD_compressBound(plain):
            fail("invalid sixth replay block sizes")
        buf = io.BytesIO(transform(exact(src, compressed), plain))
        while buf.tell() < plain:
            kind, n = RECORD.unpack(exact(buf, RECORD.size))
            if kind == b"R" and n <= BLOCK:
                yield exact(buf, n)
            elif kind == b"P" and 0 < n <= plain // 16:
                data = np.frombuffer(exact(buf, 16 * n), dtype="u1").reshape(2, 8, n)
                words = data.transpose(0, 2, 1).copy().view("<u8").reshape(2, n)
                np.cumsum(words[:, 1:], axis=1, out=words[:, 1:])
                np.cumsum(words, axis=1, out=words)
                yield path_line(words.T.view("<f8").tolist())
            else:
                fail("invalid sixth replay record")


def verify_archive(folder, storage, dst=None):
    info = read_json(storage / "receipt.json")
    archive = storage / ARCHIVE
    run = folder / "run.json"
    if (info["format"] != FORMAT or info["name"] != TRACE or info["directory"] != folder.name
            or info["run_sha256"] != sha(run) or info["run_id"] != read_json(run)["run_id"]
            or info["archive_bytes"] != archive.stat().st_size or info["archive_sha256"] != sha(archive)):
        fail("sixth replay identity or archive checksum mismatch")
    checksum = hashlib.sha256()
    size = 0
    with archive.open("rb") as src:
        for data in decoded(src):
            size += len(data)
            if size > info["bytes"]:
                fail("restored sixth replay exceeds the original size")
            checksum.update(data)
            if dst is not None:
                dst.write(data)
    if checksum.hexdigest() != info["sha256"] or size != info["bytes"]:
        fail("sixth replay restored bytes differ from the recorded original")
    return info


def sync(path):
    # fsync directory updates before dropping the redundant source name.
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def identity(s):
    return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns


def store(folder, row, evidence):
    if folder.resolve().parent.parts[-4:] != (".cowork", "m6", "sixth", "primary"):
        fail("storing raw replay is restricted to the sixth primary phase")
    run_path = folder / "run.json"
    with run_path.open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        run = read_json(run_path)
        if (run.get("status") != "recorded" or run["run_id"] != row["run_id"]
                or sha(run_path) != row["run_sha256"] or run["id"] != row["mission"]
                or run["seed"] != row["repeat"] or run["comparison"] != {**evidence, "arm": "operational"}):
            fail("indexed sixth run identity differs from its native record")
        raw = folder / TRACE
        storage = folder / STORAGE
        if raw.is_symlink() or storage.is_symlink():
            fail("sixth replay source or archive is a symlink")
        if storage.exists() and not raw.exists():
            # A successful pack already verified the archive. Readers verify it again on every use.
            info = read_json(storage / "receipt.json")
            if (info["run_sha256"], info["bytes"], info["sha256"]) != (
                    row["run_sha256"], row["replay_bytes"], row["replay_sha256"]):
                fail("existing receipt differs from the native index")
            return False
        before = raw.stat()
        if not raw.is_file() or not before.st_size:
            fail("sixth replay source is missing or empty")
        checksum = sha(raw)
        if before.st_size != row["replay_bytes"] or checksum != row["replay_sha256"]:
            fail("raw replay differs from the native size or checksum")
        if not storage.exists():
            with tempfile.TemporaryDirectory(prefix=".replay-stage-", dir=folder) as tmp:
                stage = Path(tmp) / "verified"
                stage.mkdir()
                archive = stage / ARCHIVE
                with raw.open("rb") as src, archive.open("xb") as dst:
                    encode(src, dst)
                info = {"format": FORMAT, "codec": "Zstandard", "codec_version": zstd().ZSTD_versionString().decode(),
                        "level": 6, "name": TRACE, "directory": folder.name, "run_id": run["run_id"],
                        "run_sha256": row["run_sha256"], "bytes": before.st_size, "sha256": checksum,
                        "archive_bytes": archive.stat().st_size, "archive_sha256": sha(archive)}
                receipt = stage / "receipt.json"
                receipt.write_text(json.dumps(info, indent=2) + "\n")
                verify_archive(folder, stage)
                sync(archive)
                sync(receipt)
                sync(stage)
                stage.rename(storage)
                sync(folder)
        else:
            info = verify_archive(folder, storage)
            if info["sha256"] != checksum or info["bytes"] != before.st_size:
                fail("existing archived replay does not match its plaintext")
        if identity(raw.stat()) != identity(before):
            fail("sixth replay changed during storage")
        raw.unlink()
        sync(folder)
        return True


def indexed(index):
    index = index.resolve(strict=True)
    if index.parts[-5:] != (".cowork", "m6", "sixth", "primary", "results.json"):
        fail("packing requires the indexed primary phase of the new sixth study")
    yield from read_index(index)


def read_index(index):
    """Validate the native index on the host or a read-only container mount."""
    roster = read_json(index)
    plan = roster["plan"]
    evidence = plan["evidence"]
    if plan["mode"] != "primary" or evidence["protocol_sha256"] != sha(Path(__file__).with_name("protocol.json")):
        fail("storage index belongs to a different study")
    for row in roster["rows"]:
        if row.get("arm") != "operational" or not row.get("run_sha256"):
            continue
        name = row["directory"]
        if not name or Path(name).name != name or name in (".", ".."):
            fail("invalid indexed directory")
        folder = index.parent / name
        if folder.is_symlink() or (folder / "run.json").is_symlink():
            fail("indexed sixth folder or run is a symlink")
        yield folder, row, evidence


@contextmanager
def materialized(folder):
    """Yield the original trial layout, including byte-verified replay, using at most one trial of scratch."""
    folder = Path(folder).resolve()
    raw = folder / TRACE
    storage = folder / STORAGE
    # Open the raw inode before checking the archive. A simultaneous pack publishes its
    # verified archive first, so a reader always gets the original stream or its archive.
    try:
        opened = raw.open("rb")
    except FileNotFoundError:
        opened = None
    try:
        if opened is None and not storage.exists():
            yield folder
            return
        with tempfile.TemporaryDirectory(prefix="sixth-trial-") as tmp:
            view = Path(tmp) / folder.name
            view.mkdir()
            for p in folder.iterdir():
                if p.name not in (TRACE, STORAGE) and not p.name.startswith(".replay-stage-"):
                    (view / p.name).symlink_to(p, target_is_directory=p.is_dir())
            with (view / TRACE).open("xb") as dst:
                if storage.exists():
                    try:
                        verify_archive(folder, storage, dst)
                    except (OSError, ValueError, KeyError, TypeError):
                        if opened is None:
                            raise
                        # An interrupted cleanup can leave both forms. Only the native index
                        # can authorize fallback to the surviving original after archive damage.
                        row = next((r for f, r, _ in read_index(folder.parent / "results.json") if f == folder), None)
                        if row is None or sha(folder / "run.json") != row["run_sha256"]:
                            raise
                        dst.seek(0)
                        dst.truncate()
                        shutil.copyfileobj(opened, dst, BLOCK)
                        dst.flush()
                        if dst.tell() != row["replay_bytes"] or sha(view / TRACE) != row["replay_sha256"]:
                            fail("both forms of sixth replay failed verification")
                else:
                    shutil.copyfileobj(opened, dst, BLOCK)
            yield view
    finally:
        if opened is not None:
            opened.close()


def restore(folder, destination):
    folder = folder.resolve()
    path = destination / TRACE if destination.is_dir() else destination
    # Never expose a partly restored file or overwrite a pre-existing user file.
    with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
        copy = Path(tmp) / TRACE
        with copy.open("xb") as dst:
            verify_archive(folder, folder / STORAGE, dst)
        os.link(copy, path)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest="command", required=True)
    pack = commands.add_parser("pack")
    pack.add_argument("index", type=Path)
    pack.add_argument("--watch", action="store_true")
    restore_cli = commands.add_parser("restore")
    restore_cli.add_argument("trial", type=Path)
    restore_cli.add_argument("destination", type=Path)
    args = cli.parse_args()
    if args.command == "restore":
        restore(args.trial, args.destination)
        return
    done = set()
    while True:
        closed = (args.index.parent / "assessment.json").is_file()
        if args.index.exists() or not args.watch or closed:
            for folder, row, evidence in indexed(args.index):
                if folder not in done:
                    if store(folder, row, evidence):
                        print(folder.name, flush=True)
                    done.add(folder)
        if not args.watch or closed:
            break
        time.sleep(25)


if __name__ == "__main__":
    main()
