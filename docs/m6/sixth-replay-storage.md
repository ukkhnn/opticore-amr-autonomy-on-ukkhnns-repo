# Sixth-study replay storage

The native sixth-study scorer records the byte count and SHA-256 of the operational policy trace at its first scoring. After native scoring has closed and indexed a trial, the host may archive its trace. Start the storage process on the acquisition checkout with Python, NumPy and libzstd available.

```sh
python3 experiments/m6/sixth/replay_storage.py pack .cowork/m6/sixth/primary/results.json --watch
```

The storage process checks the sixth protocol, indexed arm, run identity, original byte count and original SHA-256 before storing. It restores the staged archive and checks the entire result, atomically publishes the archive and receipt together, and then removes the redundant plaintext. Each trial's `.sixth-replay/receipt.json` records both sizes and SHA-256 hashes, the original name, run identity, codec and encoder version. A restarted packer can finish an interrupted cleanup.

The archive format is `amr-sixth-replay-v1`. The `replay.bin` container holds length-prefixed Zstandard blocks at level 6. For path rows that can be re-serialized byte for byte using the original compact JSON spelling, it stores both axes' binary64 bit patterns as reversible unsigned differences with separate byte planes. It copies every other input byte verbatim into the Zstandard stream. Decoding recomputes the logical byte count and original SHA-256.

To export one trial, provide an existing destination directory or a new filename. The command creates a verified file under the original name when a directory is supplied.

```sh
python3 experiments/m6/sixth/replay_storage.py restore "$TRIAL" "$OUTPUT_DIRECTORY"
```

The native scorer and publication use `with materialized(folder) as source` to open one restored trial at a time. The temporary directory contains the original `replay.jsonl` and links to the trial's existing files, including the ROS bag. A fresh or interrupted trial keeps its original native handling. If both forms survive an interrupted cleanup and the archive is unreadable, the reader verifies the surviving plaintext against the native index before using it.
