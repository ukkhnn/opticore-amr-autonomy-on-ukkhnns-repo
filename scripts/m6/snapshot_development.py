"""Archive uncommitted development sources against the exact bundled Git revision."""
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tarfile


ROOT = Path(__file__).resolve().parents[2]
PATHS = ("experiments/m6/run_development.py", "experiments/m6/run_comparison.py", "scripts/m5/run_on_humble.sh",
         "experiments/m2", "experiments/m5", "packages/amr_lite", "integrations/ros2")


def main():
    target = Path(sys.argv[1])
    revision = (target / "revision").read_text().strip()
    if subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip() != revision:
        raise RuntimeError("revision changed during development snapshot")
    tracked = subprocess.check_output(["git", "diff", "--name-only", "-z", revision, "--", *PATHS], cwd=ROOT)
    untracked = subprocess.check_output(["git", "ls-files", "-o", "--exclude-standard", "-z", "--", *PATHS], cwd=ROOT)
    sources = sorted(set(path.decode() for path in (tracked + untracked).split(b"\0") if path))
    overrides = {}
    with tarfile.open(target / "development.tar", "x") as tar:
        for name in sources:
            path = ROOT / name
            if not path.is_file() or path.is_symlink():
                raise ValueError(f"snapshot requires a regular file: {name}")
            data = path.read_bytes()
            overrides[name] = hashlib.sha256(data).hexdigest()
            info = tar.gettarinfo(str(path), arcname=name)
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))
    (target / "source-overrides.json").write_text(json.dumps(overrides, indent=2) + "\n")


if __name__ == "__main__":
    main()
