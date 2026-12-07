"""Observe eight passive starts only after the separately registered seventh candidate qualifies."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sixth.preflight import main
from seventh import study

if __name__ == "__main__":
    main(study, "--seventh-operations")
