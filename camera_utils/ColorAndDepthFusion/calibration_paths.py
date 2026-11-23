"""Shared capture paths, without camera or OpenCV imports."""
import datetime
from pathlib import Path

SAMPLE_DIR = Path(__file__).resolve().parent
RUNTIME_DIR = SAMPLE_DIR.parents[1] / "calibration"


def default_image_dir():
    """A fresh session; pass the printed path to the offline commands."""
    return str(RUNTIME_DIR / datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))


def require_writable_directory(directory, force=False):
    """Resolve aliases before protecting the versioned reference fixtures."""
    path = Path(directory).resolve()
    if not force and (path == SAMPLE_DIR or SAMPLE_DIR in path.parents):
        raise ValueError(
            "REFUSING to write into the versioned sample directory: " + str(path)
            + ". The ten reference pairs are the only ground truth for fixture "
            "replay, fake sessions and verification without hardware. "
            "Use --image-dir <capture directory>, or --force to replace them.")
    return str(path)
