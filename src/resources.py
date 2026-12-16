"""Finds data files (images, scene XML) both from source and in a PyInstaller build."""

import sys
from pathlib import Path


def resource_path(relative: str) -> Path:
    """Absolute path of a data file, given relative to the project root (e.g. "images/3d-view.png").

    From source the root is the repository; in a PyInstaller build it is the
    bundle folder, where roversim.spec copies the files under the same paths.
    """
    root = getattr(sys, "_MEIPASS", None) or Path(__file__).resolve().parent.parent
    return Path(root) / relative
