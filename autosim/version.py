"""Which version of AUTOSIM is running (shown in the window title and the console).

After "git pull", the title shows the date and commit of the newest change, so it
is easy to confirm that an update actually arrived (compare with GitHub)."""

import os
import subprocess

from . import __version__

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def describe() -> str:
    """E.g. "2026-12-08 a1b2c3d"; with uncommitted local edits: "... + local edits"."""
    try:
        commit = subprocess.run(["git", "-C", _ROOT, "log", "-1", "--format=%cd %h", "--date=short"],
                                capture_output=True, text=True, timeout=3).stdout.strip()
        dirty = subprocess.run(["git", "-C", _ROOT, "status", "--porcelain", "--untracked-files=no"],
                               capture_output=True, text=True, timeout=3).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return __version__
    if not commit:
        return __version__
    return commit + (" + local edits" if dirty else "")
