"""Everything the program prints to the console is also saved to a text file.

``python -m autosim`` writes ``logs/console_<date>_<time>.txt`` (in the repository
folder) as it runs, line by line, so it is there even if the program or CARLA
crashes.  Send that file along when reporting what the AV did: it has every
[carla] line (curb scans, lane changes, why the car waited, collisions).

Only the newest ``settings.CONSOLE_LOG_KEEP`` files are kept.
"""

import os
import sys
import threading
import time
from typing import Any, Optional

from autosim import settings


class _Tee:
    """A console stream that also writes to the log file (CARLA prints from its own threads too)."""

    def __init__(self, stream: Any, handle: Any, lock: threading.Lock) -> None:
        self._stream, self._handle, self._lock = stream, handle, lock

    def write(self, text: str) -> int:
        written = self._stream.write(text)
        with self._lock:
            try:
                self._handle.write(text)
                if "\n" in text:
                    self._handle.flush()
            except (OSError, ValueError):
                pass                                   # (disk full / file closed: the console still works)
        return written

    def flush(self) -> None:
        self._stream.flush()
        with self._lock:
            try:
                self._handle.flush()
            except (OSError, ValueError):
                pass

    def __getattr__(self, name: str) -> Any:
        return getattr(self._stream, name)


def start(folder: Optional[str] = None) -> Optional[str]:
    """Start saving the console to a new file in ``folder`` (default: the repository's
    ``settings.CONSOLE_LOG_FOLDER``); returns its path, or None if it could not be made."""
    if not settings.SAVE_CONSOLE_LOG or isinstance(sys.stdout, _Tee):
        return None
    if folder is None:
        repository = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        folder = os.path.join(repository, settings.CONSOLE_LOG_FOLDER)
    path = os.path.join(folder, time.strftime("console_%Y-%m-%d_%H-%M-%S.txt"))
    try:
        os.makedirs(folder, exist_ok=True)
        _remove_old(folder)
        handle = open(path, "w", encoding="utf-8", errors="replace")
    except OSError as error:
        print("[console] Could not save the console to a file: {}".format(error))
        return None
    handle.write("AUTOSIM console log, {}  (command: {})\n\n".format(
        time.strftime("%Y-%m-%d %H:%M:%S"), " ".join(sys.argv)))
    lock = threading.Lock()
    sys.stdout = _Tee(sys.stdout, handle, lock)
    sys.stderr = _Tee(sys.stderr, handle, lock)
    print("[console] Saving this console to {}".format(path))
    return path


def _remove_old(folder: str) -> None:
    """Keep the newest CONSOLE_LOG_KEEP - 1 logs (the new one makes it CONSOLE_LOG_KEEP)."""
    logs = sorted(name for name in os.listdir(folder) if name.startswith("console_") and name.endswith(".txt"))
    for name in logs[:max(0, len(logs) - settings.CONSOLE_LOG_KEEP + 1)]:
        try:
            os.remove(os.path.join(folder, name))
        except OSError:
            pass
