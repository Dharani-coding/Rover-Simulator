"""Reports errors the GUI would otherwise die from without a word.

PyQt6 aborts the whole process when an exception escapes a Qt callback (a
timer, a button click), and RoverSim.exe has no console to print to, so a bug
just makes the window vanish. install() replaces sys.excepthook so the first
uncaught error is instead:

  - saved, with its traceback, to log/RoverSim_crash_<date>_<time>.txt
  - shown to the user in a message box
  - followed by a clean exit (exit code 1)
"""

import sys
import traceback
from collections.abc import Callable
from datetime import datetime
from pathlib import Path
from types import TracebackType

from PyQt6.QtWidgets import QApplication, QMessageBox

APP_NAME = "RoverSim"


def save_crash_log(log_dir: Path, details: str) -> Path:
    """Write the error details to a new file in log_dir (created if needed); returns its path."""
    log_dir.mkdir(parents=True, exist_ok=True)
    path = log_dir / f"{APP_NAME}_crash_{datetime.now():%Y-%m-%d_%H-%M-%S}.txt"
    path.write_text(details, encoding="utf-8")
    return path


def show_error_dialog(message: str) -> None:
    """Show the error in a modal message box (making a QApplication if there is none yet)."""
    app = QApplication.instance() or QApplication([])  # noqa: F841 (must stay alive while the box is open)
    QMessageBox.critical(None, f"{APP_NAME} error", message)


class CrashHandler:
    """A sys.excepthook: log the first uncaught error, tell the user, and close the app."""

    def __init__(self, log_dir: Path | str = "log", show_dialog: Callable[[str], None] = show_error_dialog) -> None:
        self.log_dir = Path(log_dir)
        self.show_dialog = show_dialog
        self.handled = False

    def __call__(self, exc_type: type[BaseException], exc: BaseException, tb: TracebackType | None) -> None:
        if issubclass(exc_type, KeyboardInterrupt):
            sys.__excepthook__(exc_type, exc, tb)
            return
        if self.handled:
            # The app is already closing; later errors (often the same timer
            # failing again while the dialog is open) add nothing.
            return
        self.handled = True

        details = "".join(traceback.format_exception(exc_type, exc, tb))
        if sys.stderr is not None:  # None in the windowed exe
            sys.stderr.write(details)
        try:
            where = f"Details were saved to:\n{save_crash_log(self.log_dir, details).resolve()}"
        except OSError as save_error:
            where = f"The details could not be saved ({save_error})."

        summary = "".join(traceback.format_exception_only(exc_type, exc)).strip()
        self.show_dialog(f"{APP_NAME} hit an unexpected error and has to close.\n\n{summary}\n\n{where}")

        app = QApplication.instance()
        if app is not None:
            app.exit(1)


def install(log_dir: Path | str = "log") -> CrashHandler:
    """Make a CrashHandler the process's sys.excepthook and return it."""
    handler = CrashHandler(log_dir)
    sys.excepthook = handler
    return handler
