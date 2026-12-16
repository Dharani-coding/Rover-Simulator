"""CrashHandler: uncaught errors are logged, shown once, and never kill the app silently."""

import sys

import pytest

import crash_handler
from crash_handler import CrashHandler


def raise_and_catch(error: BaseException):
    """The (type, value, traceback) triple sys.excepthook receives for this error."""
    try:
        raise error
    except BaseException:
        return sys.exc_info()


@pytest.fixture
def dialogs():
    return []  # messages the handler would have shown


@pytest.fixture
def handler(tmp_path, dialogs):
    return CrashHandler(tmp_path / "log", show_dialog=dialogs.append)


def test_error_is_saved_to_a_crash_log(handler, tmp_path):
    handler(*raise_and_catch(ImportError("Failed to load GLFW3 shared library")))
    [log] = (tmp_path / "log").iterdir()
    assert log.name.startswith("RoverSim_crash_") and log.suffix == ".txt"
    text = log.read_text(encoding="utf-8")
    assert "Traceback" in text
    assert "ImportError: Failed to load GLFW3 shared library" in text


def test_user_is_told_what_failed_and_where_the_log_is(handler, dialogs, tmp_path):
    handler(*raise_and_catch(ValueError("bad pose")))
    [message] = dialogs
    assert "has to close" in message
    assert "ValueError: bad pose" in message
    assert str((tmp_path / "log").resolve()) in message


def test_only_the_first_error_is_reported(handler, dialogs, tmp_path):
    handler(*raise_and_catch(RuntimeError("first")))
    handler(*raise_and_catch(RuntimeError("second")))
    assert len(dialogs) == 1 and "first" in dialogs[0]
    assert len(list((tmp_path / "log").iterdir())) == 1


def test_user_is_still_told_when_the_log_cannot_be_saved(tmp_path, dialogs):
    blocker = tmp_path / "not_a_folder"
    blocker.write_text("")  # a file where the log folder should go
    CrashHandler(blocker, show_dialog=dialogs.append)(*raise_and_catch(RuntimeError("boom")))
    [message] = dialogs
    assert "RuntimeError: boom" in message
    assert "could not be saved" in message


def test_keyboard_interrupt_is_left_to_python(handler, dialogs, tmp_path, monkeypatch):
    passed_on = []
    monkeypatch.setattr(sys, "__excepthook__", lambda *exc: passed_on.append(exc[0]))
    handler(*raise_and_catch(KeyboardInterrupt()))
    assert passed_on == [KeyboardInterrupt]
    assert dialogs == [] and not (tmp_path / "log").exists()


def test_install_sets_sys_excepthook(monkeypatch, tmp_path):
    monkeypatch.setattr(sys, "excepthook", sys.excepthook)  # restored after the test
    installed = crash_handler.install(tmp_path)
    assert sys.excepthook is installed
    assert installed.log_dir == tmp_path
