"""Tags every test with its level, so one level can be run on its own:

    uv run pytest -m unit          # one class at a time
    uv run pytest -m integration   # modules working together
    uv run pytest -m system        # the whole program, end to end

A test file gets the level listed below. A test that marks itself
(@pytest.mark.system, ...) keeps its own level.
"""

from pathlib import Path

import pytest

LEVELS = ("unit", "integration", "system")

FILE_LEVELS = {
    # One class or module on its own.
    "robotics/test_grid_map.py": "unit",
    "robotics/test_rover_robot.py": "unit",
    "test_command_parser.py": "unit",
    "test_command_logger.py": "unit",
    "test_crash_handler.py": "unit",
    "simulation/test_scene_builder.py": "unit",
    "simulation/test_view_overlay.py": "unit",
    # Several modules together (real MuJoCo physics, real Qt widgets).
    "test_command_interface.py": "integration",
    "simulation/test_mujoco_simulation.py": "integration",
    "simulation/test_rover_drive.py": "integration",
    "simulation/test_motion_controller.py": "integration",
    "test_gui.py": "integration",
    "test_cli.py": "integration",  # its end-to-end tests mark themselves "system"
}

TESTS_DIR = Path(__file__).parent


def pytest_collection_modifyitems(items):
    for item in items:
        if any(item.get_closest_marker(level) for level in LEVELS):
            continue
        path = Path(item.fspath).relative_to(TESTS_DIR).as_posix()
        level = FILE_LEVELS.get(path)
        if level is None:
            raise pytest.UsageError(f"{path} has no test level: add it to FILE_LEVELS in tests/conftest.py")
        item.add_marker(level)
