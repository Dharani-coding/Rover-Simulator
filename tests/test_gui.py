"""GUI wiring tests: buttons drive CommandInterface and the view follows the robot.

The window is never shown, so the MuJoCo renderer (which needs OpenGL) is never
created; Qt runs on the "offscreen" platform so no display is needed.
"""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest  # noqa: E402
from PyQt6.QtWidgets import QApplication  # noqa: E402

from command_interface import CommandInterface  # noqa: E402
from command_logger import CommandLogger  # noqa: E402
from main import MainWindow  # noqa: E402
from robotics import Direction, GridMap, RobotPose, RoverRobot  # noqa: E402
from simulation import cell_center  # noqa: E402


@pytest.fixture(scope="session")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def window(app, tmp_path):
    # Log into a temporary folder so tests never write to the real ./log.
    win = MainWindow(CommandInterface(RoverRobot(), GridMap(), CommandLogger(tmp_path / "log")))
    yield win
    win.close()
    win.deleteLater()


def place(window: MainWindow, x: int, y: int, facing: Direction) -> None:
    window.x_combo.setCurrentText(str(x))
    window.y_combo.setCurrentText(str(y))
    window.facing_combo.setCurrentIndex(window.facing_combo.findData(facing))
    window.place_button.click()


def finish_motion(window: MainWindow, max_seconds: float = 30.0) -> None:
    """Run the physics ticks (as the window's timer would) until the robot stops."""
    for _ in range(int(max_seconds / 0.016)):
        if not window.motion.is_busy():
            return
        window._on_physics_tick()
    raise AssertionError("robot still moving")


def view_robot_xy(window: MainWindow) -> tuple[float, float]:
    finish_motion(window)
    x, y, _ = window.drive.get_world_pose()
    return x, y


def approx_cell(x: int, y: int, grid: GridMap):
    """The physics robot stops within a few millimetres of the cell centre."""
    return pytest.approx(cell_center(x, y, grid), abs=0.01)


class TestBeforePlace:
    def test_robot_hidden_and_not_placed(self, window):
        assert not window.simulation.robot_visible
        assert window.status_badge.text() == "Not placed"
        assert window.commands.robot.get_position() is None

    def test_command_buttons_disabled(self, window):
        for button in (window.move_button, window.left_button, window.right_button, window.report_button):
            assert not button.isEnabled()
        assert window.place_button.isEnabled()

    def test_facing_dropdown_lists_all_directions(self, window):
        items = [window.facing_combo.itemData(i) for i in range(window.facing_combo.count())]
        assert items == list(Direction)


class TestPlace:
    def test_place_updates_robot_view_and_controls(self, window):
        place(window, 1, 2, Direction.EAST)

        assert window.commands.robot.get_position() == RobotPose(1, 2, Direction.EAST)
        assert window.simulation.robot_visible
        assert view_robot_xy(window) == approx_cell(1, 2, window.commands.grid)
        assert window.status_badge.text() == "Placed"
        assert window.move_button.isEnabled()
        assert "Placed at 1,2 facing EAST" in window.feedback.text()

    def test_place_again_moves_robot(self, window):
        place(window, 0, 0, Direction.NORTH)
        place(window, 4, 4, Direction.SOUTH)
        assert window.commands.robot.get_position() == RobotPose(4, 4, Direction.SOUTH)
        assert view_robot_xy(window) == approx_cell(4, 4, window.commands.grid)


class TestCommands:
    def test_brief_example_c_with_buttons(self, window):
        place(window, 1, 2, Direction.EAST)
        window.move_button.click()
        window.move_button.click()
        window.left_button.click()
        window.move_button.click()
        window.report_button.click()

        assert window.status_text.text() == "Output: 3,3,NORTH"
        assert view_robot_xy(window) == approx_cell(3, 3, window.commands.grid)

    def test_right_turn(self, window):
        place(window, 2, 2, Direction.NORTH)
        window.right_button.click()
        window.report_button.click()
        assert window.status_text.text() == "Output: 2,2,EAST"
        assert "Turned right" in window.feedback.text()


class TestDriving:
    def test_move_is_driven_not_teleported(self, window):
        place(window, 0, 0, Direction.NORTH)
        window.move_button.click()

        # The logical pose changes at once; the robot then drives there.
        assert window.commands.robot.get_position() == RobotPose(0, 1, Direction.NORTH)
        start_y = window.drive.get_world_pose()[1]
        assert start_y == pytest.approx(cell_center(0, 0, window.commands.grid)[1])
        for _ in range(10):
            window._on_physics_tick()
        assert window.status_badge.text() == "Moving"
        assert window.drive.get_world_pose()[1] > start_y

        finish_motion(window)
        assert window.status_badge.text() == "Placed"
        assert view_robot_xy(window) == approx_cell(0, 1, window.commands.grid)

    def test_turn_shows_turning(self, window):
        place(window, 2, 2, Direction.NORTH)
        window.left_button.click()
        window._on_physics_tick()
        assert window.status_badge.text() == "Turning"
        finish_motion(window)
        _, _, yaw = window.drive.get_world_pose()
        assert yaw == pytest.approx(180, abs=2)  # WEST

    def test_place_while_driving_jumps(self, window):
        place(window, 0, 0, Direction.NORTH)
        window.move_button.click()
        window._on_physics_tick()
        place(window, 4, 4, Direction.SOUTH)
        assert not window.motion.is_busy()
        assert view_robot_xy(window) == approx_cell(4, 4, window.commands.grid)

    def test_physics_runs_once_placed(self, window):
        assert not window._physics_timer.isActive()
        place(window, 1, 1, Direction.EAST)
        assert window._physics_timer.isActive()

    def test_blocked_move_warns_and_keeps_pose(self, window):
        place(window, 0, 4, Direction.NORTH)
        window.move_button.click()

        assert window.commands.robot.get_position() == RobotPose(0, 4, Direction.NORTH)
        assert "blocked" in window.feedback.text()
        assert window.feedback.property("warning") == "true"

    def test_successful_move_clears_warning(self, window):
        place(window, 0, 4, Direction.NORTH)
        window.move_button.click()  # blocked
        window.right_button.click()
        window.move_button.click()
        assert window.feedback.property("warning") == "false"
        assert window.commands.robot.get_position() == RobotPose(1, 4, Direction.EAST)

    def test_report_shows_current_pose_only_when_pressed(self, window):
        place(window, 0, 0, Direction.NORTH)
        window.report_button.click()
        window.move_button.click()
        assert window.status_text.text() == "Output: 0,0,NORTH"
        window.report_button.click()
        assert window.status_text.text() == "Output: 0,1,NORTH"


class TestGridSize:
    """The view, dropdowns and rules all follow the robot's GridMap."""

    @pytest.fixture
    def wide_window(self, app):
        win = MainWindow(CommandInterface(RoverRobot(), GridMap(width=7, height=3)))
        yield win
        win.close()
        win.deleteLater()

    def test_dropdowns_match_grid(self, wide_window):
        assert wide_window.x_combo.count() == 7
        assert wide_window.y_combo.count() == 3

    def test_board_size_matches_grid(self, wide_window):
        from simulation.scene_builder import CELL_SIZE

        board = wide_window.simulation.model.geom("board")
        assert board.size[0] == pytest.approx(7 * CELL_SIZE / 2)
        assert board.size[1] == pytest.approx(3 * CELL_SIZE / 2)

    def test_robot_drawn_in_far_corner(self, wide_window):
        place(wide_window, 6, 2, Direction.NORTH)
        assert view_robot_xy(wide_window) == approx_cell(6, 2, wide_window.commands.grid)

    def test_far_corner_cell_is_inside_board(self, wide_window):
        from simulation.scene_builder import CELL_SIZE

        x, y = cell_center(6, 2, wide_window.commands.grid)
        assert x == pytest.approx(7 * CELL_SIZE / 2 - CELL_SIZE / 2)
        assert y == pytest.approx(3 * CELL_SIZE / 2 - CELL_SIZE / 2)


class TestSharedSimulation:
    def test_view_renders_the_window_simulation(self, window):
        assert window.simulation_view.simulation is window.simulation

    def test_uses_given_simulation(self, app):
        from simulation import MujocoSimulation

        commands = CommandInterface(RoverRobot(), GridMap())
        sim = MujocoSimulation(commands.grid)
        win = MainWindow(commands, sim)
        try:
            place(win, 2, 3, Direction.WEST)
            x, y, yaw = win.drive.get_world_pose()
            assert (x, y) == pytest.approx(cell_center(2, 3, commands.grid))
            assert yaw == pytest.approx(180)
        finally:
            win.close()
            win.deleteLater()


class TestCommandLog:
    def test_buttons_are_logged_like_the_brief(self, window):
        place(window, 1, 2, Direction.EAST)
        window.move_button.click()
        window.move_button.click()
        window.left_button.click()
        window.move_button.click()
        window.report_button.click()
        assert window.commands.logger.command_history == [
            "PLACE 1,2,EAST",
            "MOVE",
            "MOVE",
            "LEFT",
            "MOVE",
            "REPORT",
            "Output: 3,3,NORTH",
        ]

    def test_save_log_writes_file_and_shows_path(self, window):
        place(window, 1, 1, Direction.SOUTH)
        window.save_log_button.click()
        saved = list(window.commands.logger.log_dir.glob("RoverSim_log_*.txt"))
        assert len(saved) == 1
        assert saved[0].read_text(encoding="utf-8") == "PLACE 1,1,SOUTH\n"
        assert window.log_status.text() == f"Log saved at {saved[0].resolve()}"

    def test_save_log_disabled_without_a_logger(self, app):
        win = MainWindow(CommandInterface(RoverRobot(), GridMap()))
        try:
            assert not win.save_log_button.isEnabled()
        finally:
            win.close()
            win.deleteLater()
