"""GUI wiring tests: buttons drive CommandInterface and the view follows the robot.

The window is never shown, so the MuJoCo renderer (which needs OpenGL) is never
created; Qt runs on the "offscreen" platform so no display is needed.
"""

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest  # noqa: E402
from PyQt6.QtWidgets import QApplication  # noqa: E402

from main import MainWindow  # noqa: E402
from command_interface import CommandInterface  # noqa: E402
from robotics import Direction, GridMap, RobotPose, RoverRobot  # noqa: E402
from simulation import cell_center  # noqa: E402


@pytest.fixture(scope="session")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def window(app):
    win = MainWindow()
    yield win
    win.close()
    win.deleteLater()


def place(window: MainWindow, x: int, y: int, facing: Direction) -> None:
    window.x_combo.setCurrentText(str(x))
    window.y_combo.setCurrentText(str(y))
    window.facing_combo.setCurrentIndex(window.facing_combo.findData(facing))
    window.place_button.click()


def view_robot_xy(window: MainWindow) -> tuple[float, float]:
    x, y, _ = window.simulation.get_robot_world_pose()
    return x, y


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
        assert view_robot_xy(window) == pytest.approx(cell_center(1, 2, window.commands.grid))
        assert window.status_badge.text() == "Placed"
        assert window.move_button.isEnabled()
        assert "Placed at 1,2 facing EAST" in window.feedback.text()

    def test_place_again_moves_robot(self, window):
        place(window, 0, 0, Direction.NORTH)
        place(window, 4, 4, Direction.SOUTH)
        assert window.commands.robot.get_position() == RobotPose(4, 4, Direction.SOUTH)
        assert view_robot_xy(window) == pytest.approx(cell_center(4, 4, window.commands.grid))


class TestCommands:
    def test_brief_example_c_with_buttons(self, window):
        place(window, 1, 2, Direction.EAST)
        window.move_button.click()
        window.move_button.click()
        window.left_button.click()
        window.move_button.click()
        window.report_button.click()

        assert window.status_text.text() == "Output: 3,3,NORTH"
        assert view_robot_xy(window) == pytest.approx(cell_center(3, 3, window.commands.grid))

    def test_right_turn(self, window):
        place(window, 2, 2, Direction.NORTH)
        window.right_button.click()
        window.report_button.click()
        assert window.status_text.text() == "Output: 2,2,EAST"
        assert "Turned right" in window.feedback.text()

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
        from simulation.mujoco_simulation import CELL_SIZE

        board = wide_window.simulation.model.geom("board")
        assert board.size[0] == pytest.approx(7 * CELL_SIZE / 2)
        assert board.size[1] == pytest.approx(3 * CELL_SIZE / 2)

    def test_robot_drawn_in_far_corner(self, wide_window):
        place(wide_window, 6, 2, Direction.NORTH)
        assert view_robot_xy(wide_window) == pytest.approx(cell_center(6, 2, wide_window.commands.grid))

    def test_far_corner_cell_is_inside_board(self, wide_window):
        from simulation.mujoco_simulation import CELL_SIZE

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
            x, y, yaw = sim.get_robot_world_pose()
            assert (x, y) == pytest.approx(cell_center(2, 3, commands.grid))
            assert yaw == pytest.approx(180)
        finally:
            win.close()
            win.deleteLater()
