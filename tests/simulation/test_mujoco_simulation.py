"""MujocoSimulation on its own: no Qt and no rendering (so no OpenGL needed)."""

import pytest

from robotics import Direction, GridMap
from simulation import MujocoSimulation, cell_center
from simulation.mujoco_simulation import CELL_SIZE, FACING_YAW, SCENE_XML_PATH


@pytest.fixture
def sim():
    return MujocoSimulation(GridMap(5, 5))


def test_scene_file_exists():
    assert SCENE_XML_PATH.is_file()


class TestScene:
    def test_board_matches_grid(self):
        sim = MujocoSimulation(GridMap(width=7, height=3))
        board = sim.model.geom("board")
        assert board.size[0] == pytest.approx(7 * CELL_SIZE / 2)
        assert board.size[1] == pytest.approx(3 * CELL_SIZE / 2)

    def test_has_robot_body(self, sim):
        assert sim.model.body("robot").mocapid[0] >= 0

    def test_keeps_grid(self):
        grid = GridMap(4, 6)
        assert MujocoSimulation(grid).grid is grid


class TestCellCenter:
    def test_corners_of_5x5(self):
        grid = GridMap(5, 5)
        assert cell_center(0, 0, grid) == pytest.approx((-0.4, -0.4))
        assert cell_center(4, 4, grid) == pytest.approx((0.4, 0.4))
        assert cell_center(2, 2, grid) == pytest.approx((0.0, 0.0))

    def test_east_is_plus_x_and_north_is_plus_y(self):
        grid = GridMap(5, 5)
        x0, y0 = cell_center(1, 1, grid)
        x_east, _ = cell_center(2, 1, grid)
        _, y_north = cell_center(1, 2, grid)
        assert x_east > x0
        assert y_north > y0


class TestRobotPose:
    def test_robot_hidden_until_shown(self, sim):
        assert not sim.robot_visible
        sim.set_robot_visible(True)
        assert sim.robot_visible

    @pytest.mark.parametrize("facing", list(Direction))
    def test_set_robot_pose(self, sim, facing):
        sim.set_robot_pose(3, 1, facing)
        x, y, yaw = sim.get_robot_world_pose()
        assert (x, y) == pytest.approx(cell_center(3, 1, sim.grid))
        assert yaw == pytest.approx(FACING_YAW[facing])

    def test_robot_geoms_follow_the_pose(self, sim):
        sim.set_robot_pose(4, 4, Direction.NORTH)
        chassis_x, chassis_y, _ = sim.data.geom("chassis").xpos
        assert (chassis_x, chassis_y) == pytest.approx(cell_center(4, 4, sim.grid))


class TestListeners:
    def test_listeners_called_on_every_change(self, sim):
        calls = []
        sim.subscribe(lambda: calls.append("changed"))
        sim.set_robot_pose(0, 0, Direction.EAST)
        sim.set_robot_visible(True)
        sim.step()
        assert calls == ["changed", "changed", "changed"]

    def test_multiple_listeners(self, sim):
        first, second = [], []
        sim.subscribe(lambda: first.append(1))
        sim.subscribe(lambda: second.append(1))
        sim.set_robot_visible(True)
        assert first == second == [1]


def test_step_advances_time(sim):
    before = sim.data.time
    sim.step()
    assert sim.data.time > before
