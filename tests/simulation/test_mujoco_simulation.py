"""MujocoSimulation on its own: no Qt and no rendering (so no OpenGL needed)."""

import mujoco
import pytest

from robotics import Direction, GridMap
from simulation import MujocoSimulation, cell_center
from simulation.mujoco_simulation import (
    CELL_SIZE,
    DRIVE_SPEED,
    FACING_YAW,
    SCENE_XML_PATH,
    board_top_z,
)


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

    def test_robot_is_free_body_not_mocap(self, sim):
        assert sim.model.body("robot").mocapid[0] == -1
        assert sim.model.joint("robot_root").type == mujoco.mjtJoint.mjJNT_FREE

    def test_four_wheel_hinges_and_actuators(self, sim):
        for name in ("wheel_fl", "wheel_rl", "wheel_fr", "wheel_rr"):
            assert sim.model.joint(name).type == mujoco.mjtJoint.mjJNT_HINGE
            assert sim.model.actuator(name).trnid[0] == sim.model.joint(name).id

    def test_only_wheels_touch_the_board(self, sim):
        assert sim.model.geom("chassis").contype == 0
        assert sim.model.geom("wheel_fl").contype == 1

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
        sim.advance(0.1)
        assert calls == ["changed"] * 4  # advance notifies once, not per timestep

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


def run(sim, seconds):
    sim.advance(seconds)
    return sim.get_robot_world_pose()


def heading_change(before, after):
    return (after - before + 180) % 360 - 180


class TestDriving:
    """Physics: the wheels move the robot. Cell (2, 2) facing NORTH is the centre."""

    @pytest.fixture
    def placed(self, sim):
        sim.set_robot_pose(2, 2, Direction.NORTH)
        sim.advance(0.2)  # settle on the wheels
        return sim

    def test_rests_on_the_board(self, placed):
        before = placed.get_robot_world_pose()
        after = run(placed, 1.0)
        assert after == pytest.approx(before, abs=1e-3)
        assert placed.get_robot_height() == pytest.approx(board_top_z(), abs=1e-3)

    def test_forward_drives_along_heading(self, placed):
        x0, y0, yaw0 = placed.get_robot_world_pose()
        placed.drive_forward()
        x, y, yaw = run(placed, 1.0)
        assert y - y0 == pytest.approx(DRIVE_SPEED * 1.0, rel=0.2)  # NORTH is +y
        assert x == pytest.approx(x0, abs=2e-3)
        assert heading_change(yaw0, yaw) == pytest.approx(0, abs=1)

    def test_backward_drives_the_other_way(self, placed):
        _, y0, _ = placed.get_robot_world_pose()
        placed.drive_backward()
        _, y, _ = run(placed, 1.0)
        assert y < y0 - 0.05

    @pytest.mark.parametrize("turn, sign", [("rotate_left", +1), ("rotate_right", -1)])
    def test_rotates_in_place(self, placed, turn, sign):
        x0, y0, yaw0 = placed.get_robot_world_pose()
        getattr(placed, turn)()
        x, y, yaw = run(placed, 0.5)
        assert sign * heading_change(yaw0, yaw) > 20
        assert (x, y) == pytest.approx((x0, y0), abs=5e-3)

    def test_stop_brings_robot_to_rest(self, placed):
        placed.drive_forward()
        run(placed, 0.5)
        placed.stop()
        run(placed, 0.5)
        assert placed.data.qvel[:6] == pytest.approx([0] * 6, abs=1e-3)

    def test_left_and_right_wheels_get_matching_commands(self, sim):
        sim.set_wheel_velocity(2.0, -3.0)
        ctrl = {name: sim.data.ctrl[sim.model.actuator(name).id] for name in ("wheel_fl", "wheel_rl", "wheel_fr", "wheel_rr")}
        assert ctrl == {"wheel_fl": 2.0, "wheel_rl": 2.0, "wheel_fr": -3.0, "wheel_rr": -3.0}

    def test_place_stops_the_robot(self, placed):
        placed.drive_forward()
        run(placed, 0.5)
        placed.set_robot_pose(0, 0, Direction.EAST)
        assert placed.data.ctrl == pytest.approx([0] * 4)
        x, y, _ = run(placed, 0.5)
        assert (x, y) == pytest.approx(cell_center(0, 0, placed.grid), abs=1e-3)
