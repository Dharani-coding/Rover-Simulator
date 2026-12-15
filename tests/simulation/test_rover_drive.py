"""RoverDrive: wheel commands and pose readings of the physics robot."""

import pytest

from robotics import GridMap
from simulation import MujocoSimulation, RoverDrive
from simulation.rover_drive import DRIVE_SPEED
from simulation.scene_builder import board_top_z

WHEELS = ("wheel_fl", "wheel_rl", "wheel_fr", "wheel_rr")


@pytest.fixture
def sim():
    return MujocoSimulation(GridMap(5, 5))


@pytest.fixture
def drive(sim):
    return RoverDrive(sim)


@pytest.fixture
def placed(sim, drive):
    """Robot at the board centre facing NORTH (yaw 90), settled on its wheels."""
    drive.place(0.0, 0.0, 90)
    sim.advance(0.2)
    return drive


def run(sim, drive, seconds):
    sim.advance(seconds)
    return drive.get_world_pose()


def heading_change(before, after):
    return (after - before + 180) % 360 - 180


class TestPlace:
    @pytest.mark.parametrize("yaw", [0, 90, 180, 270])
    def test_place_sets_world_pose(self, drive, yaw):
        drive.place(0.2, -0.4, yaw)
        assert drive.get_world_pose() == pytest.approx((0.2, -0.4, yaw))
        assert drive.get_height() == pytest.approx(board_top_z())

    def test_robot_geoms_follow_the_pose(self, sim, drive):
        drive.place(0.4, 0.4, 90)
        chassis_x, chassis_y, _ = sim.data.geom("chassis").xpos
        assert (chassis_x, chassis_y) == pytest.approx((0.4, 0.4))

    def test_place_notifies_listeners(self, sim, drive):
        calls = []
        sim.subscribe(lambda: calls.append(1))
        drive.place(0.0, 0.0, 0)
        assert calls == [1]

    def test_place_stops_the_robot(self, sim, placed):
        placed.drive_forward()
        run(sim, placed, 0.5)
        placed.place(-0.4, -0.4, 0)
        assert sim.data.ctrl == pytest.approx([0] * 4)
        x, y, _ = run(sim, placed, 0.5)
        assert (x, y) == pytest.approx((-0.4, -0.4), abs=1e-3)


class TestCommands:
    def test_left_and_right_wheels_get_matching_commands(self, sim, drive):
        drive.set_wheel_velocity(2.0, -3.0)
        ctrl = {name: sim.data.ctrl[sim.model.actuator(name).id] for name in WHEELS}
        assert ctrl == {"wheel_fl": 2.0, "wheel_rl": 2.0, "wheel_fr": -3.0, "wheel_rr": -3.0}

    def test_rests_on_the_board(self, sim, placed):
        before = placed.get_world_pose()
        assert run(sim, placed, 1.0) == pytest.approx(before, abs=1e-3)
        assert placed.get_height() == pytest.approx(board_top_z(), abs=1e-3)

    def test_forward_drives_along_heading(self, sim, placed):
        x0, y0, yaw0 = placed.get_world_pose()
        placed.drive_forward()
        x, y, yaw = run(sim, placed, 1.0)
        assert y - y0 == pytest.approx(DRIVE_SPEED * 1.0, rel=0.2)  # NORTH is +y
        assert x == pytest.approx(x0, abs=2e-3)
        assert heading_change(yaw0, yaw) == pytest.approx(0, abs=1)

    def test_backward_drives_the_other_way(self, sim, placed):
        _, y0, _ = placed.get_world_pose()
        placed.drive_backward()
        _, y, _ = run(sim, placed, 1.0)
        assert y < y0 - 0.05

    @pytest.mark.parametrize("turn, sign", [("rotate_left", +1), ("rotate_right", -1)])
    def test_rotates_in_place(self, sim, placed, turn, sign):
        x0, y0, yaw0 = placed.get_world_pose()
        getattr(placed, turn)()
        x, y, yaw = run(sim, placed, 0.5)
        assert sign * heading_change(yaw0, yaw) > 20
        assert (x, y) == pytest.approx((x0, y0), abs=5e-3)

    def test_stop_brings_robot_to_rest(self, sim, placed):
        placed.drive_forward()
        run(sim, placed, 0.5)
        placed.stop()
        run(sim, placed, 0.5)
        assert placed.get_velocity() == pytest.approx((0, 0), abs=1e-2)


class TestReadings:
    def test_velocity_while_driving(self, sim, placed):
        placed.drive_forward()
        run(sim, placed, 1.0)
        speed, yaw_rate = placed.get_velocity()
        assert speed == pytest.approx(DRIVE_SPEED, rel=0.2)
        assert yaw_rate == pytest.approx(0, abs=2)

    def test_yaw_rate_sign_when_turning_left(self, sim, placed):
        placed.rotate_left()
        run(sim, placed, 0.5)
        assert placed.get_velocity()[1] > 0  # anticlockwise is positive
