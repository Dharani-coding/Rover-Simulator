"""MotionController: drives the physics robot from cell to cell with its wheels (no Qt)."""

import math

import pytest

from robotics import Direction, GridMap, RobotPose, RobotStatus, RoverRobot
from simulation import MotionController, MujocoSimulation, RoverDrive, cell_center
from simulation.motion_controller import MotionResult
from simulation.scene_builder import FACING_YAW, board_top_z

TICK = 0.016  # the GUI's physics tick
POSITION_TOLERANCE = 0.01  # m: the robot stops within a few mm of the cell centre
YAW_TOLERANCE = 2.0  # degrees


@pytest.fixture
def sim():
    return MujocoSimulation(GridMap(5, 5))


@pytest.fixture
def robot():
    robot = RoverRobot()
    robot.set_position(2, 2, Direction.NORTH)
    return robot


@pytest.fixture
def drive(sim):
    return RoverDrive(sim)


@pytest.fixture
def motion(sim, drive, robot):
    controller = MotionController(drive, robot, sim.grid)
    controller.sim = sim  # the clock the tests advance (see tick)
    controller.jump_to(RobotPose(2, 2, Direction.NORTH))
    return controller


def tick(motion, dt=TICK) -> None:
    """One physics tick, as MainWindow does it: set the wheels, then run the physics."""
    motion.update(dt)
    motion.sim.advance(dt)


def run_until_idle(motion, max_seconds=30.0) -> float:
    """Tick until the controller is idle; returns the simulated time it took."""
    elapsed = 0.0
    while motion.is_busy():
        assert elapsed < max_seconds, "motion never finished"
        tick(motion)
        elapsed += TICK
    return elapsed


def assert_on(sim, pose: RobotPose) -> None:
    x, y, yaw = RoverDrive(sim).get_world_pose()
    assert (x, y) == pytest.approx(cell_center(pose.x, pose.y, sim.grid), abs=POSITION_TOLERANCE)
    assert (yaw - FACING_YAW[pose.facing] + 180) % 360 - 180 == pytest.approx(0, abs=YAW_TOLERANCE)


class TestJump:
    def test_jump_puts_robot_on_cell_at_rest(self, sim, motion):
        motion.jump_to(RobotPose(3, 1, Direction.WEST))
        assert not motion.is_busy()
        assert_on(sim, RobotPose(3, 1, Direction.WEST))
        assert sim.data.ctrl == pytest.approx([0, 0, 0, 0])

    def test_jump_drops_queued_motion(self, sim, motion, robot):
        motion.go_to(RobotPose(2, 3, Direction.NORTH))
        tick(motion)
        motion.go_to(RobotPose(2, 4, Direction.NORTH))
        motion.jump_to(RobotPose(0, 0, Direction.EAST))
        assert not motion.is_busy()
        assert robot.status is RobotStatus.IDLE
        tick(motion, 1.0)
        assert_on(sim, RobotPose(0, 0, Direction.EAST))

    def test_go_to_before_any_pose_jumps(self, sim, drive, robot):
        controller = MotionController(drive, robot, sim.grid)
        controller.go_to(RobotPose(1, 1, Direction.SOUTH))
        assert not controller.is_busy()
        assert_on(sim, RobotPose(1, 1, Direction.SOUTH))

    def test_same_pose_is_not_queued(self, motion):
        motion.go_to(RobotPose(2, 2, Direction.NORTH))
        assert not motion.is_busy()


class TestMove:
    @pytest.mark.parametrize(
        "facing, target",
        [(Direction.NORTH, (2, 3)), (Direction.EAST, (3, 2)), (Direction.SOUTH, (2, 1)), (Direction.WEST, (1, 2))],
    )
    def test_drives_one_cell(self, sim, motion, facing, target):
        motion.jump_to(RobotPose(2, 2, facing))
        motion.go_to(RobotPose(*target, facing))
        run_until_idle(motion)
        assert motion.last_result is MotionResult.REACHED
        assert_on(sim, RobotPose(*target, facing))

    def test_is_driven_by_the_wheels(self, sim, drive, motion):
        motion.go_to(RobotPose(2, 3, Direction.NORTH))
        start_y = drive.get_world_pose()[1]
        tick(motion)
        assert sim.data.ctrl == pytest.approx([sim.data.ctrl[0]] * 4)  # all wheels forward
        assert sim.data.ctrl[0] > 0
        for _ in range(10):
            tick(motion)
        y = drive.get_world_pose()[1]
        assert start_y < y < cell_center(2, 3, sim.grid)[1]  # partway, not teleported

    def test_status_moving_then_idle(self, motion, robot):
        motion.go_to(RobotPose(2, 3, Direction.NORTH))
        tick(motion)
        assert robot.status is RobotStatus.MOVING
        run_until_idle(motion)
        assert robot.status is RobotStatus.IDLE

    def test_stops_and_rests_after_moving(self, sim, drive, motion):
        motion.go_to(RobotPose(2, 3, Direction.NORTH))
        run_until_idle(motion)
        assert sim.data.ctrl == pytest.approx([0, 0, 0, 0])
        before = drive.get_world_pose()
        sim.advance(1.0)
        assert drive.get_world_pose() == pytest.approx(before, abs=2e-3)

    def test_takes_a_couple_of_seconds(self, motion):
        motion.go_to(RobotPose(2, 3, Direction.NORTH))
        assert 0.5 < run_until_idle(motion) < 3.0


class TestTurn:
    @pytest.mark.parametrize("facing", [Direction.WEST, Direction.EAST])  # left, right from NORTH
    def test_turns_on_the_spot(self, sim, motion, facing):
        motion.go_to(RobotPose(2, 2, facing))
        run_until_idle(motion)
        assert motion.last_result is MotionResult.REACHED
        assert_on(sim, RobotPose(2, 2, facing))

    def test_left_turn_spins_left_wheels_back(self, sim, motion):
        motion.go_to(RobotPose(2, 2, Direction.WEST))
        tick(motion)
        left = sim.data.ctrl[sim.model.actuator("wheel_fl").id]
        right = sim.data.ctrl[sim.model.actuator("wheel_fr").id]
        assert left < 0 < right

    def test_turn_across_zero_degrees(self, sim, motion):
        motion.jump_to(RobotPose(2, 2, Direction.SOUTH))  # yaw 270
        motion.go_to(RobotPose(2, 2, Direction.EAST))  # yaw 0: a left turn
        run_until_idle(motion)
        assert_on(sim, RobotPose(2, 2, Direction.EAST))

    def test_status_rotating(self, motion, robot):
        motion.go_to(RobotPose(2, 2, Direction.EAST))
        tick(motion)
        assert robot.status is RobotStatus.ROTATING


class TestSequence:
    def test_queued_commands_play_in_order(self, sim, motion, robot):
        path = [
            RobotPose(2, 3, Direction.NORTH),
            RobotPose(2, 3, Direction.EAST),
            RobotPose(3, 3, Direction.EAST),
        ]
        for pose in path:
            motion.go_to(pose)
        statuses = []
        while motion.is_busy():
            tick(motion)
            if not statuses or statuses[-1] is not robot.status:
                statuses.append(robot.status)
        assert statuses == [RobotStatus.MOVING, RobotStatus.ROTATING, RobotStatus.MOVING, RobotStatus.IDLE]
        assert_on(sim, path[-1])

    def test_full_lap_ends_where_it_started(self, sim, motion):
        """Errors from one motion do not build up over the next ones."""
        pose = RobotPose(1, 1, Direction.NORTH)
        motion.jump_to(pose)
        for facing, (dx, dy) in [
            (Direction.NORTH, (0, 1)),
            (Direction.EAST, (1, 0)),
            (Direction.SOUTH, (0, -1)),
            (Direction.WEST, (-1, 0)),
        ]:
            pose = RobotPose(pose.x, pose.y, facing)
            motion.go_to(pose)
            for _ in range(3):
                pose = RobotPose(pose.x + dx, pose.y + dy, facing)
                motion.go_to(pose)
        run_until_idle(motion, max_seconds=60)
        assert_on(sim, RobotPose(1, 1, Direction.WEST))
        assert RoverDrive(sim).get_height() == pytest.approx(board_top_z(), abs=1e-3)  # still on the table

    def test_robot_stays_level(self, sim, motion):
        for pose in [RobotPose(2, 3, Direction.NORTH), RobotPose(2, 4, Direction.NORTH)]:
            motion.go_to(pose)
        while motion.is_busy():
            tick(motion)
            _, qx, qy, _ = sim.data.xquat[sim.model.body("robot").id]
            tilt = math.degrees(math.acos(1 - 2 * (qx * qx + qy * qy)))
            assert tilt < 2


def test_unplaced_robot_status_untouched(sim, drive):
    robot = RoverRobot()
    MotionController(drive, robot, sim.grid).jump_to(RobotPose(1, 1, Direction.NORTH))
    assert robot.status is RobotStatus.UNPLACED
