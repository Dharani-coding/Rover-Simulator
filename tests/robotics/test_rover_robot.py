import pytest

from robotics import Direction, GridMap, RobotPose, RobotStatus, RoverRobot

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST


def placed_robot(x: int, y: int, facing: Direction) -> RoverRobot:
    robot = RoverRobot()
    assert robot.set_pose(RobotPose(x, y, facing))
    return robot


def do_move(robot: RoverRobot) -> None:
    """MOVE as the command layer will do it: commit the next pose if there is one."""
    target = robot.get_next_pose()
    if target is not None:
        robot.set_pose(target)


class TestUnplaced:
    def test_starts_unplaced(self):
        robot = RoverRobot()
        assert robot.status is RobotStatus.UNPLACED
        assert not robot.is_placed()
        assert robot.get_pose() is None

    def test_commands_have_no_effect(self):
        robot = RoverRobot()
        assert robot.get_next_pose() is None
        assert robot.get_left_pose() is None
        assert robot.get_right_pose() is None
        assert robot.report() is None

    def test_cannot_set_placed_status(self):
        with pytest.raises(ValueError):
            RoverRobot().set_status(RobotStatus.IDLE)


class TestPlace:
    def test_valid_place(self):
        robot = RoverRobot()
        assert robot.set_pose(RobotPose(1, 2, E))
        assert robot.get_pose() == RobotPose(1, 2, E)
        assert robot.status is RobotStatus.IDLE

    @pytest.mark.parametrize(("x", "y"), [(5, 0), (0, 5), (-1, 0), (0, -1), (7, 7)])
    def test_initial_place_off_table_is_ignored(self, x, y):
        robot = RoverRobot()
        assert not robot.set_pose(RobotPose(x, y, N))
        assert not robot.is_placed()
        assert robot.status is RobotStatus.UNPLACED

    def test_place_again_moves_robot(self):
        robot = placed_robot(0, 0, N)
        assert robot.set_pose(RobotPose(4, 4, S))
        assert robot.get_pose() == RobotPose(4, 4, S)

    def test_invalid_place_keeps_previous_pose(self):
        robot = placed_robot(2, 2, W)
        assert not robot.set_pose(RobotPose(5, 5, N))
        assert robot.get_pose() == RobotPose(2, 2, W)

    def test_uses_custom_grid(self):
        robot = RoverRobot(GridMap(10, 10))
        assert robot.set_pose(RobotPose(9, 9, N))


class TestMove:
    @pytest.mark.parametrize(
        ("facing", "expected"),
        [(N, (2, 3)), (E, (3, 2)), (S, (2, 1)), (W, (1, 2))],
    )
    def test_next_pose(self, facing, expected):
        target = placed_robot(2, 2, facing).get_next_pose()
        assert (target.x, target.y, target.facing) == (*expected, facing)

    def test_next_pose_does_not_move_robot(self):
        robot = placed_robot(2, 2, N)
        robot.get_next_pose()
        assert robot.get_pose() == RobotPose(2, 2, N)

    @pytest.mark.parametrize(
        ("x", "y", "facing"),
        [(0, 4, N), (4, 4, N), (4, 0, E), (4, 4, E), (0, 0, S), (4, 0, S), (0, 0, W), (0, 4, W)],
    )
    def test_move_off_edge_is_prevented(self, x, y, facing):
        robot = placed_robot(x, y, facing)
        assert robot.get_next_pose() is None
        do_move(robot)
        assert robot.get_pose() == RobotPose(x, y, facing)

    def test_valid_moves_still_allowed_after_blocked_move(self):
        robot = placed_robot(0, 4, N)
        do_move(robot)  # blocked at the north edge
        robot.set_pose(robot.get_right_pose())
        do_move(robot)
        assert robot.report() == "1,4,EAST"

    def test_walk_across_table_stops_at_edge(self):
        robot = placed_robot(0, 0, E)
        for _ in range(10):
            do_move(robot)
        assert robot.report() == "4,0,EAST"


class TestTurn:
    def test_left_and_right(self):
        robot = placed_robot(3, 1, N)
        assert robot.get_left_pose() == RobotPose(3, 1, W)
        assert robot.get_right_pose() == RobotPose(3, 1, E)

    def test_turning_in_a_corner_is_allowed(self):
        robot = placed_robot(0, 0, S)
        robot.set_pose(robot.get_left_pose())
        assert robot.report() == "0,0,EAST"


class TestStatus:
    def test_set_moving_and_back_to_idle(self):
        robot = placed_robot(0, 0, N)
        robot.set_status(RobotStatus.MOVING)
        assert robot.status is RobotStatus.MOVING
        robot.set_status(RobotStatus.IDLE)
        assert robot.status is RobotStatus.IDLE

    def test_placed_robot_cannot_become_unplaced(self):
        with pytest.raises(ValueError):
            placed_robot(0, 0, N).set_status(RobotStatus.UNPLACED)

    def test_place_keeps_current_status(self):
        robot = placed_robot(0, 0, N)
        robot.set_status(RobotStatus.MOVING)
        robot.set_pose(RobotPose(1, 1, N))
        assert robot.status is RobotStatus.MOVING


class TestBriefExamples:
    """The three example inputs from the brief, applied to the robot model."""

    def test_example_a(self):
        robot = placed_robot(0, 0, N)
        do_move(robot)
        assert robot.report() == "0,1,NORTH"

    def test_example_b(self):
        robot = placed_robot(0, 0, N)
        robot.set_pose(robot.get_left_pose())
        assert robot.report() == "0,0,WEST"

    def test_example_c(self):
        robot = placed_robot(1, 2, E)
        do_move(robot)
        do_move(robot)
        robot.set_pose(robot.get_left_pose())
        do_move(robot)
        assert robot.report() == "3,3,NORTH"
