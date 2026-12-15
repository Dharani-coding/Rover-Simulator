"""RoverRobot on its own: pose, orientation, status and motion.

The robot does not know about the table, so table-edge rules are tested in
test_command_interface.py, where the robot and GridMap are combined.
"""

import pytest

from robotics import Direction, RobotPose, RobotStatus, RoverRobot

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST


def placed_robot(x: int, y: int, facing: Direction) -> RoverRobot:
    robot = RoverRobot()
    robot.set_position(x, y, facing)
    return robot


class TestUnplaced:
    def test_starts_unplaced(self):
        robot = RoverRobot()
        assert robot.status is RobotStatus.UNPLACED
        assert robot.get_position() is None
        assert robot.next_position() is None

    def test_commands_are_ignored(self):
        robot = RoverRobot()
        assert not robot.move_forward()
        assert not robot.rotate_left()
        assert not robot.rotate_right()
        assert robot.get_position() is None


class TestSetPosition:
    def test_set_position(self):
        robot = placed_robot(1, 2, E)
        assert robot.get_position() == RobotPose(1, 2, E)
        assert robot.status is RobotStatus.IDLE

    def test_set_position_again(self):
        robot = placed_robot(0, 0, N)
        robot.set_position(4, 4, S)
        assert robot.get_position() == RobotPose(4, 4, S)

    def test_robot_does_not_check_the_table(self):
        # Bounds are GridMap's job; the robot accepts any position it is given.
        robot = placed_robot(-1, 99, W)
        assert robot.get_position() == RobotPose(-1, 99, W)


class TestMoveForward:
    @pytest.mark.parametrize(
        ("facing", "expected"),
        [(N, RobotPose(2, 3, N)), (E, RobotPose(3, 2, E)), (S, RobotPose(2, 1, S)), (W, RobotPose(1, 2, W))],
    )
    def test_next_position(self, facing, expected):
        robot = placed_robot(2, 2, facing)
        assert robot.next_position() == expected
        assert robot.get_position() == RobotPose(2, 2, facing)  # not moved yet

    @pytest.mark.parametrize(
        ("facing", "expected"),
        [(N, RobotPose(2, 3, N)), (E, RobotPose(3, 2, E)), (S, RobotPose(2, 1, S)), (W, RobotPose(1, 2, W))],
    )
    def test_move_forward(self, facing, expected):
        robot = placed_robot(2, 2, facing)
        assert robot.move_forward()
        assert robot.get_position() == expected

    def test_move_forward_goes_to_next_position(self):
        robot = placed_robot(0, 0, E)
        target = robot.next_position()
        robot.move_forward()
        assert robot.get_position() == target


class TestRotate:
    @pytest.mark.parametrize(("start", "expected"), [(N, W), (W, S), (S, E), (E, N)])
    def test_rotate_left(self, start, expected):
        robot = placed_robot(2, 2, start)
        assert robot.rotate_left()
        assert robot.get_position() == RobotPose(2, 2, expected)

    @pytest.mark.parametrize(("start", "expected"), [(N, E), (E, S), (S, W), (W, N)])
    def test_rotate_right(self, start, expected):
        robot = placed_robot(2, 2, start)
        assert robot.rotate_right()
        assert robot.get_position() == RobotPose(2, 2, expected)

    def test_four_turns_return_to_start(self):
        robot = placed_robot(1, 3, N)
        for _ in range(4):
            robot.rotate_left()
        assert robot.get_position() == RobotPose(1, 3, N)


class TestStatus:
    def test_set_moving_and_back_to_idle(self):
        robot = placed_robot(0, 0, N)
        robot.set_status(RobotStatus.MOVING)
        assert robot.status is RobotStatus.MOVING
        robot.set_status(RobotStatus.IDLE)
        assert robot.status is RobotStatus.IDLE

    def test_set_position_again_keeps_current_status(self):
        robot = placed_robot(0, 0, N)
        robot.set_status(RobotStatus.MOVING)
        robot.set_position(1, 1, N)
        assert robot.status is RobotStatus.MOVING


class TestBriefExamples:
    def test_example_a(self):
        robot = placed_robot(0, 0, N)
        robot.move_forward()
        assert robot.get_position() == RobotPose(0, 1, N)

    def test_example_b(self):
        robot = placed_robot(0, 0, N)
        robot.rotate_left()
        assert robot.get_position() == RobotPose(0, 0, W)

    def test_example_c(self):
        robot = placed_robot(1, 2, E)
        robot.move_forward()
        robot.move_forward()
        robot.rotate_left()
        robot.move_forward()
        assert robot.get_position() == RobotPose(3, 3, N)
