import pytest

from robotics import Direction, GridMap, RobotPose, RobotStatus, RoverRobot

N, E, S, W = Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST


def placed_robot(x: int, y: int, facing: Direction) -> RoverRobot:
    robot = RoverRobot()
    assert robot.set_position(x, y, facing)
    return robot


class TestUnplaced:
    def test_starts_unplaced(self):
        robot = RoverRobot()
        assert robot.status is RobotStatus.UNPLACED
        assert robot.get_position() is None

    def test_commands_are_ignored(self):
        robot = RoverRobot()
        assert not robot.move_forward()
        assert not robot.rotate_left()
        assert not robot.rotate_right()
        assert robot.get_position() is None


class TestPlace:
    def test_valid_place(self):
        robot = RoverRobot()
        assert robot.set_position(1, 2, E)
        assert robot.get_position() == RobotPose(1, 2, E)
        assert robot.status is RobotStatus.IDLE

    @pytest.mark.parametrize(("x", "y"), [(5, 0), (0, 5), (-1, 0), (0, -1), (7, 7)])
    def test_first_place_off_table_is_ignored(self, x, y):
        robot = RoverRobot()
        assert not robot.set_position(x, y, N)
        assert robot.get_position() is None
        assert robot.status is RobotStatus.UNPLACED

    def test_place_again(self):
        robot = placed_robot(0, 0, N)
        assert robot.set_position(4, 4, S)
        assert robot.get_position() == RobotPose(4, 4, S)

    def test_place_off_table_keeps_current_pose(self):
        robot = placed_robot(2, 2, W)
        assert not robot.set_position(5, 5, N)
        assert robot.get_position() == RobotPose(2, 2, W)

    def test_custom_grid_size(self):
        robot = RoverRobot(GridMap(10, 10))
        assert robot.set_position(9, 9, N)


class TestMoveForward:
    @pytest.mark.parametrize(
        ("facing", "expected"),
        [(N, RobotPose(2, 3, N)), (E, RobotPose(3, 2, E)), (S, RobotPose(2, 1, S)), (W, RobotPose(1, 2, W))],
    )
    def test_moves_one_cell_in_facing_direction(self, facing, expected):
        robot = placed_robot(2, 2, facing)
        assert robot.move_forward()
        assert robot.get_position() == expected

    @pytest.mark.parametrize(
        ("x", "y", "facing"),
        [(0, 4, N), (4, 4, N), (4, 0, E), (4, 4, E), (0, 0, S), (4, 0, S), (0, 0, W), (0, 4, W)],
    )
    def test_move_off_edge_is_ignored(self, x, y, facing):
        robot = placed_robot(x, y, facing)
        assert not robot.move_forward()
        assert robot.get_position() == RobotPose(x, y, facing)

    def test_valid_moves_still_work_after_blocked_move(self):
        robot = placed_robot(0, 4, N)
        assert not robot.move_forward()
        robot.rotate_right()
        assert robot.move_forward()
        assert robot.get_position() == RobotPose(1, 4, E)

    def test_drive_across_table_stops_at_edge(self):
        robot = placed_robot(0, 0, E)
        for _ in range(10):
            robot.move_forward()
        assert robot.get_position() == RobotPose(4, 0, E)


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

    def test_rotating_in_a_corner_is_allowed(self):
        robot = placed_robot(0, 0, S)
        assert robot.rotate_left()
        assert robot.get_position() == RobotPose(0, 0, E)


class TestStatus:
    def test_set_moving_and_back_to_idle(self):
        robot = placed_robot(0, 0, N)
        robot.set_status(RobotStatus.MOVING)
        assert robot.status is RobotStatus.MOVING
        robot.set_status(RobotStatus.IDLE)
        assert robot.status is RobotStatus.IDLE

    def test_place_again_keeps_current_status(self):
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
