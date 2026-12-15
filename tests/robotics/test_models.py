import dataclasses

import pytest

from robotics import Direction, RobotPose


class TestDirection:
    @pytest.mark.parametrize(
        ("start", "expected"),
        [
            (Direction.NORTH, Direction.WEST),
            (Direction.WEST, Direction.SOUTH),
            (Direction.SOUTH, Direction.EAST),
            (Direction.EAST, Direction.NORTH),
        ],
    )
    def test_left(self, start, expected):
        assert start.left() is expected

    @pytest.mark.parametrize(
        ("start", "expected"),
        [
            (Direction.NORTH, Direction.EAST),
            (Direction.EAST, Direction.SOUTH),
            (Direction.SOUTH, Direction.WEST),
            (Direction.WEST, Direction.NORTH),
        ],
    )
    def test_right(self, start, expected):
        assert start.right() is expected

    @pytest.mark.parametrize("direction", list(Direction))
    def test_four_turns_return_to_start(self, direction):
        assert direction.left().left().left().left() is direction
        assert direction.right().right().right().right() is direction

    @pytest.mark.parametrize("direction", list(Direction))
    def test_left_undoes_right(self, direction):
        assert direction.right().left() is direction

    @pytest.mark.parametrize(
        ("direction", "dx", "dy"),
        [
            (Direction.NORTH, 0, 1),
            (Direction.EAST, 1, 0),
            (Direction.SOUTH, 0, -1),
            (Direction.WEST, -1, 0),
        ],
    )
    def test_step_deltas(self, direction, dx, dy):
        assert (direction.dx, direction.dy) == (dx, dy)


class TestRobotPose:
    @pytest.mark.parametrize(
        ("facing", "expected_xy"),
        [
            (Direction.NORTH, (2, 3)),
            (Direction.EAST, (3, 2)),
            (Direction.SOUTH, (2, 1)),
            (Direction.WEST, (1, 2)),
        ],
    )
    def test_forward(self, facing, expected_xy):
        moved = RobotPose(2, 2, facing).forward()
        assert (moved.x, moved.y) == expected_xy
        assert moved.facing is facing

    def test_turns_keep_position(self):
        pose = RobotPose(1, 4, Direction.NORTH)
        assert pose.turned_left() == RobotPose(1, 4, Direction.WEST)
        assert pose.turned_right() == RobotPose(1, 4, Direction.EAST)

    def test_methods_do_not_mutate(self):
        pose = RobotPose(0, 0, Direction.NORTH)
        pose.forward()
        pose.turned_left()
        pose.turned_right()
        assert pose == RobotPose(0, 0, Direction.NORTH)

    def test_is_immutable(self):
        pose = RobotPose(0, 0, Direction.NORTH)
        with pytest.raises(dataclasses.FrozenInstanceError):
            pose.x = 1

    def test_str_is_report_format(self):
        assert str(RobotPose(3, 3, Direction.NORTH)) == "3,3,NORTH"
