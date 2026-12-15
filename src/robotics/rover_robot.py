"""The toy robot: its pose on the table and the rules for moving it."""

from robotics.grid_map import GridMap
from robotics.models import Direction, RobotPose, RobotStatus

# Directions in clockwise order: turning right is +1, turning left is -1.
CLOCKWISE = [Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST]

# (dx, dy) for one step forward in each direction.
STEP = {
    Direction.NORTH: (0, 1),
    Direction.EAST: (1, 0),
    Direction.SOUTH: (0, -1),
    Direction.WEST: (-1, 0),
}


class RoverRobot:
    """A robot on a grid that can never fall off.

    It starts unplaced. Until it is placed, move_forward, rotate_left and
    rotate_right do nothing and return False, and get_position returns None.
    Any set_position or move that would leave the table is ignored (returns False).
    """

    def __init__(self, grid: GridMap | None = None) -> None:
        self._grid = grid or GridMap()
        self._pose: RobotPose | None = None
        self._status = RobotStatus.UNPLACED

    @property
    def grid(self) -> GridMap:
        return self._grid

    @property
    def status(self) -> RobotStatus:
        return self._status

    def set_status(self, status: RobotStatus) -> None:
        """Set while an animation runs (MOVING/ROTATING), then back to IDLE."""
        self._status = status

    def get_position(self) -> RobotPose | None:
        """Current position and facing, or None if the robot has not been placed."""
        return self._pose

    def set_position(self, x: int, y: int, facing: Direction) -> bool:
        if not self._grid.is_valid_cell(x, y):
            return False
        self._pose = RobotPose(x, y, facing)
        if self._status is RobotStatus.UNPLACED:
            self._status = RobotStatus.IDLE
        return True

    def move_forward(self) -> bool:
        if self._pose is None:
            return False
        dx, dy = STEP[self._pose.facing]
        new_x, new_y = self._pose.x + dx, self._pose.y + dy
        if not self._grid.is_valid_cell(new_x, new_y):
            return False
        self._pose = RobotPose(new_x, new_y, self._pose.facing)
        return True

    def rotate_left(self) -> bool:
        return self._rotate(-1)

    def rotate_right(self) -> bool:
        return self._rotate(+1)

    def _rotate(self, steps: int) -> bool:
        if self._pose is None:
            return False
        index = CLOCKWISE.index(self._pose.facing)
        new_facing = CLOCKWISE[(index + steps) % len(CLOCKWISE)]
        self._pose = RobotPose(self._pose.x, self._pose.y, new_facing)
        return True
