"""Value types for the robot: compass direction, pose on the grid and status."""

from dataclasses import dataclass
from enum import Enum


class Direction(Enum):
    """Compass direction the robot faces, in clockwise order."""

    NORTH = (0, 1)
    EAST = (1, 0)
    SOUTH = (0, -1)
    WEST = (-1, 0)

    @property
    def dx(self) -> int:
        """Change in x for one step forward."""
        return self.value[0]

    @property
    def dy(self) -> int:
        """Change in y for one step forward."""
        return self.value[1]

    def left(self) -> "Direction":
        """Direction after a 90-degree turn anticlockwise."""
        return self._turn(-1)

    def right(self) -> "Direction":
        """Direction after a 90-degree turn clockwise."""
        return self._turn(1)

    def _turn(self, steps: int) -> "Direction":
        members = list(Direction)
        return members[(members.index(self) + steps) % len(members)]


@dataclass(frozen=True)
class RobotPose:
    """Logical pose: the grid cell (x, y) and the direction the robot faces.

    (0, 0) is the SOUTH WEST corner of the table; +x is EAST, +y is NORTH.
    Immutable: the methods return a new pose and leave this one unchanged.
    """

    x: int
    y: int
    facing: Direction

    def forward(self) -> "RobotPose":
        """Pose one cell ahead in the facing direction (not bounds-checked)."""
        return RobotPose(self.x + self.facing.dx, self.y + self.facing.dy, self.facing)

    def turned_left(self) -> "RobotPose":
        """Same cell, rotated 90 degrees left."""
        return RobotPose(self.x, self.y, self.facing.left())

    def turned_right(self) -> "RobotPose":
        """Same cell, rotated 90 degrees right."""
        return RobotPose(self.x, self.y, self.facing.right())

    def __str__(self) -> str:
        """The REPORT format, e.g. "0,1,NORTH"."""
        return f"{self.x},{self.y},{self.facing.name}"


class RobotStatus(Enum):
    """Lifecycle of the robot."""

    UNPLACED = "unplaced"  # not on the table yet
    IDLE = "idle"  # placed and ready for a command
    MOVING = "moving"  # animating a one-cell move
    ROTATING = "rotating"  # animating a 90-degree turn
