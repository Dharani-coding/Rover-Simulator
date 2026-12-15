"""The robot itself: its pose, orientation, status and how it moves.

The robot knows nothing about the table. Checking that a position is on the
table is the job of GridMap, and CommandInterface asks it before moving the
robot (see command_interface.py).
"""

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
    """A robot with a pose (x, y, facing) and a status.

    It starts UNPLACED with no pose. Until set_position is called,
    move_forward, rotate_left and rotate_right do nothing and return False,
    and get_position and next_position return None.
    """

    def __init__(self) -> None:
        self._pose: RobotPose | None = None
        self._status = RobotStatus.UNPLACED

    @property
    def status(self) -> RobotStatus:
        return self._status

    def set_status(self, status: RobotStatus) -> None:
        """Set while an animation runs (MOVING/ROTATING), then back to IDLE."""
        self._status = status

    def get_position(self) -> RobotPose | None:
        """Current position and facing, or None if the robot has not been placed."""
        return self._pose

    def set_position(self, x: int, y: int, facing: Direction) -> None:
        """Put the robot at (x, y) facing `facing`. The caller checks the table."""
        self._pose = RobotPose(x, y, facing)
        if self._status is RobotStatus.UNPLACED:
            self._status = RobotStatus.IDLE

    def next_position(self) -> RobotPose | None:
        """Where move_forward would take the robot, without moving it.

        Returns None if the robot has not been placed.
        """
        if self._pose is None:
            return None
        dx, dy = STEP[self._pose.facing]
        return RobotPose(self._pose.x + dx, self._pose.y + dy, self._pose.facing)

    def move_forward(self) -> bool:
        """Move one cell forward. Returns False if the robot has not been placed."""
        target = self.next_position()
        if target is None:
            return False
        self._pose = target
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
