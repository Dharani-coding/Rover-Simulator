"""The robot model: its pose on the grid, its status and the toy robot rules."""

from robotics.grid_map import GridMap
from robotics.models import RobotPose, RobotStatus


class RoverRobot:
    """Holds the robot's logical pose and status, and enforces the table bounds.

    The robot starts UNPLACED with no pose. It never accepts a pose that is off
    the table, so it can never fall: invalid poses are rejected and the robot
    keeps its previous pose (or stays unplaced).
    """

    def __init__(self, grid: GridMap | None = None) -> None:
        self._grid = grid if grid is not None else GridMap()
        self._pose: RobotPose | None = None
        self._status = RobotStatus.UNPLACED

    @property
    def grid(self) -> GridMap:
        return self._grid

    @property
    def status(self) -> RobotStatus:
        return self._status

    def is_placed(self) -> bool:
        return self._pose is not None

    def get_pose(self) -> RobotPose | None:
        """Current pose, or None if the robot has not been placed."""
        return self._pose

    def set_pose(self, pose: RobotPose) -> bool:
        """Put the robot at `pose` if it is on the table.

        Used for PLACE and to commit MOVE/LEFT/RIGHT. Returns False and leaves
        the robot unchanged if the pose is off the table.
        """
        if not self._grid.is_valid_cell(pose.x, pose.y):
            return False
        self._pose = pose
        if self._status is RobotStatus.UNPLACED:
            self._status = RobotStatus.IDLE
        return True

    def get_next_pose(self) -> RobotPose | None:
        """Pose after one MOVE, or None if unplaced or the move would leave the table."""
        if self._pose is None:
            return None
        target = self._pose.forward()
        return target if self._grid.is_valid_cell(target.x, target.y) else None

    def get_left_pose(self) -> RobotPose | None:
        """Pose after a LEFT turn, or None if unplaced."""
        return self._pose.turned_left() if self._pose is not None else None

    def get_right_pose(self) -> RobotPose | None:
        """Pose after a RIGHT turn, or None if unplaced."""
        return self._pose.turned_right() if self._pose is not None else None

    def set_status(self, status: RobotStatus) -> None:
        """Set the status (e.g. MOVING while an animation runs).

        An unplaced robot can only be UNPLACED, and a placed robot can never go
        back to UNPLACED.
        """
        if (status is RobotStatus.UNPLACED) != (self._pose is None):
            raise ValueError(f"Cannot set status {status.name} when placed={self.is_placed()}")
        self._status = status

    def report(self) -> str | None:
        """Pose as "X,Y,F", or None if unplaced (REPORT is ignored)."""
        return str(self._pose) if self._pose is not None else None
