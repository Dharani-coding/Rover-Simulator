"""Plain data types for the robot. All behaviour lives in RoverRobot."""

from dataclasses import dataclass
from enum import Enum


class Direction(Enum):
    NORTH = "NORTH"
    EAST = "EAST"
    SOUTH = "SOUTH"
    WEST = "WEST"


@dataclass(frozen=True)
class RobotPose:
    """Grid cell (x, y) and facing. (0, 0) is the SOUTH WEST corner."""

    x: int
    y: int
    facing: Direction


class RobotStatus(Enum):
    UNPLACED = "unplaced"  # not on the table yet
    IDLE = "idle"  # placed and ready for a command
    MOVING = "moving"  # animating a one-cell move
    ROTATING = "rotating"  # animating a 90-degree turn
