"""Command interface for the toy robot.

Placeholder implementations for now; the real robot logic comes later.
"""


def place(x: int, y: int, f: str) -> None:
    """Place the robot on the table at (x, y) facing f (NORTH/EAST/SOUTH/WEST)."""
    pass


def move() -> None:
    """Move the robot one unit forward in the direction it is facing."""
    pass


def left() -> None:
    """Rotate the robot 90 degrees to the left without changing its position."""
    pass


def right() -> None:
    """Rotate the robot 90 degrees to the right without changing its position."""
    pass


def report() -> str | None:
    """Return the robot's position and facing as "X,Y,F"."""
    return None
