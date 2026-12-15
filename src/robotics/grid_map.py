"""The tabletop the robot moves on."""

DEFAULT_SIZE = 5


class GridMap:
    """A rectangular grid of cells; (0, 0) is the SOUTH WEST corner."""

    def __init__(self, width: int = DEFAULT_SIZE, height: int = DEFAULT_SIZE) -> None:
        if width < 1 or height < 1:
            raise ValueError(f"Grid must be at least 1x1, got {width}x{height}")
        self._width = width
        self._height = height

    @property
    def width(self) -> int:
        return self._width

    @property
    def height(self) -> int:
        return self._height

    def is_valid_cell(self, x: int, y: int) -> bool:
        """True if (x, y) is on the table."""
        return 0 <= x < self._width and 0 <= y < self._height
