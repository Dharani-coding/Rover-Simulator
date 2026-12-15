"""Applies toy robot commands to a RoverRobot on a GridMap.

This is the single entry point for commands, whether they come from a file,
standard input or the GUI buttons. Every command takes effect immediately on
the logical robot; animating the change in the 3D view is a separate concern.

The robot and the table are separate: RoverRobot only knows its own pose and
how it moves, GridMap only knows which cells are on the table. This class is
where the two meet: it checks each target position against the map before
telling the robot to go there, so the robot can never fall off.
"""

from command_logger import CommandLogger
from command_parser import (
    Command,
    LeftCommand,
    MoveCommand,
    PlaceCommand,
    ReportCommand,
    RightCommand,
    parse_command,
)
from robotics import Direction, GridMap, RoverRobot


class CommandInterface:
    """Runs PLACE, MOVE, LEFT, RIGHT and REPORT against a robot.

    Rules (from the brief):
      - Everything is ignored until a valid PLACE has been executed.
      - PLACE off the table is ignored; the robot keeps its previous pose.
      - MOVE that would take the robot off the table is ignored.
      - LEFT/RIGHT rotate 90 degrees without changing position.
      - REPORT returns "X,Y,F"; it returns None while the robot is unplaced.

    place/move/left/right return True if the command changed the robot and
    False if it was ignored, so callers can give the user feedback.
    """

    def __init__(
        self,
        robot: RoverRobot | None = None,
        grid: GridMap | None = None,
        logger: CommandLogger | None = None,
    ) -> None:
        self._robot = robot if robot is not None else RoverRobot()
        self._grid = grid if grid is not None else GridMap()
        self.logger = logger  # if set, every command (and REPORT output) is recorded

    @property
    def robot(self) -> RoverRobot:
        return self._robot

    @property
    def grid(self) -> GridMap:
        return self._grid

    def place(self, x: int, y: int, facing: Direction) -> bool:
        self._log(f"PLACE {x},{y},{facing.value}")
        if not self._grid.is_valid_cell(x, y):
            return False
        self._robot.set_position(x, y, facing)
        return True

    def move(self) -> bool:
        self._log("MOVE")
        target = self._robot.next_position()
        if target is None or not self._grid.is_valid_cell(target.x, target.y):
            return False
        return self._robot.move_forward()

    def left(self) -> bool:
        self._log("LEFT")
        return self._robot.rotate_left()

    def right(self) -> bool:
        self._log("RIGHT")
        return self._robot.rotate_right()

    def report(self) -> str | None:
        """The REPORT output "X,Y,F", or None if the robot has not been placed."""
        self._log("REPORT")
        pose = self._robot.get_position()
        if pose is None:
            return None
        output = f"{pose.x},{pose.y},{pose.facing.value}"
        self._log(f"Output: {output}")
        return output

    def _log(self, line: str) -> None:
        if self.logger:
            self.logger.log_command(line)

    def execute(self, command: Command) -> str | None:
        """Run one parsed command. Returns the REPORT output, otherwise None."""
        match command:
            case PlaceCommand(x, y, facing):
                self.place(x, y, facing)
            case MoveCommand():
                self.move()
            case LeftCommand():
                self.left()
            case RightCommand():
                self.right()
            case ReportCommand():
                return self.report()
            case _:
                raise TypeError(f"Not a command: {command!r}")
        return None

    def execute_line(self, line: str) -> str | None:
        """Parse and run one line of text.

        Returns the REPORT output, otherwise None. Blank lines and comments are
        skipped. Raises CommandParseError if the line is not a valid command.
        """
        command = parse_command(line)
        return self.execute(command) if command is not None else None
