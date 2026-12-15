"""Applies toy robot commands to a RoverRobot.

This is the single entry point for commands, whether they come from a file,
standard input or the GUI buttons. Every command takes effect immediately on
the logical robot; animating the change in the 3D view is a separate concern.
"""

from command_parser import (
    Command,
    LeftCommand,
    MoveCommand,
    PlaceCommand,
    ReportCommand,
    RightCommand,
    parse_command,
)
from robotics import Direction, RobotPose, RoverRobot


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

    def __init__(self, robot: RoverRobot | None = None) -> None:
        self._robot = robot if robot is not None else RoverRobot()

    @property
    def robot(self) -> RoverRobot:
        return self._robot

    def place(self, x: int, y: int, facing: Direction) -> bool:
        return self._robot.set_pose(RobotPose(x, y, facing))

    def move(self) -> bool:
        return self._commit(self._robot.get_next_pose())

    def left(self) -> bool:
        return self._commit(self._robot.get_left_pose())

    def right(self) -> bool:
        return self._commit(self._robot.get_right_pose())

    def report(self) -> str | None:
        return self._robot.report()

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

    def _commit(self, target: RobotPose | None) -> bool:
        """Apply a pose computed by the robot; None means the command is ignored."""
        return target is not None and self._robot.set_pose(target)
