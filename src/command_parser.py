"""Turns text lines such as "PLACE 1,2,EAST" into command objects."""

import re
from dataclasses import dataclass

from robotics import Direction


@dataclass(frozen=True)
class PlaceCommand:
    x: int
    y: int
    facing: Direction


@dataclass(frozen=True)
class MoveCommand:
    pass


@dataclass(frozen=True)
class LeftCommand:
    pass


@dataclass(frozen=True)
class RightCommand:
    pass


@dataclass(frozen=True)
class ReportCommand:
    pass


Command = PlaceCommand | MoveCommand | LeftCommand | RightCommand | ReportCommand


class CommandParseError(ValueError):
    """The line is not a valid command. The message says why, for the user."""


_SIMPLE_COMMANDS: dict[str, Command] = {
    "MOVE": MoveCommand(),
    "LEFT": LeftCommand(),
    "RIGHT": RightCommand(),
    "REPORT": ReportCommand(),
}

# "PLACE X,Y,F": spaces are allowed around the commas; X and Y may be negative
# so that "PLACE -1,0,NORTH" parses and is then rejected by the table bounds.
_PLACE_ARGS = re.compile(r"^\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*([A-Za-z]+)\s*$")


def parse_command(line: str) -> Command | None:
    """Parse one line of input.

    Keywords and directions are case-insensitive. Returns None for blank lines
    and comments (lines starting with "#"). Raises CommandParseError for
    anything else that is not a valid command.
    """
    text = line.strip()
    if not text or text.startswith("#"):
        return None

    keyword, _, args = text.partition(" ")
    keyword = keyword.upper()

    if keyword in _SIMPLE_COMMANDS:
        if args.strip():
            raise CommandParseError(f"{keyword} takes no arguments: {text!r}")
        return _SIMPLE_COMMANDS[keyword]

    if keyword == "PLACE":
        match = _PLACE_ARGS.match(args)
        if match is None:
            raise CommandParseError(f"PLACE must be 'PLACE X,Y,F', got: {text!r}")
        x, y, facing_name = match.groups()
        try:
            facing = Direction[facing_name.upper()]
        except KeyError:
            valid = ", ".join(d.name for d in Direction)
            raise CommandParseError(f"Unknown direction {facing_name!r}; expected one of {valid}") from None
        return PlaceCommand(int(x), int(y), facing)

    raise CommandParseError(f"Unknown command: {text!r}")
