import pytest

from command_parser import (
    CommandParseError,
    LeftCommand,
    MoveCommand,
    PlaceCommand,
    ReportCommand,
    RightCommand,
    parse_command,
)
from robotics import Direction


@pytest.mark.parametrize(
    ("line", "expected"),
    [
        ("MOVE", MoveCommand()),
        ("LEFT", LeftCommand()),
        ("RIGHT", RightCommand()),
        ("REPORT", ReportCommand()),
        ("PLACE 0,0,NORTH", PlaceCommand(0, 0, Direction.NORTH)),
        ("PLACE 1,2,EAST", PlaceCommand(1, 2, Direction.EAST)),
        ("PLACE 4,4,SOUTH", PlaceCommand(4, 4, Direction.SOUTH)),
        ("PLACE 3,0,WEST", PlaceCommand(3, 0, Direction.WEST)),
    ],
)
def test_valid_commands(line, expected):
    assert parse_command(line) == expected


@pytest.mark.parametrize(
    ("line", "expected"),
    [
        ("move", MoveCommand()),
        ("Report", ReportCommand()),
        ("place 1,2,east", PlaceCommand(1, 2, Direction.EAST)),
        ("  MOVE  ", MoveCommand()),
        ("MOVE\n", MoveCommand()),
        ("PLACE 1, 2, EAST", PlaceCommand(1, 2, Direction.EAST)),
        ("PLACE   1 ,2 , EAST  ", PlaceCommand(1, 2, Direction.EAST)),
    ],
)
def test_lenient_case_and_whitespace(line, expected):
    assert parse_command(line) == expected


def test_off_table_coordinates_still_parse():
    # Bounds are the robot's job, not the parser's.
    assert parse_command("PLACE -1,7,NORTH") == PlaceCommand(-1, 7, Direction.NORTH)


@pytest.mark.parametrize("line", ["", "   ", "\n", "# a comment", "  # indented comment"])
def test_blank_and_comment_lines_are_skipped(line):
    assert parse_command(line) is None


@pytest.mark.parametrize(
    "line",
    [
        "JUMP",
        "MOVES",
        "MOVE 2",
        "REPORT now",
        "PLACE",
        "PLACE 1,2",
        "PLACE 1,2,",
        "PLACE 1,2,EAST,4",
        "PLACE a,2,EAST",
        "PLACE 1.5,2,EAST",
        "PLACE 1 2 EAST",
        "PLACE 1,2,UP",
        "PLACE 1,2,NORTHEAST",
        "PLACE1,2,EAST",
    ],
)
def test_invalid_lines_raise(line):
    with pytest.raises(CommandParseError):
        parse_command(line)


def test_unknown_direction_message_lists_valid_ones():
    with pytest.raises(CommandParseError, match="NORTH, EAST, SOUTH, WEST"):
        parse_command("PLACE 1,2,UP")
