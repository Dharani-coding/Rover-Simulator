"""Command-line entry point for RoverSim.

Reads toy robot commands from a file or standard input, one per line, and
prints the output of each REPORT to standard output. Invalid lines are
reported on standard error with their line number and skipped.

    roversim commands.txt          # read commands from a file
    roversim < commands.txt        # read commands from standard input
    roversim                       # type commands; end with Ctrl+D (Ctrl+Z, Enter on Windows)
    roversim --gui                 # open the 3D simulator window instead
"""

import argparse
import sys
from collections.abc import Iterable
from typing import TextIO

from command_interface import CommandInterface
from command_parser import CommandParseError


def run_commands(lines: Iterable[str], out: TextIO, err: TextIO) -> int:
    """Run each line as a command, writing REPORT output to `out`.

    Lines that are not valid commands are reported to `err` and skipped.
    Returns the number of invalid lines.
    """
    interface = CommandInterface()
    invalid = 0
    for line_number, line in enumerate(lines, start=1):
        try:
            output = interface.execute_line(line)
        except CommandParseError as error:
            invalid += 1
            print(f"line {line_number}: {error} (ignored)", file=err)
            continue
        if output is not None:
            print(output, file=out, flush=True)
    return invalid


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="roversim",
        description=(
            "Toy robot simulator. Reads PLACE X,Y,F / MOVE / LEFT / RIGHT / REPORT "
            "commands, one per line, and prints the output of each REPORT."
        ),
    )
    parser.add_argument(
        "file",
        nargs="?",
        type=argparse.FileType("r", encoding="utf-8"),
        default="-",
        help="file of commands to run (default: read from standard input)",
    )
    parser.add_argument(
        "--gui",
        action="store_true",
        help="open the 3D simulator window instead of reading commands",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.gui:
        import main as gui  # Qt and MuJoCo are only loaded when the GUI is requested

        gui.main()
        return 0

    if args.file is sys.stdin and sys.stdin.isatty():
        eof_key = "Ctrl+Z then Enter" if sys.platform == "win32" else "Ctrl+D"
        print(f"Enter commands, one per line. Press {eof_key} to finish.", file=sys.stderr)

    with args.file:
        run_commands(args.file, sys.stdout, sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
