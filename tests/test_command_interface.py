import pytest

from command_interface import CommandInterface
from command_logger import CommandLogger
from command_parser import CommandParseError, MoveCommand, PlaceCommand, ReportCommand
from robotics import Direction, GridMap, RobotPose, RobotStatus, RoverRobot


def run(*lines: str) -> list[str]:
    """Run lines through a fresh CommandInterface and collect REPORT output."""
    ci = CommandInterface()
    outputs = [ci.execute_line(line) for line in lines]
    return [out for out in outputs if out is not None]


class TestBriefExamples:
    def test_example_a(self):
        assert run("PLACE 0,0,NORTH", "MOVE", "REPORT") == ["0,1,NORTH"]

    def test_example_b(self):
        assert run("PLACE 0,0,NORTH", "LEFT", "REPORT") == ["0,0,WEST"]

    def test_example_c(self):
        assert run("PLACE 1,2,EAST", "MOVE", "MOVE", "LEFT", "MOVE", "REPORT") == ["3,3,NORTH"]


class TestBeforePlace:
    def test_commands_before_place_are_discarded(self):
        assert run("MOVE", "LEFT", "RIGHT", "REPORT", "PLACE 1,1,NORTH", "REPORT") == ["1,1,NORTH"]

    def test_report_before_place_gives_no_output(self):
        assert run("REPORT") == []

    def test_methods_return_false_before_place(self):
        ci = CommandInterface()
        assert not ci.move()
        assert not ci.left()
        assert not ci.right()
        assert ci.report() is None

    def test_invalid_place_does_not_count_as_first_place(self):
        assert run("PLACE 5,5,NORTH", "MOVE", "REPORT") == []

    def test_valid_place_after_invalid_one(self):
        assert run("PLACE 9,9,NORTH", "PLACE 2,2,SOUTH", "MOVE", "REPORT") == ["2,1,SOUTH"]


class TestPlace:
    def test_place_again_at_any_time(self):
        assert run("PLACE 0,0,NORTH", "MOVE", "PLACE 4,4,WEST", "REPORT") == ["4,4,WEST"]

    @pytest.mark.parametrize("line", ["PLACE 5,0,NORTH", "PLACE 0,5,NORTH", "PLACE -1,0,NORTH", "PLACE 0,-1,NORTH"])
    def test_invalid_place_keeps_current_pose(self, line):
        assert run("PLACE 2,2,EAST", line, "REPORT") == ["2,2,EAST"]

    def test_place_return_value(self):
        ci = CommandInterface()
        assert ci.place(0, 0, Direction.NORTH)
        assert not ci.place(5, 5, Direction.NORTH)


class TestMove:
    @pytest.mark.parametrize(
        ("place", "expected"),
        [
            ("PLACE 0,4,NORTH", "0,4,NORTH"),
            ("PLACE 4,2,EAST", "4,2,EAST"),
            ("PLACE 3,0,SOUTH", "3,0,SOUTH"),
            ("PLACE 0,1,WEST", "0,1,WEST"),
        ],
    )
    def test_move_off_each_edge_is_ignored(self, place, expected):
        assert run(place, "MOVE", "REPORT") == [expected]

    def test_valid_commands_still_work_after_blocked_move(self):
        assert run("PLACE 0,4,NORTH", "MOVE", "RIGHT", "MOVE", "MOVE", "REPORT") == ["2,4,EAST"]

    def test_move_return_value(self):
        ci = CommandInterface()
        ci.place(0, 4, Direction.NORTH)
        assert not ci.move()
        ci.right()
        assert ci.move()

    def test_full_lap_of_the_table(self):
        lines = ["PLACE 0,0,NORTH"]
        for _ in range(4):
            lines += ["MOVE"] * 10 + ["RIGHT"]
        lines.append("REPORT")
        assert run(*lines) == ["0,0,NORTH"]


class TestTurn:
    def test_four_lefts_return_to_start(self):
        assert run("PLACE 2,2,NORTH", "LEFT", "LEFT", "LEFT", "LEFT", "REPORT") == ["2,2,NORTH"]

    def test_right_then_left(self):
        assert run("PLACE 2,2,SOUTH", "RIGHT", "REPORT", "LEFT", "REPORT") == ["2,2,WEST", "2,2,SOUTH"]


class TestReport:
    def test_multiple_reports(self):
        assert run("PLACE 0,0,EAST", "REPORT", "MOVE", "REPORT") == ["0,0,EAST", "1,0,EAST"]


class TestExecute:
    def test_execute_parsed_commands(self):
        ci = CommandInterface()
        assert ci.execute(PlaceCommand(1, 1, Direction.EAST)) is None
        assert ci.execute(MoveCommand()) is None
        assert ci.execute(ReportCommand()) == "2,1,EAST"

    def test_execute_rejects_non_commands(self):
        with pytest.raises(TypeError):
            CommandInterface().execute("MOVE")

    def test_blank_and_comment_lines_do_nothing(self):
        assert run("", "# setup", "PLACE 1,1,NORTH", "   ", "REPORT") == ["1,1,NORTH"]

    def test_invalid_line_raises_and_leaves_robot_unchanged(self):
        ci = CommandInterface()
        ci.execute_line("PLACE 1,1,NORTH")
        with pytest.raises(CommandParseError):
            ci.execute_line("JUMP")
        assert ci.report() == "1,1,NORTH"


class TestRobotAndGrid:
    def test_uses_given_robot_and_grid(self):
        robot, grid = RoverRobot(), GridMap(10, 10)
        ci = CommandInterface(robot, grid)
        assert ci.robot is robot
        assert ci.grid is grid
        assert ci.place(9, 9, Direction.NORTH)
        assert robot.get_position() == RobotPose(9, 9, Direction.NORTH)

    def test_default_grid_is_5x5(self):
        grid = CommandInterface().grid
        assert (grid.width, grid.height) == (5, 5)

    def test_non_square_grid_bounds(self):
        ci = CommandInterface(grid=GridMap(width=7, height=3))
        assert ci.place(6, 2, Direction.NORTH)
        assert not ci.move()  # north edge at y=2
        ci.right()
        assert not ci.move()  # east edge at x=6
        assert not ci.place(2, 3, Direction.NORTH)  # y=3 is off a 3-row table
        assert ci.report() == "6,2,EAST"

    def test_blocked_move_leaves_robot_unchanged(self):
        ci = CommandInterface()
        ci.place(4, 4, Direction.EAST)
        assert not ci.move()
        assert ci.robot.get_position() == RobotPose(4, 4, Direction.EAST)

    def test_commands_are_not_blocked_while_animating(self):
        # MOVING/ROTATING describe the animation only; commands still apply immediately.
        ci = CommandInterface()
        ci.place(0, 0, Direction.NORTH)
        ci.robot.set_status(RobotStatus.MOVING)
        assert ci.move()
        assert ci.report() == "0,1,NORTH"


class TestLogging:
    @pytest.mark.parametrize(
        "lines, expected",
        [
            (["PLACE 0,0,NORTH", "MOVE", "REPORT"], ["PLACE 0,0,NORTH", "MOVE", "REPORT", "Output: 0,1,NORTH"]),
            (["PLACE 0,0,NORTH", "LEFT", "REPORT"], ["PLACE 0,0,NORTH", "LEFT", "REPORT", "Output: 0,0,WEST"]),
            (
                ["PLACE 1,2,EAST", "MOVE", "MOVE", "LEFT", "MOVE", "REPORT"],
                ["PLACE 1,2,EAST", "MOVE", "MOVE", "LEFT", "MOVE", "REPORT", "Output: 3,3,NORTH"],
            ),
        ],
        ids=["example_a", "example_b", "example_c"],
    )
    def test_brief_examples_are_logged(self, tmp_path, lines, expected):
        ci = CommandInterface(logger=CommandLogger(tmp_path))
        for line in lines:
            ci.execute_line(line)
        assert ci.logger.command_history == expected

    def test_logged_in_standard_form(self, tmp_path):
        ci = CommandInterface(logger=CommandLogger(tmp_path))
        ci.execute_line("  place 1, 2 ,east ")
        assert ci.logger.command_history == ["PLACE 1,2,EAST"]

    def test_report_before_place_has_no_output_line(self, tmp_path):
        ci = CommandInterface(logger=CommandLogger(tmp_path))
        ci.execute_line("REPORT")
        assert ci.logger.command_history == ["REPORT"]

    def test_no_logger_by_default(self):
        assert CommandInterface().logger is None
