import io
import subprocess
import sys
from pathlib import Path

import pytest

from cli import main, run_commands

DATA_DIR = Path(__file__).parent / "data"
CASES = sorted(DATA_DIR.glob("*.txt"))


def test_data_files_found():
    assert len(CASES) >= 3, f"no test data in {DATA_DIR}"


@pytest.mark.system
@pytest.mark.parametrize("commands_file", CASES, ids=[p.stem for p in CASES])
def test_data_file(commands_file, capsys):
    """Each tests/data/NAME.txt must print exactly tests/data/NAME.expected."""
    expected = commands_file.with_suffix(".expected").read_text(encoding="utf-8")
    assert main([str(commands_file)]) == 0
    assert capsys.readouterr().out == expected


class TestRunCommands:
    def run(self, text: str) -> tuple[str, str, int]:
        out, err = io.StringIO(), io.StringIO()
        invalid = run_commands(text.splitlines(keepends=True), out, err)
        return out.getvalue(), err.getvalue(), invalid

    def test_prints_reports_only(self):
        out, err, invalid = self.run("PLACE 0,0,NORTH\nMOVE\nREPORT\n")
        assert (out, err, invalid) == ("0,1,NORTH\n", "", 0)

    def test_invalid_lines_warn_with_line_number_and_continue(self):
        out, err, invalid = self.run("PLACE 0,0,NORTH\nJUMP\nMOVE\nPLACE 1,2,UP\nREPORT\n")
        assert out == "0,1,NORTH\n"
        assert invalid == 2
        assert "line 2:" in err and "JUMP" in err
        assert "line 4:" in err and "UP" in err

    def test_ignored_moves_are_silent(self):
        # Moves off the table are valid commands that the rules ignore, not errors.
        out, err, invalid = self.run("MOVE\nPLACE 0,4,NORTH\nMOVE\nREPORT\n")
        assert (out, err, invalid) == ("0,4,NORTH\n", "", 0)

    def test_empty_input(self):
        assert self.run("") == ("", "", 0)


class TestMain:
    def test_missing_file_is_an_error(self, tmp_path, capsys):
        with pytest.raises(SystemExit) as exit_info:
            main([str(tmp_path / "missing.txt")])
        assert exit_info.value.code == 2
        assert "missing.txt" in capsys.readouterr().err

    def test_reads_stdin_when_no_file_given(self, monkeypatch, capsys):
        monkeypatch.setattr(sys, "stdin", io.StringIO("PLACE 1,1,EAST\nMOVE\nREPORT\n"))
        assert main([]) == 0
        assert capsys.readouterr().out == "2,1,EAST\n"

    def test_dash_means_stdin(self, monkeypatch, capsys):
        monkeypatch.setattr(sys, "stdin", io.StringIO("PLACE 3,3,SOUTH\nREPORT\n"))
        assert main(["-"]) == 0
        assert capsys.readouterr().out == "3,3,SOUTH\n"


@pytest.mark.system
def test_runs_as_a_program_with_piped_input():
    """End to end: a real process reading commands from a pipe."""
    result = subprocess.run(
        [sys.executable, "-m", "cli"],
        input="PLACE 1,2,EAST\nMOVE\nMOVE\nLEFT\nMOVE\nREPORT\n",
        capture_output=True,
        text=True,
        check=True,
        cwd=Path(__file__).parent.parent / "src",
    )
    assert result.stdout == "3,3,NORTH\n"
    assert result.stderr == ""
