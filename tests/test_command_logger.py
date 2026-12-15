"""CommandLogger: the command history and saving it to a log file."""

from command_logger import CommandLogger


def test_history_keeps_commands_in_order(tmp_path):
    logger = CommandLogger(tmp_path)
    logger.log_command("PLACE 0,0,NORTH")
    logger.log_command("MOVE")
    assert logger.command_history == ["PLACE 0,0,NORTH", "MOVE"]


def test_save_log_creates_folder_and_file(tmp_path):
    logger = CommandLogger(tmp_path / "log")
    logger.log_command("MOVE")
    path = logger.save_log()
    assert path.parent == tmp_path / "log"
    assert path.name.startswith("RoverSim_log_") and path.suffix == ".txt"
    assert path.read_text(encoding="utf-8") == "MOVE\n"


def test_default_folder_is_log():
    assert str(CommandLogger().log_dir) == "log"
