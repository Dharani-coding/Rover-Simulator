"""Keeps a history of the commands run and saves it to log/RoverSim_log_<date>_<time>.txt.

The log reads like the brief's examples:

    PLACE 0,0,NORTH
    MOVE
    REPORT
    Output: 0,1,NORTH
"""

from datetime import datetime
from pathlib import Path


class CommandLogger:
    def __init__(self, log_dir: Path | str = "log") -> None:
        self.log_dir = Path(log_dir)
        self.command_history: list[str] = []

    def log_command(self, command: str) -> None:
        self.command_history.append(command)

    def save_log(self) -> Path:
        """Write the history to a new file in log_dir (created if needed); returns its path."""
        self.log_dir.mkdir(parents=True, exist_ok=True)
        path = self.log_dir / f"RoverSim_log_{datetime.now():%Y-%m-%d_%H-%M-%S}.txt"
        path.write_text("".join(line + "\n" for line in self.command_history), encoding="utf-8")
        return path
