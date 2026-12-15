import sys
from pathlib import Path

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QIcon
from PyQt6.QtWidgets import (
    QApplication,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from command_interface import CommandInterface
from command_logger import CommandLogger
from robotics import Direction, GridMap, RobotStatus, RoverRobot
from simulation import MotionController, MujocoSimulation, RoverDrive
from simulation.simulation_view import SimulationView

APP_NAME = "RoverSim"
APP_ICON_PATH = Path(__file__).resolve().parent.parent / "images" / "RoverSim_icon.jpeg"
GRID_SIZE = 5
PHYSICS_FRAME_MS = 16  # physics tick (about 60 per second)

STYLESHEET = """
QWidget { background: #fafafa; color: #111; font-size: 14px; }
QLabel#sectionTitle { font-size: 17px; font-weight: 600; }
QLabel#fieldLabel { color: #333; }
QLabel#statusText { color: #444; }
QLabel#badge {
    background: #dcf5e3; color: #1a7f3c; font-weight: 600;
    border-radius: 9px; padding: 2px 10px; min-height: 16px;
}
QLabel#badge[placed="false"] { background: #ececec; color: #666; }
QLabel#feedback { color: #555; }
QLabel#feedback[warning="true"] { color: #b45309; }
QLabel#logStatus { color: #1a7f3c; }
QFrame#simulatorView {
    background: #ffffff; border: 1px solid #e2e2e2; border-radius: 12px;
}
QFrame#separator { background: #e6e6e6; max-height: 1px; min-height: 1px; }
QComboBox {
    background: #fff;
}
QPushButton {
    background: #2563eb; color: #fff; border: 1px solid #2563eb; border-radius: 20px;
    padding: 8px; min-height: 22px; font-weight: 600; max-width: 120px; 
}
QPushButton:hover { border-color: #60a5fa; }
QPushButton:pressed { background: #60a5fa; border-color: #60a5fa; }
QPushButton:disabled { background: #cbd5e1; border-color: #cbd5e1; color: #f8fafc; }
"""


def section_title(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("sectionTitle")
    return label


def separator() -> QFrame:
    line = QFrame()
    line.setObjectName("separator")
    return line


def set_style_property(widget: QWidget, name: str, value: str) -> None:
    """Set a property used by the stylesheet and re-apply the style."""
    widget.setProperty(name, value)
    widget.style().unpolish(widget)
    widget.style().polish(widget)


class MainWindow(QMainWindow):
    """Control panel and 3D view. All commands go through CommandInterface."""

    def __init__(
        self,
        command_interface: CommandInterface | None = None,
        simulation: MujocoSimulation | None = None,
    ) -> None:
        super().__init__()
        self.commands = command_interface or CommandInterface(
            RoverRobot(), GridMap(GRID_SIZE, GRID_SIZE), CommandLogger()
        )
        grid = self.commands.grid  # single source of truth for the table size
        self.simulation = simulation or MujocoSimulation(grid)
        self.drive = RoverDrive(self.simulation)  # the simulated robot's wheels and sensors
        # Drives the simulated robot to each new logical pose with its wheels.
        self.motion = MotionController(self.drive, self.commands.robot, grid)
        # Simulation loop: each tick steers the wheels, then runs the physics.
        self._physics_timer = QTimer(self)
        self._physics_timer.setInterval(PHYSICS_FRAME_MS)
        self._physics_timer.timeout.connect(self._on_physics_tick)
        self.setWindowTitle(APP_NAME)
        self.resize(1500, 720)

        root = QWidget()
        root_layout = QHBoxLayout(root)
        root_layout.setContentsMargins(14, 14, 14, 14)
        root_layout.setSpacing(20)

        # Left column: simulator view (2/3 of the width)
        sim_layout = QVBoxLayout()
        sim_layout.setSpacing(16)
        sim_layout.addWidget(section_title("Simulator View"))
        view_frame = QFrame()
        view_frame.setObjectName("simulatorView")
        view_layout = QVBoxLayout(view_frame)
        view_layout.setContentsMargins(8, 8, 8, 8)
        self.simulation_view = SimulationView(self.simulation)
        view_layout.addWidget(self.simulation_view)
        sim_layout.addWidget(view_frame, stretch=1)
        root_layout.addLayout(sim_layout, stretch=2)

        # Right column: controls (1/3 of the width)
        layout = QVBoxLayout()
        layout.setSpacing(16)
        root_layout.addLayout(layout, stretch=1)

        # --- Movement controls ---
        layout.addWidget(section_title("Movement controls"))
        controls = QGridLayout()
        controls.setHorizontalSpacing(12)
        controls.setVerticalSpacing(10)
        self.move_button = QPushButton("↑  MOVE")
        self.left_button = QPushButton("LEFT")
        self.right_button = QPushButton("RIGHT")
        controls.addWidget(self.move_button, 0, 1)
        controls.addWidget(self.left_button, 1, 0)
        controls.addWidget(self.right_button, 1, 2)
        for col in range(3):
            controls.setColumnStretch(col, 1)
        layout.addLayout(controls)

        layout.addWidget(separator())

        # --- Robot placement ---
        layout.addWidget(section_title("Robot placement"))
        placement = QGridLayout()
        placement.setHorizontalSpacing(12)
        self.x_combo = QComboBox()
        self.x_combo.addItems([str(i) for i in range(grid.width)])
        self.y_combo = QComboBox()
        self.y_combo.addItems([str(i) for i in range(grid.height)])
        self.facing_combo = QComboBox()
        for direction in Direction:
            self.facing_combo.addItem(direction.name, direction)
        for col, (text, combo) in enumerate(
            [("X coordinate", self.x_combo), ("Y coordinate", self.y_combo), ("Facing", self.facing_combo)]
        ):
            label = QLabel(text)
            label.setObjectName("fieldLabel")
            placement.addWidget(label, 0, col)
            placement.addWidget(combo, 1, col)
        layout.addLayout(placement)

        self.place_button = QPushButton("PLACE ROBOT")
        layout.addWidget(self.place_button)

        layout.addWidget(separator())

        # --- Robot status ---
        status_header = QHBoxLayout()
        status_header.addWidget(section_title("Robot Status Report"))
        status_header.addStretch()
        self.status_badge = QLabel()
        self.status_badge.setObjectName("badge")
        status_header.addWidget(self.status_badge, alignment=Qt.AlignmentFlag.AlignVCenter)
        self.report_button = QPushButton("REPORT")
        layout.addLayout(status_header)
        layout.addWidget(self.report_button)

        self.status_text = QLabel("Output: -")
        self.status_text.setObjectName("statusText")
        layout.addWidget(self.status_text)

        self.feedback = QLabel()
        self.feedback.setObjectName("feedback")
        self.feedback.setWordWrap(True)
        layout.addWidget(self.feedback)
        layout.addStretch()  # keep controls pinned to the top

        # --- Command log (bottom of the column) ---
        self.save_log_button = QPushButton("SAVE LOG")
        self.save_log_button.setEnabled(self.commands.logger is not None)
        layout.addWidget(self.save_log_button)
        self.log_status = QLabel()
        self.log_status.setObjectName("logStatus")
        self.log_status.setWordWrap(True)
        layout.addWidget(self.log_status)

        self.setCentralWidget(root)

        self.place_button.clicked.connect(self.on_place)
        self.move_button.clicked.connect(self.on_move)
        self.left_button.clicked.connect(self.on_left)
        self.right_button.clicked.connect(self.on_right)
        self.report_button.clicked.connect(self.on_report)
        self.save_log_button.clicked.connect(self.on_save_log)

        self._show_feedback("Choose a position and facing, then press PLACE ROBOT.")
        self._refresh()

    # --- command handlers -----------------------------------------------------
    def on_place(self) -> None:
        x = int(self.x_combo.currentText())
        y = int(self.y_combo.currentText())
        facing: Direction = self.facing_combo.currentData()
        if self.commands.place(x, y, facing):
            self.motion.jump_to(self.commands.robot.get_position())
            self._show_feedback(f"Placed at {x},{y} facing {facing.name}.")
        else:
            self._show_feedback(f"Cannot place at {x},{y}: off the table.", warning=True)
        self._refresh()

    def on_move(self) -> None:
        if self.commands.move():
            self.motion.go_to(self.commands.robot.get_position())
            self._show_feedback("Moved one cell forward.")
        else:
            self._show_feedback("Move blocked: the robot would fall off the table.", warning=True)
        self._refresh()

    def on_left(self) -> None:
        if self.commands.left():
            self.motion.go_to(self.commands.robot.get_position())
        self._show_feedback("Turned left.")
        self._refresh()

    def on_right(self) -> None:
        if self.commands.right():
            self.motion.go_to(self.commands.robot.get_position())
        self._show_feedback("Turned right.")
        self._refresh()

    def on_report(self) -> None:
        report = self.commands.report()
        self.status_text.setText(f"Output: {report}" if report else "Output: robot not placed")

    def on_save_log(self) -> None:
        path = self.commands.logger.save_log()
        self.log_status.setText(f"Log saved at {path.resolve()}")

    # --- view updates -----------------------------------------------------------
    def _refresh(self) -> None:
        """Sync robot visibility, badge and button states with the robot.

        The robot's pose in the 3D view is driven by self.motion.
        """
        placed = self.commands.robot.get_position() is not None
        if placed != self.simulation.robot_visible:
            self.simulation.set_robot_visible(placed)
        if placed and not self._physics_timer.isActive():
            self._physics_timer.start()  # run the physics once there is a robot to move
        self._update_badge()

        for button in (self.move_button, self.left_button, self.right_button, self.report_button):
            button.setEnabled(placed)
            button.setToolTip("" if placed else "Place the robot first")

    def _on_physics_tick(self) -> None:
        dt = PHYSICS_FRAME_MS / 1000
        self.motion.update(dt)
        self.simulation.advance(dt)
        self._update_badge()

    def _update_badge(self) -> None:
        status = self.commands.robot.status
        text = {
            RobotStatus.UNPLACED: "Not placed",
            RobotStatus.MOVING: "Moving",
            RobotStatus.ROTATING: "Turning",
        }.get(status, "Placed")
        if self.status_badge.text() == text:
            return
        self.status_badge.setText(text)
        set_style_property(self.status_badge, "placed", "false" if status is RobotStatus.UNPLACED else "true")

    def _show_feedback(self, message: str, warning: bool = False) -> None:
        self.feedback.setText(message)
        set_style_property(self.feedback, "warning", "true" if warning else "false")


def main() -> None:
    if sys.platform == "win32":
        # Give the app its own taskbar identity so Windows shows the RoverSim
        # icon instead of the Python interpreter's icon.
        import ctypes

        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_NAME)

    app = QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationDisplayName(APP_NAME)
    app.setWindowIcon(QIcon(str(APP_ICON_PATH)))
    app.setStyleSheet(STYLESHEET)
    commands = CommandInterface(RoverRobot(), GridMap(GRID_SIZE, GRID_SIZE), CommandLogger())
    simulation = MujocoSimulation(commands.grid)  # one shared simulation
    window = MainWindow(commands, simulation)
    window.showMaximized()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
