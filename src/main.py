import sys
from pathlib import Path

from PyQt6.QtCore import Qt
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

from simulator_view import MujocoSimulatorView

APP_NAME = "RoverSim"
APP_ICON_PATH = Path(__file__).resolve().parent.parent / "images" / "RoverSim_icon.jpeg"
GRID_SIZE = 5
DIRECTIONS = ["NORTH", "EAST", "SOUTH", "WEST"]

STYLESHEET = """
QWidget { background: #fafafa; color: #111; font-size: 14px; }
QLabel#sectionTitle { font-size: 17px; font-weight: 600; }
QLabel#fieldLabel { color: #333; }
QLabel#statusText { color: #444; }
QLabel#badge {
    background: #dcf5e3; color: #1a7f3c; font-weight: 600;
    border-radius: 9px; padding: 2px 10px; min-height: 16px;
}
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
"""


def section_title(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("sectionTitle")
    return label


def separator() -> QFrame:
    line = QFrame()
    line.setObjectName("separator")
    return line


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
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
        self.simulator_view = QFrame()
        self.simulator_view.setObjectName("simulatorView")
        view_layout = QVBoxLayout(self.simulator_view)
        view_layout.setContentsMargins(8, 8, 8, 8)
        self.mujoco_view = MujocoSimulatorView(GRID_SIZE)
        view_layout.addWidget(self.mujoco_view)
        sim_layout.addWidget(self.simulator_view, stretch=1)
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
        self.x_combo.addItems([str(i) for i in range(GRID_SIZE)])
        self.y_combo = QComboBox()
        self.y_combo.addItems([str(i) for i in range(GRID_SIZE)])
        self.facing_combo = QComboBox()
        self.facing_combo.addItems(DIRECTIONS)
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
        self.report_button = QPushButton("REPORT")
        layout.addLayout(status_header)
        layout.addWidget(self.report_button)

        self.status_text = QLabel("Output: 3,3,NORTH")
        self.status_text.setObjectName("statusText")
        layout.addWidget(self.status_text)
        layout.addStretch()  # keep controls pinned to the top

        self.setCentralWidget(root)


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
    window = MainWindow()
    window.showMaximized()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
