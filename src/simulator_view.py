"""Interactive 3D MuJoCo view of the table, shown inside a Qt widget."""

import math
from pathlib import Path
from string import Template

import mujoco
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QImage, QPixmap
from PyQt6.QtWidgets import QLabel, QSizePolicy

CELL_SIZE = 0.2  # metres per grid square
TABLE_MARGIN = 0.1  # wooden border around the grid
TABLE_HEIGHT = 0.75
LINE_WIDTH = 0.004
CAMERA_FOVY = 45  # degrees
MAX_RENDER_PX = 2048
TABLE_XML_PATH = Path(__file__).parent / "assets" / "table.xml"


def build_table_xml(grid_size: int) -> str:
    """MJCF for a table whose top is a grid_size x grid_size board.

    Cell (0, 0) is the south-west corner; +x is EAST, +y is NORTH.
    """
    board = grid_size * CELL_SIZE
    half = board / 2
    top_half = half + TABLE_MARGIN
    top_z = TABLE_HEIGHT
    line_z = top_z + 0.001

    lines = []
    for i in range(grid_size + 1):
        offset = -half + i * CELL_SIZE
        lines.append(
            f'<geom type="box" pos="{offset} 0 {line_z}" size="{LINE_WIDTH} {half + LINE_WIDTH} 0.001" material="line"/>'
        )
        lines.append(
            f'<geom type="box" pos="0 {offset} {line_z}" size="{half + LINE_WIDTH} {LINE_WIDTH} 0.001" material="line"/>'
        )

    # Camera far enough above the table for the whole top to fit in view.
    cam_z = top_z + 1.1 * top_half / math.tan(math.radians(CAMERA_FOVY / 2))

    template = Template(TABLE_XML_PATH.read_text(encoding="utf-8"))
    return template.substitute(
        max_render_px=MAX_RENDER_PX,
        light_z=cam_z + 1,
        table_top_z=top_z - 0.02,
        table_half=top_half,
        board_z=top_z,
        board_half=half,
        grid_lines="\n      ".join(lines),
        leg_offset=top_half - 0.05,
        leg_z=(top_z - 0.04) / 2,
        leg_half_height=(top_z - 0.04) / 2,
        camera_z=cam_z,
        camera_fovy=CAMERA_FOVY,
    )


class MujocoSimulatorView(QLabel):
    """Interactive 3D MuJoCo view of the table.

    Mouse controls:
      left drag          orbit (shift: rotate around the vertical axis)
      right drag         pan (shift: pan horizontally)
      middle drag/wheel  zoom
      double-click       reset to the top-down aerial view
    """

    def __init__(self, grid_size: int, parent=None) -> None:
        super().__init__(parent)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.setStyleSheet("background: transparent; border: none;")
        self.setMouseTracking(False)
        self.setCursor(Qt.CursorShape.OpenHandCursor)

        self.model = mujoco.MjModel.from_xml_string(build_table_xml(grid_size))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self._renderer: mujoco.Renderer | None = None
        self._renderer_shape = (0, 0)

        self._last_mouse_pos = None

        # Coalesce render requests (mouse moves, resizes) to at most ~60 fps.
        self._render_timer = QTimer(self, singleShot=True, interval=16)
        self._render_timer.timeout.connect(self.render_scene)

        self.camera = mujoco.MjvCamera()
        self.reset_camera()

    # --- camera -----------------------------------------------------------
    def reset_camera(self) -> None:
        """Free camera matching the XML's top-down 'aerial' camera, NORTH up."""
        aerial = self.model.camera("aerial")
        board_z = self.model.geom("board").pos[2]
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:] = (0.0, 0.0, board_z)
        self.camera.distance = float(aerial.pos[2] - board_z)
        self.camera.azimuth = 90.0  # screen-up points along +y (NORTH)
        self.camera.elevation = -89.9  # straight down (exactly -90 is degenerate)
        self.request_render()

    def request_render(self) -> None:
        if not self._render_timer.isActive():
            self._render_timer.start()

    # --- Qt events ----------------------------------------------------------
    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self.request_render()

    def mousePressEvent(self, event) -> None:
        self._last_mouse_pos = event.position()
        self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseReleaseEvent(self, event) -> None:
        self._last_mouse_pos = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def mouseDoubleClickEvent(self, event) -> None:
        self.reset_camera()

    def mouseMoveEvent(self, event) -> None:
        if self._last_mouse_pos is None:
            return
        pos = event.position()
        dx = pos.x() - self._last_mouse_pos.x()
        dy = pos.y() - self._last_mouse_pos.y()
        self._last_mouse_pos = pos

        buttons = event.buttons()
        shift = bool(event.modifiers() & Qt.KeyboardModifier.ShiftModifier)
        action = mujoco.mjtMouse
        if buttons & Qt.MouseButton.LeftButton:
            act = action.mjMOUSE_ROTATE_H if shift else action.mjMOUSE_ROTATE_V
        elif buttons & Qt.MouseButton.RightButton:
            act = action.mjMOUSE_MOVE_H if shift else action.mjMOUSE_MOVE_V
        elif buttons & Qt.MouseButton.MiddleButton:
            act = action.mjMOUSE_ZOOM
        else:
            return

        height = max(self.height(), 1)
        mujoco.mjv_moveCamera(self.model, act, dx / height, dy / height, self.camera)
        self.request_render()

    def wheelEvent(self, event) -> None:
        steps = event.angleDelta().y() / 120
        mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * steps, self.camera)
        self.request_render()

    # --- rendering ------------------------------------------------------------
    def render_scene(self) -> None:
        width = min(self.width(), MAX_RENDER_PX)
        height = min(self.height(), MAX_RENDER_PX)
        if width < 16 or height < 16:
            return
        if self._renderer is None or self._renderer_shape != (width, height):
            if self._renderer is not None:
                self._renderer.close()
            self._renderer = mujoco.Renderer(self.model, height=height, width=width)
            self._renderer_shape = (width, height)

        self._renderer.update_scene(self.data, camera=self.camera)
        pixels = self._renderer.render()  # (H, W, 3) uint8
        image = QImage(pixels.data, width, height, 3 * width, QImage.Format.Format_RGB888).copy()
        self.setPixmap(QPixmap.fromImage(image))

    def closeEvent(self, event) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        super().closeEvent(event)
