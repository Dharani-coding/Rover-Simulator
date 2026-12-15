"""Interactive 3D MuJoCo view of the table, shown inside a Qt widget."""

import math
from pathlib import Path
from string import Template

import mujoco
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QImage, QPixmap
from PyQt6.QtWidgets import QLabel, QSizePolicy

from robotics import GridMap

CELL_SIZE = 0.2  # metres per grid square
TABLE_MARGIN = 0.1  # wooden border around the grid
TABLE_HEIGHT = 0.75
LINE_WIDTH = 0.004
CAMERA_FOVY = 45  # degrees
MAX_RENDER_PX = 2048
ROBOT_SIZE = CELL_SIZE / 2  # robot footprint (length and width, wheels included)
WHEEL_RADIUS = ROBOT_SIZE * 0.18
WHEEL_HALF_WIDTH = ROBOT_SIZE * 0.07
# Yaw (degrees, about +z) for each facing; the robot's front is its local +x.
ROBOT_GEOM_GROUP = 1  # MuJoCo geom group of the robot's parts in table.xml
FACING_YAW = {"EAST": 0, "NORTH": 90, "WEST": 180, "SOUTH": 270}
TABLE_XML_PATH = Path(__file__).parent / "assets" / "table.xml"


def cell_center(x: int, y: int, grid: GridMap) -> tuple[float, float]:
    """World (x, y) in metres of the centre of grid cell (x, y).

    The board is centred on the world origin, so cell (0, 0) (SOUTH WEST) is at
    negative x and y; +x is EAST and +y is NORTH.
    """
    half_x = grid.width * CELL_SIZE / 2
    half_y = grid.height * CELL_SIZE / 2
    return -half_x + (x + 0.5) * CELL_SIZE, -half_y + (y + 0.5) * CELL_SIZE


def yaw_quat(degrees: float) -> tuple[float, float, float, float]:
    """MuJoCo (w, x, y, z) quaternion for a rotation about +z."""
    a = math.radians(degrees) / 2
    return math.cos(a), 0.0, 0.0, math.sin(a)


def build_table_xml(grid: GridMap) -> str:
    """MJCF for a table whose top is a grid.width x grid.height board.

    Cell (0, 0) is the south-west corner; +x is EAST, +y is NORTH.
    """
    half_x = grid.width * CELL_SIZE / 2
    half_y = grid.height * CELL_SIZE / 2
    top_half_x = half_x + TABLE_MARGIN
    top_half_y = half_y + TABLE_MARGIN
    top_z = TABLE_HEIGHT
    line_z = top_z + 0.001

    lines = []
    for i in range(grid.width + 1):  # north-south lines between columns
        x = -half_x + i * CELL_SIZE
        lines.append(
            f'<geom type="box" pos="{x} 0 {line_z}" size="{LINE_WIDTH} {half_y + LINE_WIDTH} 0.001" material="line"/>'
        )
    for j in range(grid.height + 1):  # east-west lines between rows
        y = -half_y + j * CELL_SIZE
        lines.append(
            f'<geom type="box" pos="0 {y} {line_z}" size="{half_x + LINE_WIDTH} {LINE_WIDTH} 0.001" material="line"/>'
        )

    # Camera far enough above the table for the whole top to fit in view.
    cam_z = top_z + 1.1 * max(top_half_x, top_half_y) / math.tan(math.radians(CAMERA_FOVY / 2))

    r = ROBOT_SIZE / 2
    chassis_hx = r
    chassis_hy = r - 2 * WHEEL_HALF_WIDTH
    chassis_hz = ROBOT_SIZE * 0.18
    chassis_z = WHEEL_RADIUS + chassis_hz * 0.6
    robot_x, robot_y = cell_center(0, 0, grid)

    template = Template(TABLE_XML_PATH.read_text(encoding="utf-8"))
    return template.substitute(
        max_render_px=MAX_RENDER_PX,
        light_z=cam_z + 1,
        table_top_z=top_z - 0.02,
        table_half_x=top_half_x,
        table_half_y=top_half_y,
        board_z=top_z,
        board_half_x=half_x,
        board_half_y=half_y,
        grid_lines="\n      ".join(lines),
        leg_offset_x=top_half_x - 0.05,
        leg_offset_y=top_half_y - 0.05,
        leg_z=(top_z - 0.04) / 2,
        leg_half_height=(top_z - 0.04) / 2,
        robot_x=robot_x,
        robot_y=robot_y,
        robot_z=top_z + 0.0005,
        robot_quat=" ".join(str(v) for v in yaw_quat(FACING_YAW["NORTH"])),
        chassis_z=chassis_z,
        chassis_hx=chassis_hx,
        chassis_hy=chassis_hy,
        chassis_hz=chassis_hz,
        marker_x=chassis_hx * 0.6,
        marker_z=chassis_z + chassis_hz,
        marker_hx=chassis_hx * 0.3,
        marker_hy=chassis_hy * 0.5,
        wheel_x=r - WHEEL_RADIUS,
        wheel_y=chassis_hy + WHEEL_HALF_WIDTH,
        wheel_r=WHEEL_RADIUS,
        wheel_hw=WHEEL_HALF_WIDTH,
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

    def __init__(self, grid: GridMap, parent=None) -> None:
        super().__init__(parent)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.setStyleSheet("background: transparent; border: none;")
        self.setMouseTracking(False)
        self.setCursor(Qt.CursorShape.OpenHandCursor)

        self.grid = grid
        self.model = mujoco.MjModel.from_xml_string(build_table_xml(grid))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self._renderer: mujoco.Renderer | None = None
        self._renderer_shape = (0, 0)

        self._last_mouse_pos = None

        # Coalesce render requests (mouse moves, resizes) to at most ~60 fps.
        self._render_timer = QTimer(self, singleShot=True, interval=16)
        self._render_timer.timeout.connect(self.render_scene)

        # The robot's geoms are in group 1 (see table.xml); hidden until placed.
        self._scene_option = mujoco.MjvOption()
        self._scene_option.geomgroup[ROBOT_GEOM_GROUP] = 0

        self.camera = mujoco.MjvCamera()
        self.reset_camera()

    # --- robot ------------------------------------------------------------
    def set_robot_pose(self, x: int, y: int, facing: str) -> None:
        """Move the robot to grid cell (x, y) facing NORTH/EAST/SOUTH/WEST."""
        mocap_id = self.model.body("robot").mocapid[0]
        wx, wy = cell_center(x, y, self.grid)
        self.data.mocap_pos[mocap_id][:2] = (wx, wy)
        self.data.mocap_quat[mocap_id] = yaw_quat(FACING_YAW[facing])
        mujoco.mj_forward(self.model, self.data)
        self.request_render()

    @property
    def robot_visible(self) -> bool:
        return bool(self._scene_option.geomgroup[ROBOT_GEOM_GROUP])

    def set_robot_visible(self, visible: bool) -> None:
        """Show or hide the robot (hidden until it is first placed)."""
        self._scene_option.geomgroup[ROBOT_GEOM_GROUP] = int(visible)
        self.request_render()

    # --- camera -----------------------------------------------------------
    def reset_camera(self) -> None:
        """Free camera matching the XML's top-down 'aerial' camera, NORTH up."""
        aerial = self.model.camera("aerial")
        board_z = self.model.geom("board").pos[2]
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:] = (0.0, 0.0, board_z)
        self.camera.distance = float(aerial.pos[2] - board_z) + 0.3
        self.camera.azimuth = 90.0  # screen-up points along +y (NORTH)
        self.camera.elevation = -60.0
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

        self._renderer.update_scene(self.data, camera=self.camera, scene_option=self._scene_option)
        pixels = self._renderer.render()  # (H, W, 3) uint8
        image = QImage(pixels.data, width, height, 3 * width, QImage.Format.Format_RGB888).copy()
        self.setPixmap(QPixmap.fromImage(image))

    def closeEvent(self, event) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        super().closeEvent(event)
