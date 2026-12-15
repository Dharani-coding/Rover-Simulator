"""Qt widget that renders a MujocoSimulation with an interactive 3D camera."""

import mujoco
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QImage, QPixmap
from PyQt6.QtWidgets import QLabel, QSizePolicy

from simulation.mujoco_simulation import MujocoSimulation
from simulation.scene_builder import MAX_RENDER_PX, ROBOT_GEOM_GROUP
from simulation.view_overlay import paint_overlay


class SimulationView(QLabel):
    """Interactive 3D view of a MujocoSimulation.

    Only renders: it never changes the simulation. It redraws whenever the
    simulation reports a change, or the camera or widget size changes.

    Mouse controls:
      left drag          orbit (shift: rotate around the vertical axis)
      right drag         pan (shift: pan horizontally)
      middle drag/wheel  zoom
      double-click       reset the camera
    """

    def __init__(self, simulation: MujocoSimulation, parent=None) -> None:
        super().__init__(parent)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.setStyleSheet("background: transparent; border: none;")
        self.setCursor(Qt.CursorShape.OpenHandCursor)

        self._simulation = simulation
        self._renderer: mujoco.Renderer | None = None
        self._renderer_shape = (0, 0)
        self._scene_option = mujoco.MjvOption()
        self._last_mouse_pos = None

        # Coalesce render requests (mouse moves, resizes, changes) to at most ~60 fps.
        self._render_timer = QTimer(self, singleShot=True, interval=16)
        self._render_timer.timeout.connect(self.render_frame)

        self.camera = mujoco.MjvCamera()
        self.reset_camera()
        simulation.subscribe(self.request_render)

    @property
    def simulation(self) -> MujocoSimulation:
        return self._simulation

    # --- camera -----------------------------------------------------------
    def reset_camera(self) -> None:
        """Angled view of the whole table, NORTH at the top of the screen."""
        model = self._simulation.model
        board_z = model.geom("board").pos[2]
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:] = (0.0, 0.0, board_z)
        self.camera.distance = float(model.camera("aerial").pos[2] - board_z) + 0.3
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
        mujoco.mjv_moveCamera(self._simulation.model, act, dx / height, dy / height, self.camera)
        self.request_render()

    def wheelEvent(self, event) -> None:
        steps = event.angleDelta().y() / 120
        mujoco.mjv_moveCamera(self._simulation.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, -0.05 * steps, self.camera)
        self.request_render()

    # --- rendering ------------------------------------------------------------
    def render_frame(self) -> None:
        width = min(self.width(), MAX_RENDER_PX)
        height = min(self.height(), MAX_RENDER_PX)
        if width < 16 or height < 16:
            return
        if self._renderer is None or self._renderer_shape != (width, height):
            if self._renderer is not None:
                self._renderer.close()
            self._renderer = mujoco.Renderer(self._simulation.model, height=height, width=width)
            self._renderer_shape = (width, height)

        self._scene_option.geomgroup[ROBOT_GEOM_GROUP] = int(self._simulation.robot_visible)
        self._renderer.update_scene(self._simulation.data, camera=self.camera, scene_option=self._scene_option)
        pixels = self._renderer.render()  # (H, W, 3) uint8
        image = QImage(pixels.data, width, height, 3 * width, QImage.Format.Format_RGB888).copy()
        paint_overlay(image, self._renderer.scene, self._simulation.grid, self.camera.azimuth)
        self.setPixmap(QPixmap.fromImage(image))

    def closeEvent(self, event) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        super().closeEvent(event)
