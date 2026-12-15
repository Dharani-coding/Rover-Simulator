"""2D annotations drawn over a rendered frame: compass, grid numbers and a 3D hint.

Pure drawing: takes the rendered QImage and the MuJoCo scene camera, never
changes the simulation.
"""

import math
from functools import cache
from pathlib import Path

import mujoco
import numpy as np
from PyQt6.QtCore import QPointF, QRectF, Qt
from PyQt6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen

from robotics import GridMap
from simulation.scene_builder import CELL_SIZE, TABLE_MARGIN, board_top_z, cell_center

COMPASS_RADIUS = 26  # px
HINT_RADIUS = 20  # px, the round 3D-view badge
HINT_ICON_PATH = Path(__file__).resolve().parent.parent.parent / "images" / "3d-view.png"

_LABEL_COLOR = QColor(40, 40, 40)
_PANEL_COLOR = QColor(255, 255, 255, 200)
_NORTH_COLOR = QColor(200, 40, 40)


def project(scene: mujoco.MjvScene, point, width: int, height: int) -> QPointF | None:
    """Pixel position of a world point in a frame rendered from scene, or None if behind the camera."""
    left, right = scene.camera[0], scene.camera[1]  # stereo pair; identical apart from eye offset
    pos = (np.asarray(left.pos) + np.asarray(right.pos)) / 2
    forward = np.asarray(left.forward)
    up = np.asarray(left.up)
    side = np.cross(forward, up)

    v = np.asarray(point, dtype=float) - pos
    depth = v @ forward
    if depth <= left.frustum_near:
        return None
    # Point on the near plane, in camera units.
    x = (v @ side) * left.frustum_near / depth
    y = (v @ up) * left.frustum_near / depth
    bottom, top = left.frustum_bottom, left.frustum_top
    half_w = (top - bottom) / 2 * width / height
    px = (x - left.frustum_center + half_w) / (2 * half_w) * width
    py = (top - y) / (top - bottom) * height
    return QPointF(px, py)


def north_screen_angle(azimuth: float) -> float:
    """Clockwise screen angle (degrees, 0 = up) at which world NORTH (+y) appears."""
    # The camera looks along azimuth (degrees from +x), which is screen-up.
    return azimuth - 90.0


def paint_overlay(image: QImage, scene: mujoco.MjvScene, grid: GridMap, azimuth: float) -> None:
    """Draw the grid numbers, a compass and the 3D-view hint onto image."""
    painter = QPainter(image)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    try:
        _paint_grid_numbers(painter, scene, grid, image.width(), image.height())
        _paint_compass(painter, azimuth, QPointF(image.width() - COMPASS_RADIUS - 14, COMPASS_RADIUS + 14))
        _paint_hint(painter, image.height())
    finally:
        painter.end()


def _paint_grid_numbers(painter: QPainter, scene, grid: GridMap, width: int, height: int) -> None:
    """Axis numbers like a graph: x along the SOUTH edge, y along the WEST edge."""
    z = board_top_z()
    outside = CELL_SIZE / 2 + TABLE_MARGIN / 2  # from a border cell's centre into the margin
    labels = []
    for x in range(grid.width):
        cx, cy = cell_center(x, 0, grid)
        labels.append((str(x), (cx, cy - outside, z)))
    for y in range(grid.height):
        cx, cy = cell_center(0, y, grid)
        labels.append((str(y), (cx - outside, cy, z)))
    # Axis names just past the last number of each axis.
    cx, cy = cell_center(grid.width - 1, 0, grid)
    labels.append(("x", (cx + CELL_SIZE * 0.8, cy - outside, z)))
    cx, cy = cell_center(0, grid.height - 1, grid)
    labels.append(("y", (cx - outside, cy + CELL_SIZE * 0.8, z)))

    font = QFont()
    font.setPixelSize(max(11, min(18, height // 28)))
    font.setBold(True)
    painter.setFont(font)
    painter.setPen(_LABEL_COLOR)
    for text, point in labels:
        pos = project(scene, point, width, height)
        if pos is None:
            continue
        rect = QRectF(pos.x() - 20, pos.y() - 12, 40, 24)
        painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)


def _paint_compass(painter: QPainter, azimuth: float, centre: QPointF) -> None:
    r = COMPASS_RADIUS
    painter.save()
    painter.translate(centre)
    painter.setPen(QPen(QColor(120, 120, 120), 1))
    painter.setBrush(_PANEL_COLOR)
    painter.drawEllipse(QPointF(0, 0), r, r)

    painter.rotate(north_screen_angle(azimuth))
    needle = QPainterPath()
    needle.moveTo(0, -r * 0.55)
    needle.lineTo(r * 0.16, 0)
    needle.lineTo(-r * 0.16, 0)
    needle.closeSubpath()
    painter.setPen(Qt.PenStyle.NoPen)
    painter.setBrush(_NORTH_COLOR)
    painter.drawPath(needle)
    painter.rotate(180)
    painter.setBrush(QColor(150, 150, 150))
    painter.drawPath(needle)
    painter.rotate(180)

    font = QFont()
    font.setPixelSize(10)
    font.setBold(True)
    painter.setFont(font)
    for letter, angle in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
        a = math.radians(angle)
        p = QPointF(math.sin(a) * r * 0.78, -math.cos(a) * r * 0.78)
        painter.save()
        painter.translate(p)
        painter.rotate(-north_screen_angle(azimuth))  # keep letters upright
        painter.setPen(_NORTH_COLOR if letter == "N" else _LABEL_COLOR)
        painter.drawText(QRectF(-7, -7, 14, 14), Qt.AlignmentFlag.AlignCenter, letter)
        painter.restore()
    painter.restore()


@cache
def _hint_icon() -> QImage:
    """The 3D-view symbol, scaled once to fit the badge (empty if the file is missing)."""
    size = int(HINT_RADIUS * 1.3)
    icon = QImage(str(HINT_ICON_PATH))
    if icon.isNull():
        return icon
    return icon.scaled(
        size, size, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
    )


def _paint_hint(painter: QPainter, height: int) -> None:
    """Round badge with the 3D-view symbol, showing the view can be orbited and zoomed."""
    r = HINT_RADIUS
    centre = QPointF(r + 12, height - r - 12)
    painter.setPen(QPen(QColor(120, 120, 120), 1))
    painter.setBrush(_PANEL_COLOR)
    painter.drawEllipse(centre, r, r)
    icon = _hint_icon()
    if not icon.isNull():
        painter.drawImage(QPointF(centre.x() - icon.width() / 2, centre.y() - icon.height() / 2), icon)
