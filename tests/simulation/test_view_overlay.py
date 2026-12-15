import os

import mujoco
import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtGui import QImage  # noqa: E402
from PyQt6.QtWidgets import QApplication  # noqa: E402

from robotics import GridMap  # noqa: E402
from simulation import MujocoSimulation  # noqa: E402
from simulation.scene_builder import board_top_z, cell_center  # noqa: E402
from simulation.view_overlay import north_screen_angle, paint_overlay, project  # noqa: E402

WIDTH, HEIGHT = 320, 240


@pytest.fixture(scope="module")
def qapp():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def renderer():
    sim = MujocoSimulation(GridMap(5, 5))
    r = mujoco.Renderer(sim.model, height=HEIGHT, width=WIDTH)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = (0.0, 0.0, board_top_z())
    camera.distance = 2.0
    camera.azimuth = 90.0  # NORTH up
    camera.elevation = -60.0
    r.update_scene(sim.data, camera=camera)
    yield sim, r
    r.close()


def test_look_at_point_projects_to_the_centre(renderer):
    _, r = renderer
    p = project(r.scene, (0.0, 0.0, board_top_z()), WIDTH, HEIGHT)
    assert p.x() == pytest.approx(WIDTH / 2, abs=1)
    assert p.y() == pytest.approx(HEIGHT / 2, abs=1)


def test_east_is_right_and_north_is_up(renderer):
    sim, r = renderer
    z = board_top_z()
    sw = project(r.scene, (*cell_center(0, 0, sim.grid), z), WIDTH, HEIGHT)
    se = project(r.scene, (*cell_center(4, 0, sim.grid), z), WIDTH, HEIGHT)
    nw = project(r.scene, (*cell_center(0, 4, sim.grid), z), WIDTH, HEIGHT)
    assert se.x() > sw.x()
    assert nw.y() < sw.y()


def test_point_behind_the_camera_is_not_projected(renderer):
    _, r = renderer
    assert project(r.scene, (0.0, -10.0, 10.0), WIDTH, HEIGHT) is None


@pytest.mark.parametrize("azimuth, angle", [(90, 0), (0, -90), (180, 90)])
def test_compass_north_follows_the_camera(azimuth, angle):
    assert north_screen_angle(azimuth) == angle


def test_overlay_draws_on_the_image(qapp, renderer):
    sim, r = renderer
    image = QImage(WIDTH, HEIGHT, QImage.Format.Format_RGB888)
    image.fill(0)
    paint_overlay(image, r.scene, sim.grid, 90.0)
    assert any(image.pixel(x, y) != image.pixel(0, 0) for x in range(WIDTH) for y in range(0, HEIGHT, 4))
