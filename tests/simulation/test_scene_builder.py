"""scene_builder: the MJCF scene built from a GridMap (no simulation state)."""

import mujoco
import pytest

from robotics import GridMap
from simulation.scene_builder import CELL_SIZE, SCENE_XML_PATH, build_xml, cell_center


def build_model(grid: GridMap) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(build_xml(grid))


@pytest.fixture(scope="module")
def model():
    return build_model(GridMap(5, 5))


def test_scene_file_exists():
    assert SCENE_XML_PATH.is_file()


class TestTable:
    def test_board_matches_grid(self):
        board = build_model(GridMap(width=7, height=3)).geom("board")
        assert board.size[0] == pytest.approx(7 * CELL_SIZE / 2)
        assert board.size[1] == pytest.approx(3 * CELL_SIZE / 2)

    def test_grid_lines_do_not_collide(self, model):
        line_material = model.material("line").id
        lines = [model.geom(i) for i in range(model.ngeom) if model.geom(i).matid[0] == line_material]
        assert lines
        assert all(line.contype == 0 and line.conaffinity == 0 for line in lines)


class TestRobot:
    def test_robot_is_free_body_not_mocap(self, model):
        assert model.body("robot").mocapid[0] == -1
        assert model.joint("robot_root").type == mujoco.mjtJoint.mjJNT_FREE

    def test_four_wheel_hinges_and_actuators(self, model):
        for name in ("wheel_fl", "wheel_rl", "wheel_fr", "wheel_rr"):
            assert model.joint(name).type == mujoco.mjtJoint.mjJNT_HINGE
            assert model.actuator(name).trnid[0] == model.joint(name).id

    def test_only_wheels_touch_the_board(self, model):
        assert model.geom("chassis").contype == 0
        assert model.geom("wheel_fl").contype == 1


class TestCellCenter:
    def test_corners_of_5x5(self):
        grid = GridMap(5, 5)
        assert cell_center(0, 0, grid) == pytest.approx((-0.4, -0.4))
        assert cell_center(4, 4, grid) == pytest.approx((0.4, 0.4))
        assert cell_center(2, 2, grid) == pytest.approx((0.0, 0.0))

    def test_east_is_plus_x_and_north_is_plus_y(self):
        grid = GridMap(5, 5)
        x0, y0 = cell_center(1, 1, grid)
        x_east, _ = cell_center(2, 1, grid)
        _, y_north = cell_center(1, 2, grid)
        assert x_east > x0
        assert y_north > y0
