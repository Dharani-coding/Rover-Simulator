"""MuJoCo model of the table and robot. No Qt: the view in simulation_view.py renders it.

Coordinates: grid cell (0, 0) is the SOUTH WEST corner; the board is centred on
the world origin, with +x EAST and +y NORTH, in metres.
"""

import math
from collections.abc import Callable
from pathlib import Path
from string import Template

import mujoco

from robotics import Direction, GridMap

CELL_SIZE = 0.2  # metres per grid square
TABLE_MARGIN = 0.1  # wooden border around the grid
TABLE_HEIGHT = 0.75
LINE_WIDTH = 0.004
CAMERA_FOVY = 45  # degrees
MAX_RENDER_PX = 2048  # largest offscreen image the model allows
ROBOT_SIZE = CELL_SIZE / 2  # robot footprint (length and width, wheels included)
WHEEL_RADIUS = ROBOT_SIZE * 0.18
WHEEL_HALF_WIDTH = ROBOT_SIZE * 0.07
ROBOT_GEOM_GROUP = 1  # MuJoCo geom group of the robot's parts in Robot_setup.xml
# Yaw (degrees, about +z) for each facing; the robot's front is its local +x.
FACING_YAW = {Direction.EAST: 0, Direction.NORTH: 90, Direction.WEST: 180, Direction.SOUTH: 270}
SCENE_XML_PATH = Path(__file__).parent.parent / "assets" / "Robot_setup.xml"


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


def build_xml(grid: GridMap) -> str:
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

    template = Template(SCENE_XML_PATH.read_text(encoding="utf-8"))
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
        robot_quat=" ".join(str(v) for v in yaw_quat(FACING_YAW[Direction.NORTH])),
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


class MujocoSimulation:
    """The MuJoCo model and state of the table and robot.

    One instance is created at start-up and shared: MainWindow (and later the
    MotionController) change the robot's pose here, and SimulationView renders
    it. Listeners registered with subscribe() are called after every change so
    views know to redraw.
    """

    def __init__(self, grid: GridMap) -> None:
        self._grid = grid
        self._model = mujoco.MjModel.from_xml_string(build_xml(grid))
        self._data = mujoco.MjData(self._model)
        self._robot_mocap_id = int(self._model.body("robot").mocapid[0])
        self._robot_visible = False  # hidden until the robot is first placed
        self._listeners: list[Callable[[], None]] = []
        mujoco.mj_forward(self._model, self._data)

    @property
    def grid(self) -> GridMap:
        return self._grid

    @property
    def model(self) -> mujoco.MjModel:
        return self._model

    @property
    def data(self) -> mujoco.MjData:
        return self._data

    @property
    def robot_visible(self) -> bool:
        return self._robot_visible

    def subscribe(self, listener: Callable[[], None]) -> None:
        """Call `listener()` after every change to the simulation."""
        self._listeners.append(listener)

    def set_robot_pose(self, x: int, y: int, facing: Direction) -> None:
        """Put the robot on grid cell (x, y) facing `facing`."""
        world_x, world_y = cell_center(x, y, self._grid)
        self._data.mocap_pos[self._robot_mocap_id][:2] = (world_x, world_y)
        self._data.mocap_quat[self._robot_mocap_id] = yaw_quat(FACING_YAW[facing])
        self._changed()

    def get_robot_world_pose(self) -> tuple[float, float, float]:
        """Robot (x, y) in metres and yaw in degrees, as MuJoCo has it."""
        x, y, _ = self._data.mocap_pos[self._robot_mocap_id]
        w, _, _, z = self._data.mocap_quat[self._robot_mocap_id]
        yaw = math.degrees(2 * math.atan2(z, w)) % 360
        return float(x), float(y), yaw

    def set_robot_visible(self, visible: bool) -> None:
        """Show or hide the robot (hidden until it is first placed)."""
        self._robot_visible = visible
        self._changed()

    def step(self) -> None:
        """Advance the physics by one timestep."""
        mujoco.mj_step(self._model, self._data)
        self._changed()

    def _changed(self) -> None:
        mujoco.mj_forward(self._model, self._data)
        for listener in self._listeners:
            listener()
