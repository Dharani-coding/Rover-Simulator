"""Builds the MuJoCo scene (MJCF) of the table and robot from a GridMap. No state.

Fills in the template in assets/Robot_setup.xml, and holds the dimensions and
coordinate helpers that the rest of the simulation layer shares.

Coordinates: grid cell (0, 0) is the SOUTH WEST corner; the board is centred on
the world origin, with +x EAST and +y NORTH, in metres. Yaw is measured from +x
(EAST) towards +y (NORTH), so NORTH is 90 degrees. The robot's own +x is its
front and +y its left side.
"""

import math
from pathlib import Path
from string import Template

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
HALF_TRACK = ROBOT_SIZE / 2 - WHEEL_HALF_WIDTH  # robot centre to wheel centre, sideways
CHASSIS_MASS = 0.3  # kg
WHEEL_MASS = 0.02  # kg, each

# Physics and motors. Wheel speeds are in rad/s; positive rolls the robot forward.
TIMESTEP = 0.002  # s
MOTOR_KV = 0.03  # velocity servo gain, N*m per rad/s of speed error
MAX_WHEEL_TORQUE = 0.02  # N*m per wheel: caps acceleration so the robot cannot tip
MAX_WHEEL_SPEED = 20.0  # rad/s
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


def board_top_z() -> float:
    """World z of the board surface the wheels roll on."""
    return TABLE_HEIGHT + 0.0005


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
            f'<geom type="box" pos="{x} 0 {line_z}" size="{LINE_WIDTH} {half_y + LINE_WIDTH} 0.001" '
            'contype="0" conaffinity="0" material="line"/>'
        )
    for j in range(grid.height + 1):  # east-west lines between rows
        y = -half_y + j * CELL_SIZE
        lines.append(
            f'<geom type="box" pos="0 {y} {line_z}" size="{half_x + LINE_WIDTH} {LINE_WIDTH} 0.001" '
            'contype="0" conaffinity="0" material="line"/>'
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
        timestep=TIMESTEP,
        motor_kv=MOTOR_KV,
        max_wheel_speed=MAX_WHEEL_SPEED,
        max_wheel_torque=MAX_WHEEL_TORQUE,
        chassis_mass=CHASSIS_MASS,
        wheel_mass=WHEEL_MASS,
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
        robot_z=board_top_z(),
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
        wheel_y=HALF_TRACK,
        wheel_r=WHEEL_RADIUS,
        wheel_hw=WHEEL_HALF_WIDTH,
        camera_z=cam_z,
        camera_fovy=CAMERA_FOVY,
    )
