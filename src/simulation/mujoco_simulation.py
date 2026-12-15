"""MuJoCo model of the table and robot. No Qt: the view in simulation_view.py renders it.

Coordinates: grid cell (0, 0) is the SOUTH WEST corner; the board is centred on
the world origin, with +x EAST and +y NORTH, in metres. Yaw is measured from +x
(EAST) towards +y (NORTH), so NORTH is 90 degrees.

The robot is a physics-driven four-wheel skid-steer robot: Python sets the wheel
speeds (both left wheels the same, both right wheels the same) and MuJoCo works
out how the robot moves from wheel contact and friction.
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
HALF_TRACK = ROBOT_SIZE / 2 - WHEEL_HALF_WIDTH  # robot centre to wheel centre, sideways
CHASSIS_MASS = 0.3  # kg
WHEEL_MASS = 0.02  # kg, each

# Physics and drive. Wheel speeds are in rad/s; positive rolls the robot forward.
TIMESTEP = 0.002  # s
MOTOR_KV = 0.03  # velocity servo gain, N*m per rad/s of speed error
MAX_WHEEL_TORQUE = 0.02  # N*m per wheel: caps acceleration so the robot cannot tip
MAX_WHEEL_SPEED = 20.0  # rad/s
DRIVE_SPEED = 0.15  # m/s, forward and backward
TURN_WHEEL_SPEED = 6.0  # rad/s, each side, for turning on the spot
LEFT_WHEELS = ("wheel_fl", "wheel_rl")
RIGHT_WHEELS = ("wheel_fr", "wheel_rr")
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


class MujocoSimulation:
    """The MuJoCo model and state of the table and robot.

    One instance is created at start-up and shared: MainWindow places the robot
    and runs the simulation clock, and SimulationView renders it. Listeners
    registered with subscribe() are called after every change so views redraw.

    Driving: set_wheel_velocity(left, right) or the shortcuts drive_forward,
    drive_backward, rotate_left, rotate_right and stop; then call advance(dt)
    (e.g. from a QTimer) to let MuJoCo move the robot.
    """

    def __init__(self, grid: GridMap) -> None:
        self._grid = grid
        self._model = mujoco.MjModel.from_xml_string(build_xml(grid))
        self._data = mujoco.MjData(self._model)
        root = self._model.joint("robot_root")
        self._qpos = int(root.qposadr[0])  # x y z, then quaternion w x y z
        self._qvel = int(root.dofadr[0])  # linear velocity, then angular velocity
        self._robot_body = self._model.body("robot").id
        self._left = [self._model.actuator(name).id for name in LEFT_WHEELS]
        self._right = [self._model.actuator(name).id for name in RIGHT_WHEELS]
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

    # --- placing ------------------------------------------------------------------
    def set_robot_pose(self, x: int, y: int, facing: Direction) -> None:
        """Put the robot, at rest, on grid cell (x, y) facing `facing`.

        This is a teleport, for PLACE only: normal movement goes through the wheels.
        """
        world_x, world_y = cell_center(x, y, self._grid)
        qpos = self._data.qpos
        qpos[self._qpos : self._qpos + 3] = (world_x, world_y, board_top_z())
        qpos[self._qpos + 3 : self._qpos + 7] = yaw_quat(FACING_YAW[facing])
        self._data.qvel[:] = 0  # stop the body and the wheels
        self._data.ctrl[:] = 0
        self._changed()

    def set_robot_visible(self, visible: bool) -> None:
        """Show or hide the robot (hidden until it is first placed)."""
        self._robot_visible = visible
        self._changed()

    # --- driving ------------------------------------------------------------------
    def set_wheel_velocity(self, left: float, right: float) -> None:
        """Target speed in rad/s for both left wheels and both right wheels.

        Positive rolls forward. Takes effect as the simulation advances.
        """
        for actuator in self._left:
            self._data.ctrl[actuator] = left
        for actuator in self._right:
            self._data.ctrl[actuator] = right

    def drive_forward(self, speed: float = DRIVE_SPEED) -> None:
        """Drive straight ahead at `speed` m/s."""
        wheel = speed / WHEEL_RADIUS
        self.set_wheel_velocity(wheel, wheel)

    def drive_backward(self, speed: float = DRIVE_SPEED) -> None:
        """Drive straight back at `speed` m/s."""
        self.drive_forward(-speed)

    def rotate_left(self, wheel_speed: float = TURN_WHEEL_SPEED) -> None:
        """Turn on the spot anticlockwise: left wheels back, right wheels forward."""
        self.set_wheel_velocity(-wheel_speed, wheel_speed)

    def rotate_right(self, wheel_speed: float = TURN_WHEEL_SPEED) -> None:
        """Turn on the spot clockwise: left wheels forward, right wheels back."""
        self.set_wheel_velocity(wheel_speed, -wheel_speed)

    def stop(self) -> None:
        """Command all wheels to zero speed (the robot brakes to a stop)."""
        self.set_wheel_velocity(0.0, 0.0)

    def advance(self, dt: float) -> None:
        """Run the physics for `dt` seconds of simulated time, then notify once."""
        for _ in range(max(1, round(dt / self._model.opt.timestep))):
            mujoco.mj_step(self._model, self._data)
        self._notify()

    def step(self) -> None:
        """Advance the physics by one timestep."""
        mujoco.mj_step(self._model, self._data)
        self._notify()

    # --- reading ------------------------------------------------------------------
    def get_robot_world_pose(self) -> tuple[float, float, float]:
        """The robot's actual (x, y) in metres and yaw in degrees (0..360), from MuJoCo."""
        x, y, _ = self._data.xpos[self._robot_body]
        w, qx, qy, qz = self._data.xquat[self._robot_body]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return float(x), float(y), math.degrees(yaw) % 360

    def get_robot_velocity(self) -> tuple[float, float]:
        """The robot's actual ground speed in m/s and yaw rate in degrees/s, from MuJoCo."""
        vx, vy = self._data.qvel[self._qvel : self._qvel + 2]
        yaw_rate = self._data.qvel[self._qvel + 5]  # free joint: angular velocity about body z (world z while level)
        return float(math.hypot(vx, vy)), math.degrees(float(yaw_rate))

    def get_robot_height(self) -> float:
        """World z of the robot's origin (on the board when it sits on the table)."""
        return float(self._data.xpos[self._robot_body][2])

    def _changed(self) -> None:
        mujoco.mj_forward(self._model, self._data)
        self._notify()

    def _notify(self) -> None:
        for listener in self._listeners:
            listener()
