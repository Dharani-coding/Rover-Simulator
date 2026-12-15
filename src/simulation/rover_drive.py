"""The robot's motors and sensors in the simulation, like a hardware driver.

Commands go to the four wheel actuators (both left wheels the same speed, both
right wheels the same speed) and readings come from MuJoCo's actual state.
MotionController uses this and nothing else of the simulation.

Wheel speeds are in rad/s; a positive speed rolls the robot forward on both
sides, because every wheel spins about the robot's +y axis (see Robot_setup.xml).
Poses are in the world frame: metres, and yaw in degrees from EAST towards NORTH.
"""

import math

from simulation.mujoco_simulation import MujocoSimulation
from simulation.scene_builder import WHEEL_RADIUS, board_top_z, yaw_quat

DRIVE_SPEED = 0.15  # m/s, forward and backward
TURN_WHEEL_SPEED = 6.0  # rad/s, each side, for turning on the spot
LEFT_WHEELS = ("wheel_fl", "wheel_rl")  # actuator names in Robot_setup.xml
RIGHT_WHEELS = ("wheel_fr", "wheel_rr")


class RoverDrive:
    """Wheel commands and pose readings for the robot in a MujocoSimulation."""

    def __init__(self, simulation: MujocoSimulation) -> None:
        self._simulation = simulation
        model = simulation.model
        root = model.joint("robot_root")
        self._qpos = int(root.qposadr[0])  # x y z, then quaternion w x y z
        self._qvel = int(root.dofadr[0])  # linear velocity, then angular velocity
        self._body = model.body("robot").id
        self._left = [model.actuator(name).id for name in LEFT_WHEELS]
        self._right = [model.actuator(name).id for name in RIGHT_WHEELS]

    # --- placing ------------------------------------------------------------------
    def place(self, x: float, y: float, yaw: float) -> None:
        """Put the robot, at rest, at world (x, y) with yaw in degrees.

        A teleport, for PLACE only: normal movement goes through the wheels.
        """
        data = self._simulation.data
        data.qpos[self._qpos : self._qpos + 3] = (x, y, board_top_z())
        data.qpos[self._qpos + 3 : self._qpos + 7] = yaw_quat(yaw)
        data.qvel[:] = 0  # stop the body and the wheels
        data.ctrl[:] = 0
        self._simulation.changed()

    # --- commands -----------------------------------------------------------------
    def set_wheel_velocity(self, left: float, right: float) -> None:
        """Target speed in rad/s for both left wheels and both right wheels.

        Takes effect as the simulation advances.
        """
        ctrl = self._simulation.data.ctrl
        for actuator in self._left:
            ctrl[actuator] = left
        for actuator in self._right:
            ctrl[actuator] = right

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

    # --- readings -----------------------------------------------------------------
    def get_world_pose(self) -> tuple[float, float, float]:
        """The robot's actual (x, y) in metres and yaw in degrees (0..360)."""
        data = self._simulation.data
        x, y, _ = data.xpos[self._body]
        w, qx, qy, qz = data.xquat[self._body]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return float(x), float(y), math.degrees(yaw) % 360

    def get_velocity(self) -> tuple[float, float]:
        """The robot's actual ground speed in m/s and yaw rate in degrees/s."""
        qvel = self._simulation.data.qvel
        vx, vy = qvel[self._qvel : self._qvel + 2]
        yaw_rate = qvel[self._qvel + 5]  # free joint: angular velocity about body z (world z while level)
        return float(math.hypot(vx, vy)), math.degrees(float(yaw_rate))

    def get_height(self) -> float:
        """World z of the robot's origin (on the board when it sits on the table)."""
        return float(self._simulation.data.xpos[self._body][2])
