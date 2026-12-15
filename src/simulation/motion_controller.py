"""Drives the physics robot from one grid pose to the next with its wheels.

The robot's logical pose (RoverRobot) is the source of truth and changes as soon
as a command runs. This controller makes the simulated robot follow it: each
target is queued, then driven to by setting wheel speeds from the pose MuJoCo
reports, until the robot is on it. Nothing is teleported (only PLACE, through
jump_to), so a few millimetres of error can remain at the end of each motion;
the next motion steers to the next cell centre, so errors do not build up.

No Qt and no physics clock: it only sees the robot through RoverDrive (wheel
commands and pose readings). Whoever owns the clock (MainWindow's QTimer, or a
test) calls update(dt) to set the wheels, then advances the simulation by dt.

One motion is either a MOVE (drive one cell straight ahead) or a TURN (rotate on
the spot by 90 degrees). While it runs the robot's status is MOVING or ROTATING,
then IDLE.
"""

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum

from robotics import GridMap, RobotPose, RobotStatus, RoverRobot
from simulation.rover_drive import DRIVE_SPEED, TURN_WHEEL_SPEED, RoverDrive
from simulation.scene_builder import FACING_YAW, HALF_TRACK, WHEEL_RADIUS, cell_center

# Driving one cell
MOVE_GAIN = 6.0  # m/s of speed per metre still to go (slows down near the cell)
MIN_DRIVE_SPEED = 0.015  # m/s, so the last millimetres still get driven
HEADING_GAIN = 3.0  # rad/s of steering per radian of heading error
LATERAL_GAIN = 30.0  # rad/s of steering per metre off the line to the cell
POSITION_TOLERANCE = 0.003  # m

# Turning on the spot
TURN_GAIN = 0.5  # rad/s of wheel speed per degree still to turn
MIN_TURN_WHEEL_SPEED = 1.0  # rad/s
HEADING_TOLERANCE = 1.0  # degrees

# Ending a motion
STOPPED_SPEED = 0.005  # m/s
STOPPED_TURN_RATE = 2.0  # degrees/s
SETTLE_TIMEOUT = 0.5  # s: start the next motion even if the robot still creeps
MOTION_TIMEOUT = 5.0  # s: give up on a motion that cannot finish


class MotionResult(Enum):
    REACHED = "reached"
    TIMED_OUT = "timed_out"


def _wrap_degrees(angle: float) -> float:
    """Angle in -180..180."""
    return (angle + 180) % 360 - 180


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _at_least(value: float, minimum: float) -> float:
    """`value`, pushed away from zero to at least `minimum` in size."""
    return math.copysign(max(abs(value), minimum), value)


@dataclass
class _Motion:
    target: RobotPose
    turning: bool
    elapsed: float = 0.0
    arrived: bool = False  # on target; now braking to a stop
    settle_time: float = 0.0


class MotionController:
    """Drives the simulated robot through queued grid poses on `grid`."""

    def __init__(self, drive: RoverDrive, robot: RoverRobot, grid: GridMap) -> None:
        self._drive = drive
        self._robot = robot
        self._grid = grid
        self._queue: deque[_Motion] = deque()
        self._current: _Motion | None = None
        self._goal: RobotPose | None = None  # where the last queued motion ends
        self.last_result: MotionResult | None = None

    def is_busy(self) -> bool:
        """True while a motion is running or waiting."""
        return self._current is not None or bool(self._queue)

    def jump_to(self, pose: RobotPose) -> None:
        """Put the robot on `pose` at rest, dropping any motion (PLACE only)."""
        self._queue.clear()
        self._current = None
        self._goal = pose
        x, y = cell_center(pose.x, pose.y, self._grid)
        self._drive.place(x, y, FACING_YAW[pose.facing])
        self._set_status(RobotStatus.IDLE)

    def go_to(self, pose: RobotPose) -> None:
        """Queue a drive to `pose`: one cell forward, or one turn on the spot."""
        if self._goal is None:  # never placed in the simulation: nothing to drive from
            self.jump_to(pose)
            return
        if pose == self._goal:
            return
        self._queue.append(_Motion(target=pose, turning=pose.facing != self._goal.facing))
        self._goal = pose

    def update(self, dt: float) -> None:
        """Set the wheels for the current motion; `dt` is the time since the last update."""
        if self._current is None and self._queue:
            self._current = self._queue.popleft()
            self._set_status(RobotStatus.ROTATING if self._current.turning else RobotStatus.MOVING)

        if self._current is not None:
            self._control(self._current, dt)

    # --- control ------------------------------------------------------------------
    def _control(self, motion: _Motion, dt: float) -> None:
        motion.elapsed += dt
        if motion.elapsed > MOTION_TIMEOUT:
            self._finish(MotionResult.TIMED_OUT)
            return

        if not motion.arrived:
            done = self._turn(motion.target) if motion.turning else self._move(motion.target)
            if not done:
                return
            motion.arrived = True
            self._drive.stop()

        # On target: wait for the robot to come to rest before the next motion.
        motion.settle_time += dt
        speed, turn_rate = self._drive.get_velocity()
        stopped = speed < STOPPED_SPEED and abs(turn_rate) < STOPPED_TURN_RATE
        if stopped or motion.settle_time > SETTLE_TIMEOUT:
            self._finish(MotionResult.REACHED)

    def _move(self, target: RobotPose) -> bool:
        """Drive towards the target cell. Returns True once there."""
        x, y, yaw = self._drive.get_world_pose()
        goal_x, goal_y = cell_center(target.x, target.y, self._grid)
        line = math.radians(FACING_YAW[target.facing])  # the direction of travel
        dx, dy = goal_x - x, goal_y - y
        ahead = dx * math.cos(line) + dy * math.sin(line)  # still to go along the line
        left = -dx * math.sin(line) + dy * math.cos(line)  # how far the line is to our left
        if abs(ahead) < POSITION_TOLERANCE:
            return True

        speed = _at_least(_clamp(MOVE_GAIN * ahead, DRIVE_SPEED), MIN_DRIVE_SPEED)
        heading_error = math.radians(_wrap_degrees(FACING_YAW[target.facing] - yaw))
        # Steer back onto the line; reverse the lateral term when backing up.
        steer = HEADING_GAIN * heading_error + LATERAL_GAIN * left * math.copysign(1, speed)
        self._drive.set_wheel_velocity(
            (speed - steer * HALF_TRACK) / WHEEL_RADIUS,
            (speed + steer * HALF_TRACK) / WHEEL_RADIUS,
        )
        return False

    def _turn(self, target: RobotPose) -> bool:
        """Rotate on the spot towards the target facing. Returns True once there."""
        _, _, yaw = self._drive.get_world_pose()
        error = _wrap_degrees(FACING_YAW[target.facing] - yaw)  # positive: turn left
        if abs(error) < HEADING_TOLERANCE:
            return True
        wheel = _at_least(_clamp(TURN_GAIN * error, TURN_WHEEL_SPEED), MIN_TURN_WHEEL_SPEED)
        self._drive.set_wheel_velocity(-wheel, wheel)
        return False

    def _finish(self, result: MotionResult) -> None:
        self._drive.stop()
        self.last_result = result
        self._current = None
        if not self._queue:
            self._set_status(RobotStatus.IDLE)

    def _set_status(self, status: RobotStatus) -> None:
        if self._robot.status is not RobotStatus.UNPLACED:
            self._robot.set_status(status)
