"""The running MuJoCo world: model, state, clock and change notifications. No Qt.

The scene comes from scene_builder.py. RoverDrive (rover_drive.py) drives the
robot in it, and SimulationView (simulation_view.py) renders it.
"""

from collections.abc import Callable

import mujoco

from robotics import GridMap
from simulation.scene_builder import build_xml


class MujocoSimulation:
    """The MuJoCo model and state of the table and robot.

    One instance is created at start-up and shared: RoverDrive drives the robot
    in it, MainWindow runs its clock with advance(dt), and SimulationView renders
    it. Listeners registered with subscribe() are called after every change so
    views know to redraw.
    """

    def __init__(self, grid: GridMap) -> None:
        self._grid = grid
        self._model = mujoco.MjModel.from_xml_string(build_xml(grid))
        self._data = mujoco.MjData(self._model)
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

    def set_robot_visible(self, visible: bool) -> None:
        """Show or hide the robot (hidden until it is first placed)."""
        self._robot_visible = visible
        self.changed()

    def subscribe(self, listener: Callable[[], None]) -> None:
        """Call `listener()` after every change to the simulation."""
        self._listeners.append(listener)

    def advance(self, dt: float) -> None:
        """Run the physics for `dt` seconds of simulated time, then notify once."""
        for _ in range(max(1, round(dt / self._model.opt.timestep))):
            mujoco.mj_step(self._model, self._data)
        self._notify()

    def step(self) -> None:
        """Advance the physics by one timestep."""
        mujoco.mj_step(self._model, self._data)
        self._notify()

    def changed(self) -> None:
        """Call after writing the state directly (e.g. placing the robot):
        recomputes positions without moving time on, then notifies listeners."""
        mujoco.mj_forward(self._model, self._data)
        self._notify()

    def _notify(self) -> None:
        for listener in self._listeners:
            listener()
