"""MujocoSimulation on its own: no Qt and no rendering (so no OpenGL needed)."""

import pytest

from robotics import GridMap
from simulation import MujocoSimulation


@pytest.fixture
def sim():
    return MujocoSimulation(GridMap(5, 5))


def test_keeps_grid():
    grid = GridMap(4, 6)
    assert MujocoSimulation(grid).grid is grid


def test_robot_hidden_until_shown(sim):
    assert not sim.robot_visible
    sim.set_robot_visible(True)
    assert sim.robot_visible


class TestClock:
    def test_step_advances_one_timestep(self, sim):
        sim.step()
        assert sim.data.time == pytest.approx(sim.model.opt.timestep)

    def test_advance_runs_dt_of_physics(self, sim):
        sim.advance(0.1)
        assert sim.data.time == pytest.approx(0.1)


class TestListeners:
    def test_listeners_called_on_every_change(self, sim):
        calls = []
        sim.subscribe(lambda: calls.append("changed"))
        sim.set_robot_visible(True)
        sim.changed()
        sim.step()
        sim.advance(0.1)
        assert calls == ["changed"] * 4  # advance notifies once, not per timestep

    def test_multiple_listeners(self, sim):
        first, second = [], []
        sim.subscribe(lambda: first.append(1))
        sim.subscribe(lambda: second.append(1))
        sim.set_robot_visible(True)
        assert first == second == [1]

    def test_changed_does_not_move_time_on(self, sim):
        sim.changed()
        assert sim.data.time == 0
