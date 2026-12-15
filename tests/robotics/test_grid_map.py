import pytest

from robotics import GridMap


def test_default_is_5x5():
    grid = GridMap()
    assert (grid.width, grid.height) == (5, 5)


@pytest.mark.parametrize(("x", "y"), [(0, 0), (4, 4), (0, 4), (4, 0), (2, 3)])
def test_cells_on_table_are_valid(x, y):
    assert GridMap().is_valid_cell(x, y)


@pytest.mark.parametrize(("x", "y"), [(-1, 0), (0, -1), (5, 0), (0, 5), (5, 5), (-1, -1), (100, 2)])
def test_cells_off_table_are_invalid(x, y):
    assert not GridMap().is_valid_cell(x, y)


def test_non_square_grid():
    grid = GridMap(width=3, height=7)
    assert grid.is_valid_cell(2, 6)
    assert not grid.is_valid_cell(3, 0)
    assert not grid.is_valid_cell(0, 7)


@pytest.mark.parametrize(("width", "height"), [(0, 5), (5, 0), (-1, 5)])
def test_rejects_empty_grid(width, height):
    with pytest.raises(ValueError):
        GridMap(width, height)
