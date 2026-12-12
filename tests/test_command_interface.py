"""Placeholder tests for the command interface.

These only check that each command exists and can be called. Replace them
with real behaviour tests once the robot logic is implemented.
"""

import command_interface as ci


def test_place():
    assert ci.place(0, 0, "NORTH") is None


def test_move():
    assert ci.move() is None


def test_left():
    assert ci.left() is None


def test_right():
    assert ci.right() is None


def test_report():
    assert ci.report() is None
