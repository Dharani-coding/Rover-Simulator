<img src="images/RoverSim_icon.jpeg" alt="RoverSim icon" width="120" align="left"/>

# RoverSim

A toy robot simulator with a 3D MuJoCo view and a PyQt6 control panel.
<br clear="left"/>

[![Tests](https://github.com/Dharani-coding/Toy-Robot-Simulator/actions/workflows/tests.yml/badge.svg)](https://github.com/Dharani-coding/Toy-Robot-Simulator/actions/workflows/tests.yml)

## Rules

A toy robot moves on a 5 x 5 tabletop; (0,0) is the SOUTH WEST corner.

| Command | Effect |
|---|---|
| `PLACE X,Y,F` | Put the robot at X,Y facing `NORTH`, `EAST`, `SOUTH` or `WEST` |
| `MOVE` | Move one unit forward in the direction the robot faces |
| `LEFT` / `RIGHT` | Turn 90 degrees without moving |
| `REPORT` | Print the robot's position and facing as `X,Y,F` |

- All commands are ignored until the first valid `PLACE`. `PLACE` can be used again at any time.
- The robot never falls off the table: a `PLACE` or `MOVE` that would put it off the table is ignored, and later valid commands still work.

## Getting started

Requires [uv](https://docs.astral.sh/uv/) (it installs the right Python version for you).

```bash
git clone https://github.com/Dharani-coding/Toy-Robot-Simulator.git
cd Toy-Robot-Simulator
uv sync
```

## Usage

Commands are read one per line, from a file or from standard input. Each
`REPORT` prints one line to standard output.

```bash
# From a file
uv run roversim tests/data/example_c.txt
# 3,3,NORTH

# From standard input
printf "PLACE 0,0,NORTH\nMOVE\nREPORT\n" | uv run roversim
# 0,1,NORTH

# Interactively: type commands, then Ctrl+D (Ctrl+Z then Enter on Windows) to finish
uv run roversim

# Open the 3D simulator window
uv run roversim --gui
```

Input is forgiving about case and spacing (`place 1, 2, east` works). Blank
lines and lines starting with `#` are skipped. A line that is not a valid
command is reported on standard error with its line number and skipped; the
remaining commands still run:

```text
$ printf "PLACE 1,1,NORTH\nJUMP\nMOVE\nREPORT\n" | uv run roversim
line 2: Unknown command: 'JUMP' (ignored)
1,2,NORTH
```

## Tests

```bash
uv run pytest           # all tests
uv run pytest -v        # one line per test
uv run pytest -m unit          # one class at a time
uv run pytest -m integration   # modules together: real MuJoCo physics, real Qt widgets
uv run pytest -m system        # the whole program: command files, a real process
uv run ruff check src tests          # lint (flake8 rules + import order)
uv run ruff format src tests         # auto-format (CI runs it with --check)
```

Each test file's level is listed in [`tests/conftest.py`](tests/conftest.py).

Example command files live in [`tests/data/`](tests/data/). Each `NAME.txt`
is run through `roversim` and its output must match `NAME.expected` exactly.
They cover the three examples from the brief (`example_a`, `example_b`,
`example_c`) plus edge cases: commands before `PLACE`, off-table `PLACE`,
moves blocked at every edge, invalid lines, and case/spacing. To add a case,
drop a new `.txt` / `.expected` pair in that folder.

## Windows executable

```bash
scripts/build_exe.sh    # Git Bash; needs uv
```

Builds `release/RoverSim-<version>-windows.zip` with PyInstaller (config in
[`roversim.spec`](roversim.spec)). Unzip it and run `RoverSim.exe` (GUI) or
`roversim-cli.exe` (same as `roversim`: a commands file or stdin). No Python
install needed. The version comes from `pyproject.toml`.

The zip also holds the user docs from [`docs/release/`](docs/release/)
(`Instructions.md`, `RELEASE_NOTES.md`) and the example command files from
`tests/data/` as `test_data/`. The build stops if `RELEASE_NOTES.md` has no
`## <version>` section, so add one before each release.

### Releasing

Pushing a version tag publishes a GitHub release with the zip
([`release.yml`](.github/workflows/release.yml)):

```bash
git tag v0.1.0
git push origin v0.1.0
```

The workflow runs the lint and test jobs, checks the tag matches the version in
`pyproject.toml`, builds the zip, runs `roversim-cli.exe` on every test file,
and publishes the release with that version's section of `RELEASE_NOTES.md`
as its notes.

## Architecture design

### Layers
1. Application layer: PyQt GUI (buttons, dropdowns, status) and the command interface that receives user commands.
2. Robotics layer: the robot (`RoverRobot`) and the environment (`GridMap`).
3. Simulation layer, one job per module:
   - `scene_builder`: builds the MuJoCo scene (table, grid, robot) from the `GridMap`.
   - `MujocoSimulation`: the running world: model, state, physics clock and change notifications.
   - `RoverDrive`: the robot's wheel commands and pose readings, like a hardware driver.
   - `MotionController`: drives the robot cell to cell, using only `RoverDrive`.
   - `SimulationView`: the Qt widget that renders the world.

The robot logic in the robotics layer is pure Python with no dependency on
MuJoCo or Qt, so the toy robot rules can be unit-tested on their own.

The robot and its environment are kept separate, as in most robotics software:
- `RoverRobot`: the robot itself: its pose, orientation, status and behaviour
  (where a move would take it, moving and turning). It knows nothing about the table.
- `GridMap`: the environment: tabletop dimensions, valid cells and boundaries.

`CommandInterface` brings them together: it asks the robot where a command would
take it, checks that position against the map, and only then moves the robot.
This keeps the "never fall off the table" rule in one place, and lets the map
change (a different size, or obstacles later) without touching the robot.

### Robot states
- UNPLACED: Robot is not on the table yet; every command except PLACE is ignored.
- IDLE: Robot is placed and ready for a command.
- MOVING: The simulated robot is driving one cell forward.
- ROTATING: The simulated robot is turning 90 degrees on the spot.

MOVING and ROTATING only describe the robot in the 3D view. Commands are
never blocked by them: every command updates the robot immediately, so commands
read from a file are never dropped. The simulation queues the motions and
plays them in order.

### Architectural pattern
The application follows the Model-View-Controller (MVC) pattern:
- Model: `RoverRobot` (the robot), `GridMap` (the table), and the plain data types `RobotPose`, `Direction` and `RobotStatus`.
- View: `MainWindow` (PyQt GUI) and `SimulationView` (MuJoCo 3D view).
- Controller: `CommandInterface`, which checks each command against the
  `GridMap` and applies it to the `RoverRobot`. The CLI uses it on its own;
  in the GUI, `MainWindow` then hands the robot's new pose to `MotionController`.

The logical `RobotPose` is the source of truth (used by REPORT). The 3D robot
follows it with real physics, so it may stop a few millimetres off the cell
centre; each motion aims at the true centre of the next cell, so these errors
never build up.

A single `MujocoSimulation` instance is created at start-up and shared:
`RoverDrive` drives the robot in it, `MainWindow` runs its clock, and
`SimulationView` renders it.

### Physics robot
The robot is a four-wheel skid-steer robot simulated by MuJoCo
([Robot_setup.xml](src/assets/Robot_setup.xml)):
- A box chassis on a free joint, so MuJoCo moves it; only the wheels touch the board.
- Four wheels on hinge joints, each with a velocity actuator. Both left wheels
  always get the same speed, and both right wheels the same speed.
- Forward: both sides forward. Turning left: left wheels back, right wheels forward.
- Each wheel's torque is capped so the robot cannot tip when it starts or stops.

Frames: world +x is EAST and +y is NORTH; yaw is measured from EAST towards
NORTH (NORTH is 90 degrees). The robot's +x is its front and +y its left side.
A wheel spins about the robot's +y axis, so a positive speed rolls it forward
on both sides.

`MotionController` is a simple feedback loop, run on every physics tick: it
reads the robot's actual pose from MuJoCo and sets the wheel speeds, slowing
down near the target and steering back onto the line between cells. When the
robot is on target it stops the wheels and waits for the robot to come to rest
before the next motion. PLACE is the only command that puts the robot straight
onto a cell.

### Design UML
```mermaid
classDiagram
    class MainWindow {
        -CommandInterface commands
        -MujocoSimulation simulation
        -RoverDrive drive
        -MotionController motion
        -SimulationView simulation_view
        -QTimer physics_timer
        +on_place()
        +on_move()
        +on_left()
        +on_right()
        +on_report()
    }

    class CommandInterface {
        -RoverRobot robot
        -GridMap grid
        +place(x, y, facing) bool
        +move() bool
        +left() bool
        +right() bool
        +report() str
        +execute_line(line)
    }

    class RoverRobot {
        -RobotPose pose
        -RobotStatus status
        +set_position(x, y, facing)
        +next_position() RobotPose
        +move_forward() bool
        +rotate_left() bool
        +rotate_right() bool
        +get_position() RobotPose
        +set_status(status)
    }

    class GridMap {
        +int width
        +int height
        +is_valid_cell(x, y) bool
    }

    class RobotPose {
        +int x
        +int y
        +Direction facing
    }

    class Direction {
        <<enumeration>>
        NORTH
        EAST
        SOUTH
        WEST
    }

    class RobotStatus {
        <<enumeration>>
        UNPLACED
        IDLE
        MOVING
        ROTATING
    }

    class MotionController {
        -RoverDrive drive
        -RoverRobot robot
        -GridMap grid
        -queue motions
        +jump_to(pose)
        +go_to(pose)
        +update(dt)
        +is_busy() bool
    }

    class RoverDrive {
        -MujocoSimulation simulation
        +place(x, y, yaw)
        +set_wheel_velocity(left, right)
        +drive_forward()
        +drive_backward()
        +rotate_left()
        +rotate_right()
        +stop()
        +get_world_pose() tuple
        +get_velocity() tuple
    }

    class MujocoSimulation {
        -GridMap grid
        -MjModel model
        -MjData data
        +set_robot_visible(visible)
        +advance(dt)
        +changed()
        +subscribe(listener)
    }

    class scene_builder {
        <<module>>
        +build_xml(grid) str
        +cell_center(x, y, grid) tuple
    }

    class SimulationView {
        -MujocoSimulation simulation
        +request_render()
        +render_frame()
    }

    MainWindow --> CommandInterface
    MainWindow --> MotionController
    MainWindow --> SimulationView
    CommandInterface --> RoverRobot
    CommandInterface --> GridMap
    RoverRobot *-- RobotPose
    RobotPose --> Direction
    RoverRobot --> RobotStatus
    MainWindow --> MujocoSimulation : advance(dt)
    MotionController --> RoverDrive
    MotionController --> RoverRobot : sets status
    RoverDrive --> MujocoSimulation
    MujocoSimulation --> scene_builder : build_xml(grid)
    SimulationView --> MujocoSimulation : renders, subscribes
```

## Sequence diagram: MOVE command

The command updates the logical robot at once; `MotionController` then drives
the simulated robot there with its wheels, so the GUI stays responsive while it moves.

```mermaid
sequenceDiagram
    actor User
    participant GUI as MainWindow
    participant CI as CommandInterface
    participant R as RoverRobot
    participant G as GridMap
    participant MC as MotionController
    participant D as RoverDrive

    User->>GUI: Click MOVE
    GUI->>CI: move()
    CI->>R: next_position()
    R-->>CI: target pose (None if unplaced)
    CI->>G: is_valid_cell(target.x, target.y)

    alt Unplaced, or target is off the table
        G-->>CI: False
        CI-->>GUI: False (show "Move blocked")
    else Target is on the table
        G-->>CI: True
        CI->>R: move_forward()
        CI-->>GUI: True
        GUI->>R: get_position()
        GUI->>MC: go_to(new pose)
        MC->>R: set_status(MOVING)

        loop Until the robot is on the target cell
            MC->>D: get_world_pose()
            MC->>D: set_wheel_velocity(left, right)
        end

        MC->>D: stop()
        MC->>R: set_status(IDLE)
    end
```

## Sequence diagram: REPORT command

REPORT reads the logical pose only; it never touches the simulation.

```mermaid
sequenceDiagram
    actor User
    participant GUI as MainWindow
    participant CI as CommandInterface
    participant R as RoverRobot

    User->>GUI: Click REPORT
    GUI->>CI: report()
    CI->>R: get_position()

    alt Robot is UNPLACED
        R-->>CI: None
        CI-->>GUI: None (shown as "robot not placed")
    else Robot is placed
        R-->>CI: RobotPose(x, y, facing)
        CI-->>GUI: "X,Y,FACING"
    end
    GUI->>User: Display report
```
