<p align="center">
  <img src="images/RoverSim_icon.jpeg" alt="RoverSim icon" width="120"/>
</p>

<h1 align="center">RoverSim</h1>

<p align="center">
  A toy rover robot simulator with a 3D MuJoCo view and a PyQt6 control panel.
  <br/><br/>
  <a href="https://github.com/Dharani-coding/Rover-Simulator/actions/workflows/tests.yml"><img src="https://github.com/Dharani-coding/Rover-Simulator/actions/workflows/tests.yml/badge.svg" alt="Tests"/></a>
  <a href="https://github.com/Dharani-coding/Rover-Simulator/releases/latest"><img src="https://img.shields.io/github/v/release/Dharani-coding/Rover-Simulator" alt="Latest release"/></a>
</p>

![RoverSim demo](images/demo.gif)

![RoverSim app](images/screenshot.png)

## Download

For Windows 10/11 (64-bit), no install needed: download the zip from the
[latest release](https://github.com/Dharani-coding/Rover-Simulator/releases/latest),
unzip it and follow `Instructions.md` inside.

## Rules

A toy robot moves on a 5 x 5 tabletop; (0,0) is the SOUTH WEST corner.

| Command              | Effect                                                                 |
| -------------------- | ---------------------------------------------------------------------- |
| `PLACE X,Y,F`      | Put the robot at X,Y facing `NORTH`, `EAST`, `SOUTH` or `WEST` |
| `MOVE`             | Move one unit forward in the direction the robot faces                 |
| `LEFT` / `RIGHT` | Turn 90 degrees without moving                                         |
| `REPORT`           | Print the robot's position and facing as `X,Y,F`                     |

- All commands are ignored until the first valid `PLACE`. `PLACE` can be used again at any time.
- The robot never falls off the table: a `PLACE` or `MOVE` that would put it off the table is ignored, and later valid commands still work.

## Getting started

Requires [uv](https://docs.astral.sh/uv/) (it installs the right Python version for you).
The 3D view needs OpenGL, which may be missing over Remote Desktop or in some virtual machines.

```bash
git clone https://github.com/Dharani-coding/Rover-Simulator.git
cd Rover-Simulator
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

### The 3D app

Choose X, Y and Facing and click **PLACE ROBOT**, then drive with **MOVE**,
**LEFT** and **RIGHT**; **REPORT** shows the position. In the 3D view, drag to
rotate (left button) or pan (right button), scroll to zoom, double-click to
reset the camera.

### Logs

Files are written to a `log` folder in the current directory:

- `RoverSim_log_<date>_<time>.txt`: the commands used, saved by **SAVE LOG** in the app.
- `RoverSim_crash_<date>_<time>.txt`: details of an unexpected error; the app shows a message and closes.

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

Model-View-Controller, in three layers:

| Layer       | Modules                                                                        | Role                                                      |
| ----------- | ------------------------------------------------------------------------------ | --------------------------------------------------------- |
| Application | `MainWindow`, `CommandInterface`, `cli`                                  | GUI and CLI; `CommandInterface` is the controller       |
| Robotics    | `RoverRobot`, `GridMap`                                                    | The model: robot and table, pure Python (no Qt or MuJoCo) |
| Simulation  | `MujocoSimulation`, `RoverDrive`, `MotionController`, `SimulationView` | 3D physics world, wheels, motion and rendering            |

Helpers: `CommandLogger` (SAVE LOG), `crash_handler` (error reports), `resources` (data files in the exe).

Key ideas:
- **Robot and table are separate.** `CommandInterface` asks the robot where a
  command would take it and checks that against `GridMap` before moving, so the
  "never fall off" rule lives in one place.
- **The logical pose is the truth.** Every command updates `RoverRobot` at once
  (REPORT reads it); the 3D robot follows, with motions queued, so no command is dropped.
- **Physics robot.** A four-wheel skid-steer robot in MuJoCo
  ([Robot_setup.xml](src/assets/Robot_setup.xml)). `MotionController` is a
  feedback loop that steers the wheels to the centre of each cell.
- **Robot states:** `UNPLACED`, `IDLE`, `MOVING`, `ROTATING` (the last two only describe the 3D view).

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
        -CommandLogger logger
        +place(x, y, facing) bool
        +move() bool
        +left() bool
        +right() bool
        +report() str
        +execute_line(line)
    }

    class CommandLogger {
        -list command_history
        +log_command(command)
        +save_log() Path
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
    CommandInterface --> CommandLogger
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

### Sequence: MOVE

The logical robot moves at once; the 3D robot then drives there.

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

### Sequence: REPORT

Reads the logical pose only; never the simulation.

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
