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
```

Example command files live in [`tests/data/`](tests/data/). Each `NAME.txt`
is run through `roversim` and its output must match `NAME.expected` exactly.
They cover the three examples from the brief (`example_a`, `example_b`,
`example_c`) plus edge cases: commands before `PLACE`, off-table `PLACE`,
moves blocked at every edge, invalid lines, and case/spacing. To add a case,
drop a new `.txt` / `.expected` pair in that folder.

## Architecture design

### Layers
1. Application layer: PyQt GUI (buttons, dropdowns, status) and the command interface that receives user commands.
2. Robotics layer: the robot (`RoverRobot`), the environment (`GridMap`) and motion control.
3. Simulation layer: MuJoCo simulation and 3D visualisation.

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
- MOVING: Robot is animating a one-cell move in the simulation.
- ROTATING: Robot is animating a 90-degree turn in the simulation.

MOVING and ROTATING only describe the animation in the 3D view. Commands are
never blocked by them: every command updates the robot immediately, so commands
read from a file are never dropped.

### Architectural pattern
The application follows the Model-View-Controller (MVC) pattern:
- Model: `RoverRobot` (the robot), `GridMap` (the table), and the plain data types `RobotPose`, `Direction` and `RobotStatus`.
- View: `MainWindow` (PyQt GUI) and `SimulationView` (MuJoCo 3D view).
- Controller: `CommandInterface`, which checks each command against the
  `GridMap`, applies it to the `RoverRobot`, then asks `MotionController` to
  animate the change.

The logical `RobotPose` is the source of truth (used by REPORT). The simulated
pose from MuJoCo only animates towards it and is snapped to the target cell
when each motion finishes, so physics drift never accumulates.

A single `MujocoSimulation` instance is created at start-up and shared by
`MotionController` (drives it) and `SimulationView` (renders it).

### Design UML
```mermaid
classDiagram
    class MainWindow {
        -CommandInterface command_interface
        -SimulationView simulation_view
        +on_command_finished(status)
        +set_controls_enabled(enabled)
    }

    class CommandInterface {
        -RoverRobot robot
        -GridMap grid
        -MotionController motion
        +place(x, y, direction)
        +move()
        +left()
        +right()
        +report() str
        +command_finished(status)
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
        -int width
        -int height
        +is_valid_cell(x, y) bool
    }

    class MotionController {
        -MujocoSimulation simulation
        +move_to(target)
        +rotate_to(heading)
        +stop()
        +get_simulated_pose()
        +motion_finished(success)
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

    class MujocoSimulation {
        -RobotModel model
        +step()
        +set_wheel_velocity(left, right)
        +get_body_pose()
        +render()
    }

    class RobotModel {
        +string xml_path
    }

    class SimulationView {
        +render_frame()
    }

    MainWindow --> CommandInterface
    MainWindow --> SimulationView
    CommandInterface --> RoverRobot
    CommandInterface --> GridMap
    CommandInterface --> MotionController
    RoverRobot *-- RobotPose
    RobotPose --> Direction
    RoverRobot --> RobotStatus
    MotionController --> MujocoSimulation
    MujocoSimulation *-- RobotModel
    SimulationView --> MujocoSimulation
```

## Sequence diagram: MOVE command

The motion runs on a Qt timer, so the GUI stays responsive while the robot moves.

```mermaid
sequenceDiagram
    actor User
    participant GUI as MainWindow
    participant CI as CommandInterface
    participant R as RoverRobot
    participant G as GridMap
    participant MC as MotionController
    participant MJ as MujocoSimulation

    User->>GUI: Click MOVE
    GUI->>CI: move()

    CI->>R: next_position()
    R-->>CI: target pose (None if unplaced)
    CI->>G: is_valid_cell(target.x, target.y)

    alt Unplaced, or target is off the table
        G-->>CI: False
        CI-->>GUI: command_finished(rejected)
    else Target is on the table
        G-->>CI: True
        CI->>R: move_forward()
        CI->>R: set_status(MOVING)
        CI->>MC: move_to(new pose)
        MC-->>CI: Return immediately

        loop Timer ticks until target reached
            MC->>MJ: Set wheel velocities and step()
            MJ-->>MC: Current simulated pose
        end

        MC->>MJ: Stop wheels
        MC-->>CI: motion_finished(success)
        CI->>R: set_status(IDLE)
        CI-->>GUI: command_finished(success)
    end
    GUI->>GUI: Update status and controls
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
        CI->>CI: format as "X,Y,FACING"
        CI-->>GUI: "X,Y,FACING"
    end
    GUI->>User: Display report
```
