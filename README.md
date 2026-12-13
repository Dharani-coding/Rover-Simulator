<img src="images/RoverSim_icon.jpeg" alt="RoverSim icon" width="120" align="left"/>

# RoverSim

A toy robot simulator with a 3D MuJoCo view and a PyQt6 control panel.
<br clear="left"/>

[![Tests](https://github.com/Dharani-coding/Toy-Robot-Simulator/actions/workflows/tests.yml/badge.svg)](https://github.com/Dharani-coding/Toy-Robot-Simulator/actions/workflows/tests.yml)



## Architecture design

### Layers
1. Application layer: PyQt GUI (buttons, dropdowns, status) and the command interface that receives user commands.
2. Robotics layer: Robot logic (pose, status, toy robot rules), table/grid bounds and motion control.
3. Simulation layer: MuJoCo simulation and 3D visualisation.

The robot logic in the robotics layer is pure Python with no dependency on
MuJoCo or Qt, so the toy robot rules can be unit-tested on their own.

### Robot states
- UNPLACED: Robot is not on the table yet; every command except PLACE is ignored.
- IDLE: Robot is placed and ready for a command.
- MOVING: Robot is animating a one-cell move in the simulation.
- ROTATING: Robot is animating a 90-degree turn in the simulation.

Commands received while the robot is MOVING or ROTATING are ignored.

### Architectural pattern
The application follows the Model-View-Controller (MVC) pattern:
- Model: `RoverRobot`, `GridPose`, `Direction`, `Table` (pure robot logic and rules).
- View: `MainWindow` (PyQt GUI) and `SimulationView` (MuJoCo 3D view).
- Controller: `CommandInterface`, which validates commands against the model,
  updates the model, then asks `MotionController` to animate the change.

The logical `GridPose` is the source of truth (used by REPORT). The simulated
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
        -on_command_finished(status)
    }

    class CommandInterface {
        -RoverRobot robot
        -MotionController motion
        -CommandLogger logger
        +place(x, y, direction)
        +move()
        +left()
        +right()
        +report() str
        +signal command_finished(status)
    }

    class RoverRobot {
        -Table table
        -GridPose pose
        -RobotStatus status
        +place(pose) bool
        +move() bool
        +left() bool
        +right() bool
        +report() str
        +is_placed() bool
    }

    class Table {
        +int width
        +int height
        +is_valid(x, y) bool
    }

    class GridPose {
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
        +left() Direction
        +right() Direction
    }

    class RobotStatus {
        <<enumeration>>
        UNPLACED
        IDLE
        MOVING
        ROTATING
    }

    class MotionController {
        -MujocoSimulation simulation
        +animate_to(target GridPose)
        +is_busy() bool
        +signal motion_finished
    }

    class SimPose {
        +float x
        +float y
        +float theta
    }

    class MujocoSimulation {
        -RobotModel model
        +step()
        +set_wheel_velocity(left, right)
        +get_body_pose() SimPose
        +snap_to(target GridPose)
    }

    class RobotModel {
        +string xml_path
    }

    class SimulationView {
        -MujocoSimulation simulation
        +render_frame()
    }

    class CommandLogger {
        +log_command(command, accepted)
        +get_history()
    }

    MainWindow --> CommandInterface
    MainWindow --> SimulationView
    CommandInterface --> RoverRobot
    CommandInterface --> MotionController
    CommandInterface --> CommandLogger
    RoverRobot --> Table
    RoverRobot *-- GridPose
    RoverRobot --> RobotStatus
    GridPose --> Direction
    MotionController --> MujocoSimulation
    MujocoSimulation ..> SimPose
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
    participant LOG as CommandLogger
    participant R as RoverRobot
    participant T as Table
    participant MC as MotionController
    participant MJ as MujocoSimulation
    participant SV as SimulationView

    User->>GUI: Click MOVE
    GUI->>CI: move()
    alt Robot is UNPLACED, MOVING or ROTATING
        CI->>LOG: log_command("MOVE", accepted=false)
        CI-->>GUI: command_finished(status)
    else Robot is IDLE
        CI->>R: move()
        R->>T: is_valid(next x, next y)
        alt Next cell is off the table
            T-->>R: false
            R-->>CI: false (pose unchanged)
            CI->>LOG: log_command("MOVE", accepted=false)
            CI-->>GUI: command_finished(status)
        else Next cell is on the table
            T-->>R: true
            R->>R: pose = next cell, status = MOVING
            R-->>CI: true
            CI->>LOG: log_command("MOVE", accepted=true)
            CI->>MC: animate_to(robot pose)
            MC-->>CI: returns immediately
            loop Every timer tick until target reached
                MC->>MJ: set_wheel_velocity(left, right)
                MC->>MJ: step()
                MJ-->>MC: get_body_pose()
                SV->>MJ: render_frame()
            end
            MC->>MJ: set_wheel_velocity(0, 0)
            MC->>MJ: snap_to(target)
            MC-->>CI: motion_finished
            CI->>R: status = IDLE
            CI-->>GUI: command_finished(status)
        end
    end
    GUI->>User: Update robot status
```

## Sequence diagram: REPORT command

REPORT reads the logical pose only; it never touches the simulation.

```mermaid
sequenceDiagram
    actor User
    participant GUI as MainWindow
    participant CI as CommandInterface
    participant LOG as CommandLogger
    participant R as RoverRobot

    User->>GUI: Click REPORT
    GUI->>CI: report()
    CI->>R: report()
    alt Robot is UNPLACED
        R-->>CI: "" (ignored)
    else Robot is placed
        R-->>CI: "X,Y,FACING"
    end
    CI->>LOG: log_command("REPORT", accepted)
    CI-->>GUI: report text
    GUI->>User: Show "Output: X,Y,FACING"
```
