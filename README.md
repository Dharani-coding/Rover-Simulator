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
        +on_command_finished(status)
        +set_controls_enabled(enabled)
    }

    class CommandInterface {
        -RoverRobot robot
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
        -GridMap grid
        +set_pose(pose)
        +get_next_pose()
        +get_pose()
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
        +float x
        +float y
        +float theta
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
    CommandInterface --> MotionController
    RoverRobot *-- RobotPose
    RoverRobot --> RobotStatus
    RoverRobot --> GridMap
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
    participant MC as MotionController
    participant MJ as MujocoSimulation

    User->>GUI: Click MOVE
    GUI->>CI: move()

    alt Robot is not IDLE
        CI-->>GUI: command_finished(rejected)
    else Robot is IDLE
        CI->>R: get_next_pose()

        alt Target is outside grid
            R-->>CI: Invalid target
            CI-->>GUI: command_finished(rejected)
        else Target is valid
            R-->>CI: Target pose
            CI->>R: set_status(MOVING)
            CI->>MC: move_to(target)
            MC-->>CI: Return immediately

            loop Timer ticks until target reached
                MC->>MJ: Set wheel velocities and step()
                MJ-->>MC: Current simulated pose
            end

            MC->>MJ: Stop wheels
            MC-->>CI: motion_finished(success)
            CI->>R: Update logical pose and set IDLE
            CI-->>GUI: command_finished(success)
        end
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
    CI->>R: get_pose()

    alt Robot is UNPLACED
        R-->>CI: No pose available
        CI-->>GUI: "Unplaced"
    else Robot is placed
        R-->>CI: RobotPose(x, y, theta)
        CI-->>GUI: "X,Y,FACING"
    end
    GUI->>User: Display report
```
