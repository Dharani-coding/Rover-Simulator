# RoverSim release notes

## 0.1.0

First release of RoverSim for Windows. Unzip it and see `Instructions.md` to get started.

### What's included

- `RoverSim.exe`: the app with a 3D view. Place the robot and drive it with
  buttons (PLACE, MOVE, LEFT, RIGHT, REPORT). A physics-simulated four-wheel
  robot drives from cell to cell on the table.
- `roversim-cli.exe`: the command-line simulator. It reads commands from a file
  or from what you type, and prints the result of each `REPORT`.
- `test_data`: 14 example command files, each with the output it should give.
  They cover the three examples from the brief and the edge cases (commands
  before `PLACE`, moves off every edge, invalid lines).
- No Python or other install needed.

### Features

- The toy robot rules on a 5 x 5 table; the robot never falls off.
- In the app: a 3D view you can rotate, pan and zoom, with grid numbers and a
  compass, and a status badge showing whether the robot is placed, moving or
  turning.
- Command log: **SAVE LOG** in the app saves the commands you used to a file in `log`.
- Error reports: if the app hits an error it shows a message and saves the
  details to `log` instead of closing without a word.

### Known limitations

- The programs are not code-signed: Windows SmartScreen may ask you to confirm
  the first time you run one (**More info**, then **Run anyway**).
- The app cannot open a command file; use `roversim-cli.exe` for files.
- The 3D view needs OpenGL, which may be missing over Remote Desktop and in
  some virtual machines. `roversim-cli.exe` works everywhere.
- Windows 10 and 11, 64-bit only.
