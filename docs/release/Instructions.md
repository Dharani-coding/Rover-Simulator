# RoverSim: how to use it

RoverSim simulates a toy robot on a 5 x 5 tabletop. It comes as two programs:

| Program              | What it is                                                                                            |
| -------------------- | ----------------------------------------------------------------------------------------------------- |
| `RoverSim.exe`     | The app with a 3D view: place and drive the robot with buttons.                                       |
| `roversim-cli.exe` | The command-line simulator: reads commands from a file (or what you type) and prints each `REPORT`. |

Nothing needs installing. Keep every file in this folder together: both
programs need the `_internal` folder next to them.

## Requirements

- Windows 10 or 11, 64-bit.
- For `RoverSim.exe`: a graphics driver with OpenGL. Almost every PC has one;
  the 3D view may not work over Remote Desktop or in some virtual machines.

The programs are not code-signed, so the first time you run one Windows may show
"Windows protected your PC". Click **More info**, then **Run anyway**.

## The rules

A toy robot moves on a 5 x 5 tabletop; (0,0) is the SOUTH WEST corner, so X
grows towards the east and Y towards the north.

| Command              | Effect                                                                 |
| -------------------- | ---------------------------------------------------------------------- |
| `PLACE X,Y,F`      | Put the robot at X,Y facing `NORTH`, `EAST`, `SOUTH` or `WEST` |
| `MOVE`             | Move one unit forward in the direction the robot faces                 |
| `LEFT` / `RIGHT` | Turn 90 degrees without moving                                         |
| `REPORT`           | Print the robot's position and facing as `X,Y,F`                     |

- Every command is ignored until the first valid `PLACE`. `PLACE` can be used again at any time.
- The robot never falls off the table: a `PLACE` or `MOVE` that would put it
  off the table is ignored, and later commands still work.

## Run the test data (command line)

The `test_data` folder holds example command files. Each `NAME.txt` is a list
of commands and `NAME.expected` is exactly what RoverSim should print for it.

Open a terminal in this folder: in File Explorer, click the address bar, type
`powershell` and press Enter. Then run a file:

```powershell
.\roversim-cli.exe test_data\example_c.txt
```

Output:

```text
3,3,NORTH
```

Open `test_data\example_c.expected` in Notepad to compare: it should say the same.

The `.\` at the start matters: it tells Windows to run the program in this
folder. The same commands work in Command Prompt (`cmd`).

### Your own commands

Write commands in a text file, one per line, and run it the same way:

```powershell
.\roversim-cli.exe C:\path\to\my_commands.txt
```

Upper or lower case and extra spaces are fine (`place 1, 2, east` works). Blank
lines and lines starting with `#` are skipped.

To type commands instead, run `.\roversim-cli.exe` on its own, enter one command
per line, then press **Ctrl+Z** and **Enter** to finish.

## Use the 3D app

Double-click `RoverSim.exe`.

1. Under **Robot placement**, choose the **X coordinate**, **Y coordinate** and **Facing**, then click **PLACE ROBOT**.
2. Use **MOVE**, **LEFT** and **RIGHT** to drive. The robot drives to each cell
   in the 3D view; you can click buttons faster than it drives, and it carries
   out every move in order.
3. Click **REPORT** to show the robot's position, as in the command line.
4. Click **SAVE LOG** to save the commands you used to a file. The app shows
   where it saved it, a `log` folder next to `RoverSim.exe`.

The app has no "open file" option: to try a test file in 3D, click through its
commands by hand. For example, `example_c`:

| Command            | Click                                                                   |
| ------------------ | ----------------------------------------------------------------------- |
| `PLACE 1,2,EAST` | X coordinate 1, Y coordinate 2, Facing EAST, then **PLACE ROBOT** |
| `MOVE`           | **MOVE**                                                          |
| `MOVE`           | **MOVE**                                                          |
| `LEFT`           | **LEFT**                                                          |
| `MOVE`           | **MOVE**                                                          |
| `REPORT`         | **REPORT**: shows `Output: 3,3,NORTH`                           |

The 3D view with the mouse:

| Mouse        | Does                              |
| ------------ | --------------------------------- |
| Left drag    | Rotate the camera round the table |
| Right drag   | Move the camera sideways          |
| Scroll wheel | Zoom                              |
| Double-click | Reset the camera                  |
