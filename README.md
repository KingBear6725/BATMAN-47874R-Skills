# BATMAN Skills: 47874R robot code

A PROS + LemLib project for the team's V5 robot. Its autonomous is a 60 second Skills run on the VEX V5
Override field. Driver control is in the same program.

**It has not been run on a real robot.** It builds with no errors, but every distance, angle and lift height
in the run was tuned in a simulator. Expect to stop it early the first few times and re-tune.

The simulator that plays the same run is in its own repository:
https://github.com/KingBear6725/BATMAN-47874R-Override-MaxModel

## What you need

- VS Code with the **PROS extension** (it installs the PROS CLI and the compiler)
- The V5 brain, a USB cable and the controller

## Get it, build it, upload it

1. On the GitHub page press **Code > Download ZIP** and unzip it (or `git clone` the repository).
2. In VS Code, **File > Open Folder** and pick the folder that holds `project.pros`.
3. **Build:** PROS sidebar > Build, or `pros make` in the PROS terminal. The last line must be
   `Creating bin/hot.package.bin for VEX EDR V5 [DONE]`. Any line with `error` means it did not build.
4. **Upload:** brain on and plugged in by USB, PROS sidebar > Upload, or `pros upload`. On the brain's Programs
   screen, slot 1 now reads **BATMAN Skills**.

The libraries in `firmware/` (PROS, LemLib, LVGL) come with the folder. Nothing else has to be installed.

Uploading replaces whatever program is in slot 1. To use another slot, change `"slot": 1` in `project.pros`.

## Run the Skills code

1. **Check the upload, robot standing still.** Run BATMAN Skills from the brain. It starts in driver control,
   so nothing moves. Leave the robot still for a few seconds while the inertial sensor calibrates. The log on
   the brain screen must show

   `AUTO = Skills run (routine 6): 240 steps queued.`

2. **Dry run, wheels off the floor.** Put the robot on a block so no wheel touches, and keep hands clear of
   the lift and claw. On the controller: Programs > BATMAN Skills > Timed Run > Programming Skills (some
   firmware calls it Autonomous Skills). The wheels nudge forward three times, the intake and the flippers
   turn in four short bursts, then the wheels back up and the claw comes up. With the wheels in the air no
   move reaches its target, so it will not get far; this only shows that the right code starts. Press the
   controller's power button to stop.
3. **On the field.** Place the robot on the red Alliance Station side, centred on that wall's Toggle, nose
   square to the Toggle, robot centre 10.25 in from the wall, Preload in the claw. Start it the same way as
   the dry run and keep a thumb on the power button.

For a real Skills attempt the field control starts the same autonomous; nothing else needs choosing.

## What the drive team loads

The robot visits the red Loader five times. Load a **Pin and a Cup** for the first two visits, **a Pin only**
for the third (it starts the second Goal), then a Pin and a Cup for the last two. In the code those places are
marked `// DRIVE TEAM:`.

## What the run does

In the simulator the run scores 88 points in 54.9 seconds: it turns the two Toggles, stacks the Preload and
the two stacks on the tape lines, and makes five trips between the red Loader and the two red Goals.

Every turn is made on the inertial sensor and is meant to end within 1 degree of its heading. After each one the brain
log has a line `[LemLib] turn finished heading=... error=... deg`; it is a warning when the error is over
1 degree.

## Settings

| Where | Setting | Meaning |
|---|---|---|
| `include/robot/robot_mode.hpp` | `ACTIVE_ROBOT 1` | Build for Robot One |
| `src/main.cpp`, near the top | `robot_one_routine_number = 6` | Which autonomous runs. 6 is the Skills run; 1 to 5 are other routines |
| `project.pros` | name `BATMAN Skills`, slot 1 | What the program is called on the brain, and where it goes |

## Changing the run

The run is `own_skills_routine` in `src/main.cpp`: one robot action per step, in order, between the
`// BEGIN own_skills_routine` and `// END own_skills_routine` lines.

`static/skills_route.txt` holds the same run as plain text, one step per line, with every kind of step
explained at the top of the file. It is the file the simulator plays, so a change can be tried in the
simulator first.

The C++ steps are written out from that text file by a script that is not in this repository. On a copy from
GitHub, change a step in `src/main.cpp` by hand, make the same change in the text file, then build and upload.

## What is in the folder

| Path | |
|---|---|
| `src/main.cpp` | Driver control, the autonomous routines and `own_skills_routine` |
| `static/skills_route.txt` | The Skills run as text |
| `src/autonomous/` | The route's helpers: waiting for a load at the Loader, and the distance-sensor checks |
| `src/`, `include/` | The drivetrain, odometry, lift, claw, intake and controller code |
| `firmware/` | The PROS and LemLib libraries |
| `project.pros` | The PROS project settings |

## Not measured yet

- **Turns.** The turn gains in `src/main.cpp` and the slow finishing turn in `src/drivetrain/drivetrain.cpp`
  have not been tuned on the robot. If the log shows turns ending more than 1 degree off, or a turn rocks
  back and forth at its end, those are the numbers to change. The code trusts the inertial sensor: let the
  robot stand still while it calibrates, and check that a full turn by hand reads 360 degrees.
- **Waiting at the Loader.** The robot waits until the intake motor shows a load going through. The
  thresholds in `src/autonomous/load_wait.cpp` are estimates. Each visit writes a `[load]` line to the brain
  log to set them from.
- **Distance sensors.** The run reads the front and left distance sensors at each Loader visit and only
  writes what it read to the brain log (`[wall ...]` lines). It does not steer by them. The sensor positions
  in `src/autonomous/wall_check.cpp` have not been measured.
