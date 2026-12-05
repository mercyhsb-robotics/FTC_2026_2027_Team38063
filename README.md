# Team 38063 BIOBUZZ robot code (FTC 2026-27)

Robot code for our goBILDA StarterBot (converted to mecanum wheels) in the FIRST Tech Challenge game **BIOBUZZ**.
It uses the FTC SDK, Pedro Pathing with a goBILDA Pinpoint for odometry, and a Limelight 3A camera.
The intake is at the front. The shooter (a flywheel and a feeder servo) and the camera face the back.

**New here? Read [`docs/START_HERE.md`](docs/START_HERE.md) first** (match day, before an event, build and deploy, problems).
Still to test (the autos and the Kinetic app): [`docs/TEST_DAY.md`](docs/TEST_DAY.md).
The autonomous routes and their pictures: [`docs/AUTOS.md`](docs/AUTOS.md) and [`docs/autos/index.html`](docs/autos/index.html).
The Kinetic laptop dashboard (what the robot sends, tuning, competition mode, updating Kinetic): [`docs/KINETIC.md`](docs/KINETIC.md).

## OpModes on the Driver Station

| OpMode | Group | What it is for |
|---|---|---|
| BioBuzzRobot | 0 Competition | **The competition TeleOp: use this in matches.** Hold D-pad up to auto-aim and shoot, hold D-pad down to park, Menu switches field/robot-centric. The Auto Route Picker picks it after AUTO. |
| 00 Robot Check | 1 Start here | A guided test of every part, robot on blocks. Run it after a change to a part or a cable. |
| Pinpoint Live, Pedro Pose Live | 1 Start here | Show what the odometry counts while you push the robot. Motors stay off. |
| Auto Route Picker | 2 Autonomous | **The way to run an auto.** Pick one of the 36 routes and the alliance at INIT. |
| Manual TeleOp | 3 Backup | The backup TeleOp: drive, aim and shoot by hand (no camera, no odometry). Only when BioBuzzRobot cannot run. |
| Limelight Diagnostic, Shooter Tuner | AutoShoot | Check the camera; build the shot table. |
| PedroPathingAuto_Forward, _Strafe | Autonomous | Pedro path tests. They stop if a leg takes over 6 s or the robot gets 60 in from its start. |
| Kinetic Device Tester | Kinetic | Used only by the Kinetic laptop app (Hardware page). |
| Kinetic Drive Tuning | Kinetic | Used only by the Kinetic laptop app (Drive Tuning page). Practice only ([`docs/KINETIC.md`](docs/KINETIC.md#kinetic-drive-tuning)). |
| Kinetic Mechanism Tuning | Kinetic | Used only by the Kinetic laptop app (Mechanisms page). Practice only; never **Save** a Kinetic flywheel class ([`docs/KINETIC.md`](docs/KINETIC.md#mechanisms-page-and-kinetic-mechanism-tuning)). |
| Kinetic Competition Mode | Kinetic | Turns the Kinetic laptop link off (or on) for an event: PLAY switches it. Run it before every event ([`docs/START_HERE.md`](docs/START_HERE.md#before-an-event)). |

The Pedro tuners are a web page, not a list item: `http://192.168.43.1:10158` on the robot's Wi-Fi (only after a change to the wheels, pods or weight).

**Buttons:** every OpMode's buttons are in [`docs/CONTROLS.md`](docs/CONTROLS.md).
BioBuzzRobot: D-pad up = auto-score, D-pad down = park, right trigger = shoot, right bumper = intake, left bumper = slow, Y / B / A / X = reverse, Menu = field/robot-centric.
Manual TeleOp (backup): the same RT, RB, LB and Y / B / A / X; D-pad = shoot speed.

## Where the numbers live

All files are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/`. How to change one: [`docs/START_HERE.md`](docs/START_HERE.md#change-a-number).

| To change | File |
|---|---|
| How the robot behaves: sizes (`Robot`), shooter and shot table (`Shooter`), camera mount (`Vision`), camera steering (`CameraServo`), driving feel (`Driving`), intake powers (`IntakePower`), auto timings (`Auto`) | `BioBuzzConstants.java` |
| A gamepad button | `Controls.java` |
| A Driver Station device name | `HardwareNames.java` (only if the robot configuration changes) |
| Game rules and field sizes (a mentor, only after a Q&A or a test on a real HIVE) | `GameRules.java`, `FieldGeometry.java` |
| Advanced, ask a mentor: auto-aim, park, positioning, route checker, Robot Check | `AutoAimSettings.java`, `AutoPlanning.java`, `DiagnosticsSettings.java` |
| Pedro drive tuning (written by the tuners) | `pedro/Constants.java` |

## Folders

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  config/       every setting (table above), plus the check that runs at INIT
  opmodes/      the Driver Station programs: teleop/, auto/, diagnostics/ (pathtests/ = Pedro path tests)
  subsystems/   the robot parts: Launcher, Intake, MecanumDrive
  hardware/     wrappers for the Limelight, Pedro, the hub gyro and the gamepad buttons
  logic/        plain Java, tested on a laptop: geometry, field, vision, position, shooting,
                driving, input (button presses), robotcheck, routes (autonomous routes as data), run (route runner), render (route pictures)
  dashboard/    hooks for the Kinetic laptop app (docs/KINETIC.md)
  pedro/        Pedro Pathing settings and tuners
TeamCode/src/main/java/com/kinetic/   Kinetic dashboard library (copied in: do not edit)
TeamCode/src/test/                    unit tests
docs/           guides; docs/autos/ = route pictures (generated: do not edit); docs/limelight/ = camera pipeline backup
robot-config/   the robot configuration that worked on the robot (with imu and limelight); the name table is in START_HERE
tools/          scripts that draw the route pictures and search start poses
doc/legal/      FTC SDK licence notices
```

## Build and test

```bash
./gradlew :TeamCode:assembleDebug        # build the robot app (use JDK 17)
./gradlew :TeamCode:testDebugUnitTest    # run the unit tests on a laptop, no robot needed
tools/render-autos.sh                    # redraw docs/autos after changing a route (tools\render-autos.bat on Windows)
```

To install the app on the robot: [`docs/START_HERE.md`](docs/START_HERE.md#build-and-deploy).

## Licence

The FTC SDK (`FtcRobotController`) is © FIRST under the licence in [`LICENSE`](LICENSE). Sound and LEGO licence notices are in `doc/legal/`.
