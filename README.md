# Team 38063 BIOBUZZ robot code (FTC 2026-27)

Robot code for our goBILDA StarterBot (converted to mecanum wheels) in the FIRST Tech Challenge game **BIOBUZZ**.
It uses the FTC SDK, Pedro Pathing with a goBILDA Pinpoint for odometry, and a Limelight 3A camera.
The intake is at the front. The shooter (a flywheel and a feeder servo) and the camera face the back.

**New here? Read [`docs/START_HERE.md`](docs/START_HERE.md) first.** Test day tick list: [`docs/TEST_DAY.md`](docs/TEST_DAY.md) (section 4: the order to test the autos).
The autonomous routes and their pictures: [`docs/AUTOS.md`](docs/AUTOS.md) and [`docs/autos/index.html`](docs/autos/index.html).
The Kinetic laptop dashboard (what the robot sends, tuning, competition mode, updating Kinetic): [`docs/KINETIC.md`](docs/KINETIC.md).

## OpModes on the Driver Station

| OpMode | Group | What it is for |
|---|---|---|
| Manual TeleOp | 0 Competition | **Use at competition.** Drive, aim and shoot by hand. |
| 00 Robot Check | 1 Start here | A guided test of every part. Run it first, robot on blocks. |
| Pinpoint Live, Pedro Pose Live | 1 Start here | Show what the odometry counts while you push the robot. Motors stay off. |
| Auto Route Picker | 2 Autonomous | **The way to run an auto.** Pick a route and the alliance at INIT. |
| BioBuzzRobot | AutoShoot | Test TeleOp: hold D-pad up to auto-aim and shoot, hold D-pad down to park, Menu switches field/robot-centric. |
| Limelight Diagnostic, Shooter Tuner | AutoShoot | Check the camera; build the shot table. |
| PedroPathingAuto_Forward, _Strafe | Autonomous | Pedro path tests. They stop if a leg takes over 6 s or the robot gets 60 in from its start. |
| Kinetic Device Tester | Kinetic | Used only by the Kinetic laptop app (Hardware page). |
| Kinetic Drive Tuning | Kinetic | Used only by the Kinetic laptop app (Drive Tuning page). Practice only ([`docs/KINETIC.md`](docs/KINETIC.md#kinetic-drive-tuning)). |
| Kinetic Mechanism Tuning | Kinetic | Used only by the Kinetic laptop app (Mechanisms page). Practice only; never **Save** a Kinetic flywheel class ([`docs/KINETIC.md`](docs/KINETIC.md#new-in-kinetic-16)). |
| Kinetic Competition Mode | Kinetic | Turns the Kinetic laptop link off (or on) for an event: PLAY switches it. Run it before every event ([`docs/KINETIC.md`](docs/KINETIC.md#competition-mode)). |

The Pedro tuners are a web page, not a list item: `http://192.168.43.1:10158` on the robot's Wi-Fi.

**Buttons:** every OpMode's buttons are in [`docs/CONTROLS.md`](docs/CONTROLS.md).
Manual TeleOp: right trigger = shoot, right bumper = intake, left bumper = slow, Y / B / A / X = reverse.
BioBuzzRobot: RT, RB and Y / B / A / X as in Manual; D-pad up = auto-score, Menu = park, and the other D-pad buttons are different.

## Where the numbers live

All files are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/`.

| To change | File |
|---|---|
| How the robot behaves (sizes, shooter, camera mount, driving feel, intake powers, auto timings) | `BioBuzzConstants.java` |
| A gamepad button | `Controls.java` |
| A Driver Station device name | `HardwareNames.java` (only if the robot configuration changes) |
| Game rules and field sizes (a mentor, only after a Q&A or a test on a real HIVE) | `GameRules.java`, `FieldGeometry.java` |
| Advanced (ask a mentor) | `AutoAimSettings.java`, `AutoPlanning.java`, `DiagnosticsSettings.java` |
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

## Licence

The FTC SDK (`FtcRobotController`) is © FIRST under the licence in [`LICENSE`](LICENSE). Sound and LEGO licence notices are in `doc/legal/`.
