# Kinetic dashboard (laptop app)

Kinetic shows what the robot is doing, live, over the robot's Wi-Fi. It is for practice and the pit.
**Never during a match** (rules R704 and R904): see [Competition mode](#competition-mode).
The robot behaves the same with or without the laptop. The Driver Station is always the emergency stop.

Our code is checked against Kinetic **1.9.24** (`DashboardSetup.CHECKED_KINETIC_VERSION`). Kinetic's own guides are in its **Help** menu.

**Contents**

* [Our Kinetic code](#our-kinetic-code)
* [What the robot sends](#what-the-robot-sends)
* [Team layout](#team-layout)
* [Tunables](#tunables)
* [Flywheel PIDF](#flywheel-pidf)
* [Shot table with the Shooter Tuner](#shot-table-with-the-shooter-tuner)
* [Mechanism Tuning](#mechanism-tuning)
* [Kinetic Drive Tuning](#kinetic-drive-tuning)
* [Hubs card](#hubs-card)
* [Printed controller sheet](#printed-controller-sheet)
* [Logs](#logs)
* [Checklists on the Test Day page](#checklists-on-the-test-day-page)
* [Competition mode](#competition-mode)
* [After a Kinetic update](#after-a-kinetic-update)
* [Kinetic checks to do later](#kinetic-checks-to-do-later)

## Our Kinetic code

Folder `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/`. It never throws into robot code and does nothing in competition mode.

| File | What it does |
|---|---|
| `DashboardSetup` | Runs once at robot app start: field frame, robot outline, tunables, controller labels, route and alliance choosers. |
| `DashboardHooks` | Every value our code sends. |
| `RouteMenuSync`, `AutoPlan` | The route dropdown, the alliance chip and the route drawn on the **Field** card. |
| `ControlLabels` | The gamepad labels (same words as [`CONTROLS.md`](CONTROLS.md)). |
| `EventLog` | Event lines for the Kinetic log. |
| `RobotDrawings`, `LimelightInputs` | The shot, gate and shovel drawings; the camera values. |

Never edit `TeamCode/src/main/java/com/kinetic/`: it is Kinetic's own copy.

## What the robot sends

| Topic | What it is | Sent by |
|---|---|---|
| `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` | loop time (ms, Hz) | OpModes that drive or shoot |
| `Robot/Status`, `Robot/StatusLevel` | ok / info / warn / error | app start, main OpModes |
| `Robot/HeadingDeg` | heading (deg, counter-clockwise +) | Manual TeleOp, pose OpModes |
| `Field/Robot`, `Robot/Velocity` | pose (in, Pedro frame) and speed | BioBuzzRobot, Auto Route Picker |
| `Field/Start`, `Field/Target`, `Field/Path`, `Field/Auto`, `Field/AutoStep` | start, target (dashed outline), path, route plan, step running now | Auto Route Picker, auto-score |
| `Auto/Route`, `Match/Alliance` | route dropdown and **Red / Blue** chip; laptop and gamepad can both change them, the last change wins | app start, Auto Route Picker INIT |
| `Auto/Set`, `Title`, `Placement`, `Park`, `Errors`, `Warnings` | route menu text | Auto Route Picker INIT |
| `Drive/Mode`, `Drive/Mode request` | `field` / `robot`, and the laptop's request | BioBuzzRobot |
| `Drive/Reset heading` | the **Drive mode** card's button: same as holding View. Refused while the robot drives itself | BioBuzzRobot |
| `Field/Shot` | shooting line, range band and HIVE keep-out while auto-score plans | BioBuzzRobot |
| `Gate and shovel/State` | commanded angles of the two arms, drawn on the **Drive** tab | BioBuzzRobot, Auto Route Picker |
| `Drive/<wheel>/power` | wheel power (-1 to 1) | Manual TeleOp |
| `Shooter/TargetTps`, `VelocityTps`, `AtSpeed` | flywheel target and speed (ticks/s) | every OpMode with the flywheel |
| `Shooter/Shots` | POLLEN launched since INIT, counted from flywheel dips (an estimate: there is no ball sensor) | every OpMode with the flywheel |
| `Shooter/RangeIn` | ball exit to aim point (in): the shot table's range | Shooter Tuner, BioBuzzRobot |
| `Shooter Tuner/...`, `Shooter/Record row` | sliders, switch and button | Shooter Tuner |
| `Limelight/...`, `Field/Limelight` | target, tags, latency, camera pose. `rangeIn` is the floor distance to the nearest tag; no number until a tag is seen | OpModes that read the camera |
| `Kinetic/Controls/<OpMode>` | gamepad labels | app start |
| marks `Auto step 3`, `Auto done`, `Shot 2` | labeled ticks on the graphs | Auto Route Picker, flywheel OpModes |

Kinetic itself sends the battery, telemetry, Limelight stream and robot size. **Game piece** cards stay empty: we have no ball sensor.

## Team layout

The layout ships in the app (`TeamCode/src/main/assets/kinetic/layout.json`).
**Get it on a laptop:** connect, **File**, **Download from robot…** (Ctrl+D), **Full reload**. Repeat after a new APK changes the layout.

| Tab | Opens with | Main card |
|---|---|---|
| **Pit** | no OpMode | Robot status |
| **Route** | Auto Route Picker, INIT | Field with the picked route |
| **Auto** | Auto Route Picker, PLAY | Field with the route and a trail |
| **TeleOp** | a TeleOp | Field, Range, Drive mode |
| **Flywheel** | Shooter Tuner | Flywheel tuner |
| **Shot table** | by hand | Shot table |
| **Vision** | Limelight Diagnostic | Limelight stream |
| **Drive** | Pedro Pose Live, Pinpoint Live, path tests | Field with a trail |
| **Health** | 00 Robot Check | Hubs |
| **Testing** | other test OpModes | Driver Station lines |

To change it: edit in Kinetic, **File**, **Save a copy as a file…**, copy that file over `layout.json`. `KineticLayoutTest` checks the 16 x 9 grid, the 4 card sizes and the topics.

## Tunables

The **Tunables** page lists only the values we tune on the field (at most 90). Every other setting is a fixed number in `config/`: change it in the code and deploy.
To make a value live, take `final` off it and give it a `@KineticTunable` line with units and a range.

| Group | What to tune there |
|---|---|
| `Shooter` | shot table, flywheel PIDF, at-speed window, feeder powers, volley end |
| `Gate`, `Shovel` | servo angles and times, FLOWER collect distances, wiggles and powers |
| `Vision` | where the camera is and its distance scale |
| `CameraServo`, `Driving` | aim and drive gains, slow mode |
| `Auto`, `Checker`, `Run` | plan speeds and times, shooting distance, time margin |
| `AutoShoot`, `Positioning` | shooting cone, settle time, pre-spin, arc |

* Kinetic refuses a value outside its range, so a single live value can never stop an OpMode at INIT. A rule **between two** settings still can: the INIT message names both.
* Values with a lock are read only at INIT. Change them between OpModes.
* Values under `Auto`, `Checker`, `Gate.OPEN_SEC` and the `Shovel.COLLECT_*` numbers change the planned auto times: redraw the routes (`tools/render-autos.sh`).
* `Shovel.VERSION` must match the shovel on the robot (`CURRENT` or `V2`). With `V2` the fixed `V2_*` numbers in the code are used.

**Save on robot** keeps values on the robot. They apply at every start, **even in competition mode**, until reverted. Keep the code the truth:

1. **Snapshot…** lists every robot value that differs from the code.
2. **Write to code…**: check each before/after, then write.
3. [Build and deploy](../README.md#build-and-deploy), commit.
4. **Revert all**. Filter **Saved on robot**: it must be empty.

## Flywheel PIDF

1. Robot on blocks. "Shooter Tuner", PLAY, press **A** (flywheel on).
2. **Flywheel** tab, **Flywheel tuner**: change one of the 4 `FLYWHEEL_PIDF` gains at a time and watch the spin-up. A new gain works on the next loop.
3. Good gains: **Save on robot**, then **Write to code** at the end of the day ([Tunables](#tunables)).

## Shot table with the Shooter Tuner

Only when you redo the shot table (`Shooter.SHOT_TABLE`, rows `{range in, speed ticks/s}`).

1. "Shooter Tuner", PLAY, press **A**. Set the range to the tape number (D-pad left / right, or the **Range (in)** slider).
2. Find the lowest speed that scores (D-pad up / down, or the **Speed (tps)** slider).
3. **Shot table** tab: **Record row** (flywheel on). Same as **Y** on the gamepad.
4. **Send live**, then INIT again. At the end of the day **Save on robot** and **Write to code**.

## Mechanism Tuning

"Kinetic Mechanism Tuning" is run by the **Mechanisms** page. It can measure the flywheel without changing our code.
**Never press Save to make a Kinetic flywheel class.** Our `Launcher` uses the hub's own speed control, and the two must never run on one motor.

## Kinetic Drive Tuning

"Kinetic Drive Tuning" is run by the **Drive Tuning** page. Our drive numbers are in `pedro/Constants.java`, measured with Pedro's own tuners.

1. First: "00 Robot Check" shows 0 FAIL, and "Pedro Pose Live" shows the right signs (forward: x up; left: y up; turn left: heading up).
2. Run **Measure only** and compare with `pedro/Constants.java`. Do not replace the Pinpoint pod offsets without comparing.
3. Commit before you apply anything. Then run both "Pedro Path Test" OpModes. Worse? Go back to the commit.
4. Charged battery (12.0 V), clear floor, one person at **STOP**.

## Hubs card

**Hardware** page, **Hubs**: volts, current, temperature, firmware and warnings of both hubs.

* Reading the hubs costs loop time: leave the page when you are done.
* Firmware **!** mark: a mentor updates the hubs with REV Hardware Client.
* The status bar **fault chip** only shows things: Kinetic never stops our OpModes.

## Printed controller sheet

1. INIT "BioBuzzRobot".
2. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**.
3. **Export PNG** (Theme **Print**, **Both side by side**, **Binding table** on).

Change the words in `ControlLabels.java` and [`CONTROLS.md`](CONTROLS.md) together.

## Logs

**Logs & Recordings**, **Robot log**. To review a match: in the pit, USB cable to the Control Hub, source **USB: device files**, open the match log in `FIRST/matchlogs`.
**Vision** page: look only. **Never press Switch**: our code needs pipeline 0.

## Checklists on the Test Day page

**Test Day** turns a Markdown file with `- [ ]` boxes into a checklist. Click **Open…** and pick:

* [`docs/AUTOS.md`](AUTOS.md#new-auto-test-checklist): the new-auto test checklist;
* this file: [Kinetic checks to do later](#kinetic-checks-to-do-later);
* [`README.md`](../README.md#before-an-event): the steps before an event.

Do not press **Create a starter checklist**: Test Day would open that generic file every time.

## Competition mode

Only the Driver Station may be on the robot's Wi-Fi during a match (R704). Gamepads must be cabled (R904).

* Run "Kinetic Competition Mode" before an event ([steps](../README.md#before-an-event)). While the link is on, the INIT screens show `Kinetic link ON: run Competition Mode`.
* An INIT line `Built with uncommitted changes (main@...)` means the app holds code that is not in git. It does not stop the OpMode. Commit, then install again.
* Values **saved on the robot** still apply in competition mode: write them to code first.

## After a Kinetic update

`KineticVersionTest` fails on purpose when the library copy changes. Then:

1. Read Kinetic's changelog. Update only with the app (**Settings**, **About**, **Robot library**), never on a match day.
2. Build with JDK 17 ([Build and deploy](../README.md#build-and-deploy)) and run `./gradlew :TeamCode:testDebugUnitTest`. Only `KineticVersionTest` may fail.
3. If the library now sends a topic ours sends too, use the library's. Check that competition mode still turns every call off.
4. INIT "BioBuzzRobot", "Auto Route Picker" and "Manual TeleOp": no new warning.
5. Change `DashboardSetup.CHECKED_KINETIC_VERSION` and the version at the top of this file. Run the tests again. Commit.

## Kinetic checks to do later

Not yet checked on our robot with 1.9.24. Robot on blocks, one person at **STOP**, no POLLEN unless a box says so.

- [ ] **K1** Download the layout ([Team layout](#team-layout)). You should see 10 tabs and live telemetry.
- [ ] **K2** **Tunables** page: at most 90 values, each with a unit or a description. **Saved on robot** is empty.
- [ ] **K3** "Manual TeleOp", PLAY, move the left stick: **Wheels** (Drive tab) follows the stick. Loop time ____ ms.
- [ ] **K4** "Shooter Tuner", PLAY, press **A**: the **Flywheel tuner** shows target, speed and 4 gains.
- [ ] **K5** **Shot table** tab, **Record row**: the row shows on the laptop and the Driver Station. Then **Revert**.
- [ ] **K6** Feed 3 POLLEN one at a time (nobody in front): `Shooter/Shots` goes 1, 2, 3, with a mark on each speed dip.
- [ ] **K7** "Auto Route Picker", INIT: change the route and the alliance on the laptop, then on the gamepad. Both follow; the Field card draws the route.
- [ ] **K8** PLAY a short route: marks `Auto step 1`, `Auto step 2` ... `Auto done` on the recording, in order.
- [ ] **K9** "BioBuzzRobot", PLAY: press Menu, then the **Drive mode** card. The card follows Menu, the robot follows the card. The next run starts robot-centric. In field-centric click **Reset heading**: two blips, and stick up is the robot's front now.
- [ ] **K10** Hold RT with the camera on the UP cell: the **Field** card draws the shooting line; the **Drive** tab shows the gate and shovel move.
- [ ] **K11** **Controllers** page: labels **From robot**, the same as [`CONTROLS.md`](CONTROLS.md).
- [ ] **K12** **Hardware** page: both hubs within 0.5 V of the battery, no **!** mark; Pinpoint on I2C bus 3; the Limelight listed.
- [ ] **K13** **Vision** page: temperature ____ °C, fps ____, pipeline 0.
- [ ] **K14** INIT each main OpMode: its tab opens by itself and no card is empty, cut off or needs scrolling at 1366 x 768. Exceptions ____ .
- [ ] **K15** Optional: **3D Field**, **Import CAD**, a point named `Camera` on the lens, **Align and save**. Then `Robot3dCameraTest` runs and passes (lens within 0.5 in).
- [ ] **K16** Gamepads (new in 1.9.17), "BioBuzzRobot": the Driver Station gamepad drives, rumbles and shows the alliance light, with competition mode off and on. Laptop gamepad: turn off the laptop's Wi-Fi while a stick is held, and the wheels stop.
