# Kinetic dashboard (laptop app)

Kinetic is a laptop app that shows what the robot is doing, live, over the robot's Wi-Fi. It is for practice, test days and the pit.
**Never during a match** (rules R704 and R904): see [Competition mode](#competition-mode).
The robot behaves the same with or without the laptop. The Driver Station is always the emergency stop.

Checked against Kinetic **1.6.0** (`DashboardSetup.CHECKED_KINETIC_VERSION`). The Kinetic guides are in its **Help** menu.
Never press **Update Kinetic in this project** on a test day. Library updates follow [After a Kinetic update](#after-a-kinetic-update), then set `CHECKED_KINETIC_VERSION` to the new version.
What 1.6 adds for this robot: [New in Kinetic 1.6](#new-in-kinetic-16). What 1.5 added: [New in Kinetic 1.5](#new-in-kinetic-15). Nothing from 1.5 or 1.6 has been run on our robot yet.

Our Kinetic code is in 3 files plus the settings files:

| File | What it does |
|---|---|
| [`dashboard/DashboardSetup.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/DashboardSetup.java) | Runs once when the robot app starts: field frame (Pedro), robot size, the 8 `config/` classes for tuning, the controller labels. |
| [`dashboard/DashboardHooks.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/DashboardHooks.java) | Every value our code sends, each with a **role** so the app's cards find it. `loopTick()` calls `Kinetic.loop()` (loop time). |
| [`dashboard/ControlLabels.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/ControlLabels.java) | The gamepad labels for the app's **Controllers** page (same text as [`CONTROLS.md`](CONTROLS.md)). |
| `config/*.java` | `@KineticTunable` lines give a setting its units, its allowed range, or a lock (below). |

Never edit `TeamCode/src/main/java/com/kinetic/`: it is Kinetic's own copy (see [After a Kinetic update](#after-a-kinetic-update)).

## What the robot sends

A **role** tells the app what a value means ("loop time", "heading"), so a card finds it under any name.
The robot keeps the last value of every topic until the robot app restarts, so a card filled by one OpMode stays filled in the next (also after the laptop reconnects).

| Topic | Role (units) | Sent by | Cards that read it |
|---|---|---|---|
| `Robot/LoopMs` | loopTime (ms): the mean loop time, once a second in INIT and PLAY | the Kinetic library. "Manual TeleOp", "Auto Route Picker", "BioBuzzRobot" (INIT and PLAY), "Shooter Tuner", "Pedro Pose Live", "PedroPathingAuto_Forward" and "PedroPathingAuto_Strafe" (PLAY) call `Kinetic.loop()` every loop (`DashboardHooks.loopTick()`). Other OpModes are timed from `telemetry.update()`, which the SDK already calls after every loop, so do not also call it in `loop()` without `DashboardHooks.loopTick()` (the loop time would read about half) | **Loop time**, **Robot status** |
| `Robot/LoopMsP95`, `Robot/LoopMsMax`, `Robot/LoopHz` | ms, ms, Hz: 95 of 100 loops were this fast or faster; the slowest loop; loops per second | the Kinetic library, with `Robot/LoopMs` | **Loop time** card (**Hardware** page) |
| `Robot/Status`, `Robot/StatusLevel` | status, statusLevel (ok / info / warn / error) | "Manual TeleOp", "Auto Route Picker", "BioBuzzRobot" and "Shooter Tuner", only when something changes | **Robot status**, **Readouts**, status bar |
| `Robot/HeadingDeg` | heading (deg, counter-clockwise +) | "Manual TeleOp": the IMU heading from the driver's zero. Pose OpModes: the field heading | **Heading**, **Readouts** |
| `Field/Robot` | robot pose (in, Pedro frame) with the tags that corrected it (Auto Route Picker: always 0, odometry only) | "Auto Route Picker" after PLAY, "BioBuzzRobot" | **Field**, **Position** |
| `Robot/Velocity` | chassisSpeeds (in/s, in/s, rad/s; field frame) | with `Field/Robot` | **Speed** |
| `Field/Start`, `Field/Target`, `Field/Path` | poses and paths (in) | "Auto Route Picker" INIT (start pose); Pedro moves; auto-score | **Field** |
| `Field/Auto`, `Field/AutoStep` | route plan, step running now | "Auto Route Picker" | **Field** |
| `Auto/Route`, `Auto/Alliance` | choosers | "Auto Route Picker" INIT | **Auto choices** |
| `Drive/frontLeft/power` and 3 more | wheelPower (-1 to 1; + = pushes forward) | `MecanumDrive` ("Manual TeleOp") | **Drive** |
| `Shooter/TargetTps`, `Shooter/VelocityTps`, `Shooter/AtSpeed` | setpoint, measured (ticks/s), atTarget; mechanism "Shooter" | `Launcher.velocity()`: every OpMode with the flywheel, after PLAY | **Mechanisms**, **Target vs. actual**, **At speed**, **Flywheel tuner**, **Shot table** |
| `Shooter/RangeIn` | targetRange (in) | "Shooter Tuner" (its range setting) | **Shot table** |
| `Shooter/Shots` | launchCount (POLLEN, element `pollen`): POLLEN launched since INIT, never goes down. An estimate: a speed dip while the feeder runs (no ball sensor), only when it changes | `Launcher.velocity()`: every OpMode with the flywheel | **Practice Match** (tip assist, robot events), shot log **Add a row per launch** |
| `Limelight/valid`, `tagCount`, `tags`, `tagId`, `tx`, `ty`, `ta`, `rangeIn`, `ageMs`, `fps`, `status` | vision roles (deg, %, in, ms, Hz) | `LimelightVision.read()` | **Target in view**, **Tags seen**, **Limelight**, Camera marker |
| `Shooter Tuner/Speed (tps)`, `Shooter Tuner/Range (in)` | laptop sliders (0 to 2800 ticks/s, 0 to 144 in) | "Shooter Tuner" | **Setpoints** |
| `Shooter Tuner/Flywheel on`, `Shooter Tuner/Record row`, `Shooter/Record row` | laptop switch and buttons | "Shooter Tuner" | **Robot buttons**, **Commands**, **Shot table** |
| `Kinetic/Controls/<OpMode>` | controlMap | robot app start | **Controllers** page |

`Limelight/rangeIn` is the floor (horizontal) distance to the nearest tag, not the straight-line distance.
Kinetic itself sends the battery (`Robot/Battery`), the loop time (above), the telemetry, and the Limelight camera stream.
With the hardware monitor on it also sends the hub readings (`HW/<hub>/...`, see [New in Kinetic 1.5](#new-in-kinetic-15)). In competition mode it sends none of them.

**Field robot box.** Kinetic draws the robot (`Robot.WIDTH_IN` x `Robot.LENGTH_IN`) centered on the pose. Our pose is the rotation center, which is not the middle of the robot, so the box is drawn about 0.24 in too far back.

## The default tabs: which card reads what

Kinetic 1.5 makes the same 5 tabs as 1.4. Each card finds its data by role.

| Tab | Card | Our data |
|---|---|---|
| Setup | **Robot status** | status line, loop time, and "Dashboard data: N of M found" with **What's missing?** |
| Setup | **Readouts** | Status, Heading, Position, Tags seen, Target in view (Game piece: see below) |
| Setup | **Loop time** | `Robot/LoopMs` (sent by the Kinetic library) |
| Setup | **Robot buttons**, **Auto choices** | Shooter Tuner buttons; route and alliance of "Auto Route Picker" |
| Setup, Autonomous | **Camera** | the Limelight stream (when `limelight` is in the robot configuration) |
| Autonomous | **Field**, **Heading**, **Speed**, **Position**, **Target in view** | pose, heading, velocity, Limelight |
| TeleOp | **Field**, **Heading**, **Target in view** | as on Autonomous |
| TeleOp | **Drive** | the 4 wheel powers ("Manual TeleOp") |
| TeleOp | **Mechanisms** | the "Shooter" dial |
| Testing | **Commands**, **Setpoints**, **Tunables**, **Target vs. actual** | Shooter Tuner buttons and sliders; the `config/` settings; shooter target vs. measured |
| Tuning | **Flywheel tuner**, **At speed**, **Limelight**, **Shot table** | added by Kinetic because the robot sends a shooter, an at-speed flag, `Limelight/` values and `SHOT_TABLE` |

**Old layout?** Kinetic never redraws tabs you already have. Take the note **New default tabs**, **See them…**, **Open as a new layout**.
Or **File**, **Open the default tabs as a new layout**.
The 1.5 robot health cards are on the **Hardware** page, not on the default tabs (see [New in Kinetic 1.5](#new-in-kinetic-15)).

## Cards that stay missing, and why

- **Game piece** (Autonomous, TeleOp, Readouts): **always missing**. The robot has no sensor that sees a POLLEN.
  The route planner's POLLEN count is a guess, so we do not send it as LOADED / EMPTY. Add it only if a beam-break sensor is added.
- Missing until the OpMode that sends it has run since the robot app started:
  - **Robot buttons**, **Commands**, **Setpoints**: "Shooter Tuner".
  - **Drive**: "Manual TeleOp" after PLAY.
  - **Mechanisms**, **Target vs. actual**, **At speed**: any shooter OpMode after PLAY.
  - **Auto choices**: "Auto Route Picker" INIT.
  - **Position**, **Speed**: "Auto Route Picker" (INIT sends the start pose, PLAY the live pose) or "BioBuzzRobot".
  - **Camera**: `limelight` must be in the active robot configuration.

So after "Auto Route Picker" (INIT), "Shooter Tuner" (flywheel on) and "Manual TeleOp" (PLAY, drive a little), only Game piece should be missing.

## New in Kinetic 1.6

None of this has been run on our robot yet.

- **Launch count.** Our code now sends `Shooter/Shots` (role launchCount, see [What the robot sends](#what-the-robot-sends)). The **Practice Match** page and the shot log's **Add a row per launch** follow it.
  It counts a speed dip while the feeder runs, the same way auto-shoot counts a volley, so a dip without a ball can count. Check it with TEST_DAY 2.11.9.
- **No held count, no score count.** We have no POLLEN sensor and no tip sensor, so we send no `heldCount` and no `scoreCount`. Practice Match shows no held count, and the tip assist counts only the shot log's **Into CELL** rows.
- **Mechanisms page and "Kinetic Mechanism Tuning"** (TeleOp, group "Kinetic"). The page's tests can measure the flywheel (kS, kV, kA) without changing our code. Practice and pit only.
  Do **not** press **Save** to make a Kinetic flywheel class: our `Launcher` uses the hub's own speed control (`setVelocity` with the 4 `FLYWHEEL_PIDF` gains), and the two must never run on one motor. Keep tuning with the **Flywheel tuner** ([Tune the flywheel PIDF](#tune-the-flywheel-pidf)). Changing that is a mentor decision.
- **Version check.** `CHECKED_KINETIC_VERSION` is 1.6.0.

## New in Kinetic 1.5

None of this has been run on our robot yet. Treat every hub warning as advice until we have checked it on our robot.

- **Loop time.** The library times the loop now. Our 7 OpModes in the `Robot/LoopMs` row above call `Kinetic.loop()` once per loop (in `DashboardHooks.loopTick()`); our code no longer sends `Robot/LoopMs` itself.
- **Hardware page, Robot health.** 3 new cards:
  - **Hubs**: one row per hub (Control Hub and Expansion Hub): input voltage (and the lowest since INIT), current, temperature, **Firmware**, **Bulk reads**, and the SDK's **Hub warnings**.
  - **Link and power**: the laptop link round trip (Kinetic's own link, not the Driver Station's), with the battery and hub volts.
  - **Loop time**: mean, 95th percentile, slowest, loops per second.
- **Hub health widget.** **Add widget**, **Hub health** puts the same hub readings on a dashboard tab.
- **Hub readings cost loop time.** Kinetic reads the hubs while the hardware monitor is on (off at start), and while a **Hubs** card or **Hub health** widget is on screen with **Live hub readings** on (on at start: **Settings**, **Network**, **Robot health**, **Read hub health automatically**). For a loop time: hardware monitor off, **Hardware** page closed, no **Hub health** widget on the tab. Never in competition mode.
- **Fault chip.** The status bar shows the newest fault on every page: **Possible brownout** (a hub input fell to 9 V or less), **Hub not responding**, **Over-current**, **Test stopped**.
  Click it for the Hubs card; **Clear** it there. It only shows things: Kinetic never stops our OpModes.
- **Device Tester.** A **Current limit** (0.1 to 15 A, 8 A at the start) and a guard. A brownout sign or a hub that stops answering stops everything; a motor above the limit for 0.3 s, or stalled, is turned off.
  A red banner says why. Fix the cause, then press **Clear**.
- **Robot log over Wi-Fi.** **Logs & Recordings**, **Robot log**, source **Wi-Fi: whole log** or **Wi-Fi: robot files**.
  To review a match: in the pit, USB data cable to the Control Hub, source **USB: device files**, open the match log in `FIRST/matchlogs`. Only the Driver Station may be on the robot's Wi-Fi during a match, and competition mode hides the Wi-Fi sources.
- **Port.** If something else on the robot uses port 5810, Kinetic moves to **5812** and finds it. **Settings**, **Network**, **Robot server port** shows which and why.

### Kinetic Drive Tuning

The library adds the OpMode **"Kinetic Drive Tuning"** (TeleOp, group "Kinetic"). The app's **Drive Tuning** page runs it.
It moves nothing until the laptop starts a test, and it runs no tests in competition mode. Practice and pit only.

Our drive is Pedro Pathing 3 with the goBILDA Pinpoint. Its numbers are in `pedro/Constants.java`, measured with Pedro's own tuners (2026-11-30).

Before step 1: pass TEST_DAY 2.1 (Robot Check, 0 FAIL) and 2.7.2 (pod signs right). Not passed? Do not run Drive Tuning.

1. Start with **Measure only**: it runs the tests and writes nothing. Compare its numbers with `pedro/Constants.java` and write them down.
   Run **Directions** first: in Measure only Kinetic lets you run the tests in any order. Robot on the floor (only Directions may be on a block).
   The Pinpoint pod offsets came from Pedro's Pinpoint Tuner, not a tape measure: do not replace them without comparing.
2. Before you apply anything: commit, so git can bring the old numbers back. (Kinetic also keeps a `.kinetic-bak` copy next to the file; git ignores it.)
3. Pedro's follower gains and braking coefficients are **written to code only**, not live. Build and deploy (TEST_DAY 0.2 and 0.3) to try them,
   then run "PedroPathingAuto_Forward" and "PedroPathingAuto_Strafe". Worse than before? Go back to the commit.
4. One tuner at a time: STOP "Kinetic Drive Tuning" before you INIT another OpMode or use the Pedro tuner page (`:10158`).

Needs a charged battery (tests do not start below 12.0 V), clear floor (each test says how much), and one person at **STOP** (or **Esc**).

## Tune the flywheel PIDF

The 4 gains are `BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P`, `_I`, `_D`, `_F` (role GAIN, at least 0). Kinetic finds them because their class is named `Shooter`, like the mechanism.
A new gain reaches the motor on the **next loop** of any OpMode that runs the flywheel (`Launcher.velocity()` sends it only when a gain changed).
This needs `FLYWHEEL_APPLY_PIDF = true` (it is; that setting is locked while running).

1. Robot on blocks. Run "Shooter Tuner", PLAY, press **A** (flywheel on).
2. **Tuning** tab, **Flywheel tuner** (its Mechanism: **Automatic (Shooter)**). It shows target vs. measured, the at-speed band and the 4 gains.
3. Change one gain at a time and watch the spin-up. To see the dip, load one POLLEN and hold **B** (nobody behind the robot).
4. **Step test** (optional): **Add widget**, **PID tuner**. In its settings: Mechanism **Shooter**, and type `Shooter Tuner/Speed (tps)` as the **Setpoint topic**.
   The shooter's own target is read-only, so the step test needs this writable slider. Set A and B (for example 1000 and 1300 ticks/s), **Start step test**. Keep hands clear.
5. Good gains: **Save on robot** (kept across restarts), then **Write to code** at the end of the day (see [Tunables](#tunables-snapshot-and-write-to-code)).

## Build the shot table with the Shooter Tuner

This is START_HERE steps 45 to 51 with the laptop. The table is `BioBuzzConstants.Shooter.SHOT_TABLE`, rows `{range in, speed ticks/s}`.

1. Run "Shooter Tuner", PLAY, press **A**. Set the range to the tape number (D-pad left/right, or the **Range (in)** slider).
2. Find the lowest speed that scores (D-pad up/down, or the **Speed (tps)** slider).
3. **Shot table** card (Tuning tab or the **Shooter & Vision** page): **Record row**. It takes the Shooter Tuner's range (`Shooter/RangeIn`) and target speed. The flywheel must be on (speed above 0).
   To log the row on the robot too: in the Shot table settings turn on **Robot record button** (`Shooter/Record row`). The Driver Station then lists the row, same as **Y**.
4. **Send live** puts the rows on the robot; INIT again to use them. **Save on robot** keeps them across restarts. At the end of the day **Write to code**.
   **Revert** (in the card) throws away rows not sent yet. Record row replaces a row less than 1 in away instead of adding one.

The **Shot session** panel keeps the taped distance and the result of each row, and exports them.

## Printed controller sheet

The robot sends one label map per OpMode ("Manual TeleOp", "Auto Route Picker", "BioBuzzRobot", "Shooter Tuner", "00 Robot Check", "Limelight Diagnostic").
The buttons come from `config/Controls.java`, so a button changed there changes its label too. Change the words in `ControlLabels.java` and in [`CONTROLS.md`](CONTROLS.md) together.

1. Laptop on the robot's Wi-Fi. INIT the OpMode on the Driver Station (for example "Manual TeleOp").
2. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**. The labels show the badge **From robot**.
3. **Export PNG** (header). Good options: Theme **Print**, Gamepads **Both side by side**, **Binding table** on. Print it for the drive team.

**Save to project…** writes `TeamCode/src/main/assets/kinetic/controls.json`. Its backup `*.kinetic-bak` is ignored by git.

## Tunables: Snapshot and Write to code

Every non-final value in the 8 `config/` classes can be changed live on the **Tunables** page (or the **Tunables** card on Testing).

- A typed value outside the `@KineticTunable` range is refused. A saved value outside it is ignored at start (the code value is used).
- **What the INIT checks can still refuse.** Every INIT rule about one setting is the same as that setting's range, so Kinetic cannot save a value that a check refuses on its own. A rule between two settings cannot be a range:
  - An auto still refuses to start at INIT when two settings it needs do not fit. The INIT message always names the settings involved, so read it to find the pair. Some examples (not the whole list): the robot edges (`Robot.*_EXTENT_IN`) against `LENGTH_IN` and `WIDTH_IN`, `Tags.TAG_MIN_RANGE_IN` against `TAG_MAX_RANGE_IN`, `AutoShoot.ALIGN_TIMEOUT_SEC` against `ALIGN_SETTLE_SEC`, `AutoShoot.PATH_SWEEP_MIN_STEP_IN` against `PATH_SWEEP_STEP_IN`, `Shooter.RANGE_MARGIN_IN` against the shot table, the FLOWER pairs (`Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG` against `FLOWER_WIGGLE_MAX_TURN_DEG`, `FLOWER_WIGGLE_CYCLES_PER_POLLEN` against `FLOWER_WIGGLE_MAX_CYCLES`, `FLOWER_WHEEL_START_OFFSET_IN` against `FLOWER_WHEEL_PRESS_OFFSET_IN`), the tip table (`GameRules` NECTAR and tip numbers), `Checker.HIVE_SOLID_HEIGHT_IN` against the robot and camera height, the route runner pairs (`Run.ARRIVE_LOOSE_IN`, `Run.PRE_TURN_MIN_DEG`) and the four INIT menu buttons.
  - A TeleOp-only setting never refuses an auto (the autos only warn); "BioBuzzRobot" stops on it.
  - "Manual TeleOp" shows the speed and button rules between two settings (for example `Shooter.MANUAL_TARGET_TPS` outside the D-pad speed range) as warnings, and clamps or ignores the bad value.
- **Locked while running**: values read only at INIT (the 3 at-speed window values `AT_SPEED_BELOW_FRAC`, `AT_SPEED_ABOVE_FRAC` and `AT_SPEED_FLOOR_TPS`, `HardwareNames.POLL_RATE_HZ`, `Tags.FRAME_STALL_MS`, `Tags.TS_DISTRUST_AFTER_REPLIES`). Change them between OpModes. `FLYWHEEL_APPLY_PIDF` is checked every loop but is locked too, so turn it on or off between OpModes.
- **Shot table in Auto Route Picker**: an edit after INIT is checked again at PLAY. A bad table refuses the route (the robot stays still).
- Fixed field arrays and lists (`FieldGeometry`, `Controls.GAMEPAD_BUTTONS_TO_CHECK`, `PLACEHOLDERS`) are hidden from Kinetic.
- `Shooter.FLYWHEEL_BRAKE_ON_STOP` is final, so Kinetic shows it read-only: the flywheel always brakes (team rule).
- A value read at INIT changes at the next INIT. A value read every loop changes at once.

**Save to robot** keeps values on the robot (`/sdcard/FIRST/kinetic/tunables.json`). They apply at every start, **even in competition mode**, until reverted.
Keep the code the truth:

1. **Snapshot…** lists every robot value that differs from the code (**Copy** it into your notes).
2. **Write to code…** (needs the project folder set on **Code & Deploy**). Check each before/after, then write.
3. Build and deploy (TEST_DAY 0.2 and 0.3), commit.
4. **Revert all**, so nothing is saved on the robot any more. Filter **Saved on robot**: it must be empty.

## Competition mode

The FTC rules allow only the Driver Station on the robot's Wi-Fi during a match and forbid other telemetry tools (R704). Gamepads must be cabled (R904).
The Kinetic guide **Match rules** quotes them; read the current Competition Manual before every event.

**What our code does.** Every Kinetic call in our code does nothing in competition mode. "Manual TeleOp" and "Auto Route Picker" take no laptop input,
except the INIT route and alliance chooser, which then simply follows the Driver Station menu. While competition mode is OFF, their INIT screen shows
`Kinetic laptop link ON: run 'Kinetic Competition Mode' before matches`. In competition mode our code also sends no Kinetic log lines.

**Before an event** (also [TEST_DAY.md](TEST_DAY.md) section 6):

1. Tunables page, filter **Saved on robot**: **Write to code** what you keep, deploy, commit, then **Revert all**.
2. Driver Station: TeleOp group "Kinetic", **"Kinetic Competition Mode"**, INIT. It must say `Tuned values: all match the code.` Press PLAY.
   It must say `Competition mode flag written: Kinetic is off.` It stays on across restarts.
3. INIT "Manual TeleOp": the `Kinetic laptop link ON` line must be gone.
4. Every team laptop: Kinetic **Settings**, **Network**, **Competition mode** on.
5. Laptops off the robot's Wi-Fi during matches. Gamepads on cables.

**After the event:** run "Kinetic Competition Mode" again and press PLAY (`Competition mode flag removed.`). Kinetic starts again by itself.

## After a Kinetic update

`KineticVersionTest` fails on purpose when the library copy changes. Then work through this list:

1. Read Kinetic's changelog (the notes the app shows after it updates, or `docs/changelog.md` in the Kinetic repo).
2. Update our copy only with the app: **Settings**, **About**, **Robot library**, **Update Kinetic in this project** (also on **Code & Deploy**). Never edit `com/kinetic` by hand.
3. Build with JDK 17 (TEST_DAY 0.2).
4. Run the unit tests: `./gradlew :TeamCode:testDebugUnitTest`. Only `KineticVersionTest` may fail. Fix anything else first
   (`PureJavaBuildTest` and `TunableRangesTest` check the `@KineticTunable` lines; `ControlLabelsTest` the labels).
5. Compare the new Kinetic guide "How the default tabs find your data" and its roles table with [What the robot sends](#what-the-robot-sends).
   Check that the Shot table record button is still `Shooter/Record row`, and that competition mode still turns every call off.
   If the library now sends a topic our code sends too, use the library's and remove ours (1.5: `Robot/LoopMs`, now `Kinetic.loop()`).
6. On the robot: TEST_DAY section 2.11 (the Kinetic checks).
7. Change `DashboardSetup.CHECKED_KINETIC_VERSION` to the new version. Run the tests again (all pass). Update the version at the top of this file. Commit.
