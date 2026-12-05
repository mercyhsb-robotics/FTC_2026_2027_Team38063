# Start here: the drive team guide

This guide is for match days and robot days. You do not need to have run an FTC robot before.
The robot is set up and tested: Pedro tuning, the camera, the shot table, both TeleOps, auto-aim and park assist all work.

- What is still to test (the autonomous routes and the Kinetic app): [`TEST_DAY.md`](TEST_DAY.md).
- Every button of every OpMode: [`CONTROLS.md`](CONTROLS.md).
- The autonomous routes, and how to choose one: [`AUTOS.md`](AUTOS.md).
- The Kinetic laptop app (live graphs, tuning, competition mode, updates): [`KINETIC.md`](KINETIC.md).
- The OpMode list and where every setting lives: [`README.md`](../README.md).

**Contents**

* [What this robot does](#what-this-robot-does)
* [Safety rules](#safety-rules)
* [Before an event](#before-an-event)
* [Match day](#match-day)
* [Build and deploy](#build-and-deploy)
* [Change a number](#change-a-number)
* [If something goes wrong](#if-something-goes-wrong)
* [Redo only if you change something](#redo-only-if-you-change-something)
* [Reference: the robot configuration](#reference-the-robot-configuration)
* [How it works, in ten lines](#how-it-works-in-ten-lines)

## What this robot does

**The game.** The game is BIOBUZZ. Each alliance has one **HIVE** with two **cells**: one on the audience side and one on the far side.
Exactly one cell is tipped **UP**, and only the UP cell can score. You score by launching **POLLEN** (the balls) into it.
Enough POLLEN **tips** the HIVE: the UP cell swings down and the other cell comes up.
At the start the UP cell holds 3 **NECTAR** (heavier balls), so 3 POLLEN can tip it and 4 make it sure. After a tip the new UP cell is empty and needs 8.
A robot may hold at most 4 POLLEN. Launching into the DOWN cell, or at the outside of a cell, is a foul (rule G417).

**The robot.** A goBILDA StarterBot with mecanum wheels (wheels that let it slide sideways).

* The **intake** is at the front: a roller and two corner servos.
* The **shooter** is at the back: a **flywheel** (a fast wheel that throws the POLLEN) and a **feeder**, also called the indexer (a servo that pushes one POLLEN at a time into the flywheel).
* A **Limelight** camera on top faces the back, like the shooter. It finds **AprilTags** (black and white square codes with a number) on the HIVE.

**Two TeleOps.** A TeleOp is the driver-controlled part of a match.

* **"BioBuzzRobot"** (group "0 Competition") is **the TeleOp we use at competition**. Hold **D-pad up** and the robot drives itself in front of the UP cell, aims with the camera and shoots every POLLEN it holds. Hold **D-pad down** and it parks. Let go and you drive again.
* **"Manual TeleOp"** (group "3 Backup") is the backup: you aim and shoot by hand, with no camera and no odometry. Use it only when Pedro, the Pinpoint or the camera does not work.

**Words.** An **OpMode** is one program the Driver Station can start; its name is shown in quotes, like "00 Robot Check".
The **robot configuration** is the list of motors, servos and sensors, each with a name, saved on the Driver Station.
Names in `code style` are real names in the code. The unit is in the name: `_IN` inches, `_DEG` degrees, `_SEC` seconds, `_TPS` ticks per second.
A **tick** is one count of a motor's encoder (its rotation counter), so ticks per second is a speed.

## Safety rules

1. Put the robot on blocks (all four wheels in the air) for a motor test.
2. Keep hands, hair and sleeves away from the wheels, the front roller and the back flywheel.
3. Take the POLLEN out before a motor test.
4. One person always holds the Driver Station, ready to press **STOP**.
5. When the robot drives itself ("BioBuzzRobot" auto-score or park, or an autonomous route), stand clear. In "BioBuzzRobot" let go of the D-pad to take control back; in an autonomous press STOP.
6. Shoot only into the cell that is UP.

## Before an event

During matches only the Driver Station may be on the robot's Wi-Fi (rules R704 and R904). Values saved on the robot from Kinetic still apply in competition mode, so write them into the code first.
What competition mode does: [`KINETIC.md`](KINETIC.md#competition-mode).

- [ ] **E1.** Kinetic **Tunables** page, filter **Saved on robot**. **Write to code…** the values to keep. [Build and deploy](#build-and-deploy) and commit. Then **Revert all**.
  You should see: the **Saved on robot** filter is empty. If not: **Revert** each one left.
- [ ] **E2.** Print the controller sheet: **Controllers** page, **Export PNG** (INIT "BioBuzzRobot", "Auto Route Picker" and "Manual TeleOp" first: [`KINETIC.md`](KINETIC.md#printed-controller-sheet)).
- [ ] **E3.** Driver Station: TeleOp, group "Kinetic", **"Kinetic Competition Mode"**. INIT.
  You should see: `Tuned values: all match the code.` If not: E1 again.
- [ ] **E4.** PLAY.
  You should see: `Competition mode flag written: Kinetic is off.` It stays on after a restart. STOP.
- [ ] **E5.** INIT **"BioBuzzRobot"**, then **"Auto Route Picker"**, then **"Manual TeleOp"**.
  You should see: no `Kinetic laptop link ON` line on any of them, and no `Manual TeleOp WARNINGS` line. If not: E3 and E4 again (a warning: fix the setting it names, then E1).
- [ ] **E6.** On every team laptop: Kinetic **Settings**, **Network**, **Competition mode** on. Then disconnect every laptop from the robot's Wi-Fi for the whole event.
- [ ] **E7.** Pack: charged batteries, gamepads with USB cables (no Bluetooth), a printout of this guide and of the controller sheet.

**First time at a new venue:** [build and deploy](#build-and-deploy) if the code changed, pair the Driver Station (three-dot menu, Settings, pairing page), check that the OpMode lists match the table in [`README.md`](../README.md#opmodes-on-the-driver-station), and drive "BioBuzzRobot" once.

**After the event:** run "Kinetic Competition Mode" again and press PLAY (`Competition mode flag removed.`). Kinetic starts again by itself.

## Match day

### Before every match

About 60 seconds:

1. Put in a fresh battery.
2. Check that the Driver Station shows the configuration name.
3. Choose TeleOp, group "0 Competition", **"BioBuzzRobot"** (the competition TeleOp). Press INIT. The screen must show no error, `Drive: Pedro + Pinpoint`,
   and no `Constants WARNINGS` line (it names a setting: fix it, or Revert the saved value on Kinetic, before the match).
   A "Placeholders still to measure" list is normal: those numbers are auto timings nobody has measured yet.
   `LEGACY drive`, or a camera that does not work: use the backup, "Manual TeleOp" (group "3 Backup"), for this match. Its INIT must show no `Manual TeleOp WARNINGS` line.
   Neither TeleOp may show a `Kinetic laptop link ON` line (if it shows, run "Kinetic Competition Mode" first).
4. Put at most 4 POLLEN in the robot.
5. Connect the gamepad: press **Menu and A** together.
   A second person's gamepad 2 (optional): press **Menu and B** together. Never press Menu and A on the second pad: it takes over driving.
   Logitech gamepad: the light next to **MODE** must be off. When it is on, the D-pad drives the robot and the left stick works like the D-pad.
   "BioBuzzRobot": press **D-pad left** (RED) or **D-pad right** (BLUE) during INIT. The gamepad light shows the alliance.
6. The heading:
   * "BioBuzzRobot": no heading step at INIT. It takes its heading from the autonomous or the camera.
     After PLAY, if the `Sticks` line says `heading NOT known yet`, face the robot away from you and hold **View** 0.5 s (two blips).
   * Backup "Manual TeleOp": stand at your alliance wall (red or blue), face the robot away from you, toward the other alliance's wall (not away from the audience).
     Hold **View** 0.5 s until the gamepad blips twice. The line `HEADING NOT ZEROED` must be gone from the screen.
7. In the pit, before you queue: PLAY, drive once (stick forward, stick right, turn right), press Y, B, A, X,
   check that the flywheel stops when you let go of RT, then STOP.
8. Press STOP before you choose the autonomous.

### Autonomous

1. **Choose the route** with your partner team: [How to choose a route](AUTOS.md#how-to-choose-a-route). Ask what their auto does and when it tips our HIVE.
   With TEAM M (route 35, M^2) or COASTSIDE CIRCUITS (route 36, WATER BEARS): [the PARTNER TEAMS routes](AUTOS.md#partner-teams-routes-35-and-36).
   If the shooter is broken: route 33 `self_leave_park` (no shooting, no camera: it leaves the wall and parks).
2. Autonomous, group "2 Autonomous", **"Auto Route Picker"**. INIT. Connect gamepad 1 (**Menu and A** together).
   The screen opens on route 1, `self_shoot_only` (`Route 1/36: TIP 1: shoot 4, do not move`). D-pad down and D-pad up move through the list (it wraps round).
   Press **D-pad left** (RED) or **D-pad right** (BLUE).
3. **Place the robot** where the `Start <tile>:` line says: that side **on** the wall, square to it, lined up with the floor tiles ([Place the robot](AUTOS.md#place-the-robot)).
   Never start from a different place: the robot believes it stands where the screen says.
4. Wait for `>>> READY` on the first line. There must be no `Camera ...` line (it shows only when the Limelight is not working). Clear the path, stand back, press PLAY.
   `>>> REFUSED: <short reason>` means the robot will not move: fix it or pick another route ([Run it on the robot](AUTOS.md#run-it-on-the-robot)).
   During a run, press STOP if anything looks unsafe, and read the `PROBLEM` line.

### After the autonomous

When AUTO ends, the Driver Station has already picked "BioBuzzRobot". Press INIT and check the alliance (D-pad left = RED, D-pad right = BLUE).
`START POSE` should say AUTO (the pose where the autonomous ended): if an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen.
D-pad up steps through the choices (the order is NONE, AUTO, START PLACE). If the robot was moved after the autonomous, always choose NONE: the camera finds the position. Then PLAY.

With the backup "Manual TeleOp" the robot is probably not facing away from you now. Turn it to face away and hold View 0.5 s, or press Menu for robot-centric drive.

### During TeleOp ("BioBuzzRobot")

* Hold **D-pad up**: auto-score (drive to the UP cell, aim, shoot every POLLEN). Hold **D-pad down**: park in our LOADING ZONE (5 points at the end). Let go to stop either one.
* **Y** or **B** cancels auto-score. A hard push of the left stick cancels any automatic driving.
* A jam: hold **Y** (feeder backward) or **B** (flywheel backward); a POLLEN stuck in the front: hold **A** (roller) or **X** (corner servos).
* All buttons: [`CONTROLS.md`](CONTROLS.md#biobuzzrobot-the-competition-teleop).

## Build and deploy

Every time the code changes. The build needs **JDK 17**.

* **Android Studio:** open this project and wait until the progress bar at the bottom ends. Plug the laptop into the Control Hub with a USB cable. Choose `TeamCode` next to the green Run triangle and press Run.
* **Terminal** (in the project folder, `JAVA_HOME` set to a JDK 17): `./gradlew :TeamCode:assembleDebug`, then `adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.
  By Wi-Fi: join the robot's Wi-Fi, `adb connect 192.168.43.1:5555`, then the same `adb install`. (`adb` is in `%LOCALAPPDATA%\Android\Sdk\platform-tools`.)
* **Kinetic:** **Code & Deploy**, JDK 17, pick Wi-Fi or USB, **Build & Deploy**.

**You should see:** `BUILD SUCCESSFUL`, then `Success` (Kinetic: every step ✓ and "the robot runs your current commit"), and the OpModes of the table in [`README.md`](../README.md#opmodes-on-the-driver-station) on the Driver Station.
**If not:** try another USB cable (some only charge), or the other way. Ask a mentor. Do not edit code to "fix" a build error.

## Change a number

Every number you might change is in a settings file: [the table in `README.md`](../README.md#where-the-numbers-live) says which file.
In Android Studio press `Shift` twice and type the file name. To find a name in all files, press `Ctrl+Shift+F`.
A name like `Shooter.SHOT_TABLE` means the constant `SHOT_TABLE` in the block `Shooter` of `BioBuzzConstants`. Names in other files start with the file: `Controls.INTAKE_BUTTON`, `AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN`.

Above every number is a comment that starts with one word. You will see these words on the robot screen too:

| Word | Meaning |
|---|---|
| FIXED | From the rule book or the field drawing. Do not change. |
| ADD | A placeholder that waits for your measurement. |
| VERIFY | Probably right. Check it once. |
| TUNE | A start value that you adjust by testing. |
| MEASURED | Our own tape measurement. Measure again only if the robot changes. |
| Derived | Worked out from other numbers. Change the numbers it is made of instead. |

**How to change a number** (every time):

1. Type the new number in the file.
2. If its word was ADD, change the word to VERIFY (or TUNE). Then delete its name from the list `PLACEHOLDERS` at the top of `BioBuzzConstants`.
   (Both TeleOps print that list at INIT as "Placeholders still to measure". A test checks that the list and the words agree.)
3. [Build and deploy](#build-and-deploy) again. It takes about a minute.

If a TeleOp refuses to start at INIT, its message names the setting that is wrong.

## If something goes wrong

| What you see | What to try |
|---|---|
| A TeleOp refuses to start at INIT, with a message about errors | The message names the setting. Fix that number. ("Manual TeleOp" stops only for errors in the settings it uses.) |
| The Driver Station does not list the OpModes | [Build and deploy](#build-and-deploy) again. |
| Stick forward, robot goes backward (or slides or turns the wrong way) | "BioBuzzRobot": flip `Driving.BIOBUZZROBOT_FORWARD_REVERSED`, `BIOBUZZROBOT_STRAFE_REVERSED` or `BIOBUZZROBOT_TURN_REVERSED` (`true` / `false`), one at a time. "Manual TeleOp": ask a mentor (`subsystems/MecanumDrive.java`). |
| The robot twists instead of driving straight, or the Robot Check says a wheel went backward | A wheel direction is wrong, and there are two copies. Pedro: the Mecanum Tuner ([redo list](#redo-only-if-you-change-something)). "Manual TeleOp": the matching `setDirection` in `subsystems/MecanumDrive.java` `configureMotors()` (ask a mentor; it is the opposite value). Run the Robot Check again. |
| Field-centric goes the wrong way, or the heading changes when you tilt the robot | The hub mounting settings: the heading test in the [redo list](#redo-only-if-you-change-something). The screen says **IMU FAILED**: the robot drives robot-centric only; tell a mentor. |
| **IMU LOST** while driving (long buzz) | The gyro stopped answering for about 1 s: robot-centric until it answers again, then field-centric comes back by itself. If the screen says `IMU came back: hold View (Back) to zero, then Menu (Start)`, face the robot away from you, hold View, then press Menu. Tell a mentor. |
| "Pinpoint Live" shows far less (about 32 in) or far more than a 48 in push | A pod wheel is not on the floor or does not turn freely, or a pod cable or port is wrong (forward pod = X port, sideways pod = Y port). |
| The Pedro tuner page does not open | The laptop must be on the robot's Wi-Fi and the Driver Station must stay connected. Try `http://192.168.43.1:10158` again. |
| "BioBuzzRobot" says "LEGACY drive", or every auto route is refused with `odometry failed` | Pedro or the Pinpoint did not start. Check the name `pinpoint`, its I2C cable (bus 3) and both pod cables (forward pod = X port, sideways pod = Y port). Restart the robot app. Use "Manual TeleOp" meanwhile. |
| The camera is not seen: "NO Limelight", `NOT_CONNECTED`, `NO_RESULT`, `STALE`, `STALLED` or `WRONG_PIPELINE` | Check the cable in the Control Hub's **blue** USB 3 port. Wait 20 s after power-on. The name must be exactly `limelight`. Pipeline 0 must be the AprilTag pipeline (`docs/limelight/AprilTagsFTC_pipeline0.vpr`). If the Frame line says `NO_RESULT` or `STALLED`, write down the "Frame clock" line under it and tell a mentor. |
| Tags show but no cluster line in the "Limelight Diagnostic" | The Diagnostic shows only the alliance chosen at INIT. All 4 tags of the cell must be in view. Check the marker size (82.55 mm) and Full 3D. |
| The camera sees no tags | Exposure (redo it under the field's lights), marker size 82.55 mm, the ID filter `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45` and Full 3D on. Is the HIVE in view? Then the [camera check](#camera-check). |
| The camera says DOWN for the UP cell | From about 24 in, DOWN is normal. Otherwise the [camera check](#camera-check). |
| The flywheel never gets to speed (`FLYWHEEL_NOT_AT_SPEED`, `SPINUP_TIMEOUT`) | Use a fresh battery. Check the flywheel cable and encoder (Robot Check). The target must stay below about 2800 ticks/s. `Shooter.AT_SPEED_BELOW_FRAC`, `AT_SPEED_ABOVE_FRAC` and `AT_SPEED_RISE_SEC` set the "at speed" window. |
| "Manual TeleOp": the flywheel spins but the feeder never pushes | The INIT screen warns about `Shooter.MANUAL_MIN_TPS`: set it below `Shooter.MANUAL_TARGET_TPS`. |
| The robot will not shoot | Read the `Waiting:` or `Stopped:` line and use the [tables below](#waiting-and-stopped). |
| A POLLEN is **jammed** in the indexer or the flywheel | Hold **Y** (the indexer runs slowly backward) or **B** (the flywheel runs slowly backward). In "BioBuzzRobot", let go of D-pad up first. A POLLEN stuck in the front: hold **A** (roller) or **X** (corner servos). If it will not come free, switch the robot off and free it by hand with a mentor. The jam speeds are `Shooter.FEEDER_REVERSE_POWER` and `Shooter.FLYWHEEL_UNJAM_POWER` (0.15 each; never above 0.5). |
| Every shot at one distance is high or short | "BioBuzzRobot": change that row of `Shooter.SHOT_TABLE` (lower speed for high, higher for short). "Manual TeleOp": press D-pad up or down until it scores, write the speed down, and after the match set `Shooter.MANUAL_TARGET_TPS` to it and `Shooter.MANUAL_MIN_TPS` to about three quarters of it (now 822 of 1125). |
| Shots are wrong only beyond some distance | Add table rows out to that distance (Shooter Tuner, [redo list](#redo-only-if-you-change-something)). |
| Every shot lands to one side | Is the ball exit really where `Robot.LAUNCH_POINT_LEFT_IN` says? |
| The volley ends with 3 or fewer although 4 were fed | Raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` (1.8 s). Or `Shooter.SHOT_DIP_FRAC` is too big. |
| It counts shots that did not happen | `Shooter.SHOT_DIP_FRAC` is too small, or raise `Shooter.SHOT_REFRACTORY_SEC`. |
| It counts no shots although balls leave | Set `Shooter.SHOT_DIP_FRAC` (now 0.05) to about half the smallest dip the Shooter Tuner shows ("Last feed: lowest speed ... (dip x%)"): a 4 % dip is 0.04, so type 0.02. |
| It feeds two POLLEN at once, or jams | Change `Shooter.FEEDER_FORWARD_POWER` (0.3). Check `Shooter.FEED_MODE` = `GATED_PER_BALL` and `Shooter.FEED_SECONDS_PER_SHOT` (0.9 s). |
| The feeder runs the wrong way | Set `Shooter.FEEDER_INVERTED` to `true`. |
| "BioBuzzRobot" creeps when you let go of the sticks | Raise `Driving.BIOBUZZROBOT_STICK_DEADBAND` a little. |
| One shot, then a long pause | Lower `Shooter.AT_SPEED_RISE_SEC`, or raise `Shooter.AT_SPEED_BELOW_FRAC` a little. |
| It goes to the wrong side after a tip | Let go of D-pad up. The camera alone decides which cell is up: do the [camera check](#camera-check). Settings: `AutoAimSettings.Tags.HIVE_CONFIRM_FRAMES`, `HIVE_CONFIRM_SEC`, `HIVE_LOST_SEC`. |
| It switches sides in the middle of a volley when nothing tipped | Raise `AutoAimSettings.Tags.HIVE_LOST_SEC` (the tags were blocked for a moment). |
| It swings wide near the wall or the HIVE | Lower `AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN` or `WALL_CLEARANCE_IN`. Check the robot size numbers. |
| It turns left-right at the aim point, or swings past it | It swings past and back: raise `CameraServo.TURN_COAST_SEC` (0.10 -> 0.15); it stops short: lower it. Then try, one at a time: `CameraServo.DEADBAND_EXIT_RATIO` 2.5, or `TURN_MIN_POWER` 0.08. A slow loop makes it worse (Kinetic `Robot/LoopMs`). |
| It drives past the 39 in spot and back, or stops short | Past: lower `CameraServo.MOVE_KP`. Short: raise `CameraServo.MOVE_MIN_POWER` or `TURN_MIN_POWER`. |
| "Park refused" | The `Position` line must say `KNOWN`: let the camera see HIVE tags, then hold D-pad down again. "no safe route": try from the open floor. |
| The position slowly drifts | Normal between camera sightings; the next HIVE tag in view corrects it (the `last camera fix` line). If the `gyro` line says `(gyros disagreed)`, check the Pinpoint cable (`AutoAimSettings.Positioning.HEADING_SOURCE`). |
| The `Position` line stays `UNKNOWN` | The camera must see 2 or more tags of one HIVE cell (back of the robot toward the HIVE). The text in `[last image: ...]` says why the last image was not used. |
| An auto route is refused or stops | [Run it on the robot](AUTOS.md#run-it-on-the-robot) lists the reasons. |

### Waiting and Stopped

**`Waiting:` the feeder is paused until this clears** (the first reason in this order is shown):

| Word | Meaning | What to do |
|---|---|---|
| `POSE_UNTRUSTED` | The robot does not know its field position. | Let the camera see HIVE tags. |
| `HIVE_UNCONFIRMED` | The camera works but has not yet confirmed which cell is UP. | Keep the UP cell's tags in view. |
| `TAGS_LOST` | The UP cell's tags disappeared (the HIVE may be tipping). | Wait. Keep the HIVE in the camera's view. |
| `OUT_OF_RANGE` | The range is outside the shot table. | Add rows to `Shooter.SHOT_TABLE`. |
| `ROBOT_MOVING` | The robot is not still yet. | Wait. |
| `HEADING_ERROR` | The shooter does not point at the cell yet. | Wait. |
| `FLYWHEEL_NOT_AT_SPEED` | The flywheel is not at speed. | Problem table: "flywheel never gets to speed". |
| `VOLLEY_COMPLETE` | 4 shots fired (rule G407). | Let go. |

**`Stopped:` the robot gave up; you have the sticks until you let go of D-pad up:**

| Word | Meaning | What to do |
|---|---|---|
| `NO_POSE` | The position is unknown. | Let the camera see HIVE tags, then press again. |
| `NO_FEASIBLE_POSE` | No safe spot to shoot from. | Drive to open floor. A shot table that is too narrow also does it: the robot only stands from the first range + 1.5 in to the last range - 1.5 in (`Shooter.RANGE_MARGIN_IN`). |
| `APPROACH_TIMEOUT`, `APPROACH_STALLED` | Driving to the spot took too long, or the robot was blocked. | Clear the way. |
| `ALIGN_TIMEOUT` | It could not settle on the aim in time. | The [camera check](#camera-check). |
| `SPINUP_TIMEOUT (gate: ...)` | The feeder was never allowed to run. The word after `gate:` is the `Waiting:` reason. | Look that word up above. |
| `DRIVER_OVERRIDE` | You pushed the left stick hard. | Let go of D-pad up and press it again. |
| `HIVE_NOT_VISIBLE` | The camera sees no tags (after about 1 s). | Problem table: "The camera sees no tags". |
| `FEED_TIMEOUT` | No shot was counted. | Problem table: "It counts no shots". |

### Camera check

Do this when the camera seems wrong, or after a change to the camera mount.

1. Put the robot on the start place: RED, front touching the audience wall, centered on tile C1. (BLUE: the same turned half a turn, front touching the rear wall, tile D6.)
2. TeleOp, group "AutoShoot", "Limelight Diagnostic". INIT. D-pad left (RED) or D-pad right (BLUE). Wait for `connected=true pipeline=0 type=...` (an AprilTag type) and fps above 0. PLAY. The robot does not drive.
3. The "Frame" line says `OK`, `new=true` flickers and `tags` is above 0. The cluster line says `CLUSTER ... UP  tags=4` (at the start the RED audience-side cell and the BLUE far-side cell are UP).
   Tag numbers: red audience side 34-37, red far side 30-33, blue audience side 38-41, blue far side 42-45. The Diagnostic shows only the HIVE of the alliance chosen at INIT.
4. "IMPLIED robot position ... error vs stated: dx= dy=" is within about 1 in. The stated place is the middle of tile C1, the same as the start place, so dx should be about 0 in.
5. "range to aim point" matches a tape within about 1 in. **The range** is from the ball exit to the middle of the cell's opening: tape from the ball exit to the **foot line** of the HIVE frame at the end you shoot into, level with the floor, then **add 3 in**.

Still wrong? `tx` **and** `ty` both backwards: set `Vision.CAMERA_RESULTS_ROLLED_180` the other way (the camera is mounted upside down; slide the robot right: `tx` must go up; lift its back: `ty` must go down).
Position or range off: `Vision.CAMERA_FORWARD_IN`, `CAMERA_LEFT_IN`, `CAMERA_HEIGHT_IN`, `CAMERA_PITCH_UP_DEG` (a pitch error grows with distance). Ask a mentor.

## Redo only if you change something

Everything below has passed on the robot. Run it again only after the change it names.

* **A part, a cable or the configuration:** "00 Robot Check" (TeleOp, group "1 Start here"), robot on blocks, until it says `RESULT: ... 0 FAIL`. Its buttons: [`CONTROLS.md`](CONTROLS.md#00-robot-check).
* **The wheels, the odometry pods or the robot's weight:** the Pedro tuners on the web page `http://192.168.43.1:10158` (laptop on the robot's Wi-Fi, Driver Station connected): Mecanum Tuner, Pinpoint Tuner (3 runs, use the average), Foresight Tuner, then Tests and "PedroPathingAuto_Forward" / "PedroPathingAuto_Strafe" (each ends within about 1 to 2 in of its start). "Pinpoint Live" shows that both pods count (about 48 in for a 48 in push).
* **The Control Hub's mounting:** the heading test in "Manual TeleOp": a quarter turn counter-clockwise reads about +90, clockwise about -90, a half turn about 180. Ours stands on a short edge: `HardwareNames.HUB_LOGO_FACING = LEFT`, `HUB_USB_FACING = BACKWARD`.
* **The camera mount, or new Limelight software:** upload `docs/limelight/AprilTagsFTC_pipeline0.vpr` to pipeline 0, type the ID filter `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45` (the file's filter is empty), redo the exposure under the field's lights, then the [camera check](#camera-check).
* **The flywheel or the shooter:** "Shooter Tuner" ([`CONTROLS.md`](CONTROLS.md#shooter-tuner), [`KINETIC.md`](KINETIC.md#build-the-shot-table-with-the-shooter-tuner)): rows into `Shooter.SHOT_TABLE`, speed into `Shooter.MANUAL_TARGET_TPS`.
  Then re-measure the distance from the ball exit to the cell opening center with a tape (should be 39.0 in; else tell a mentor).
* **Something that sticks out of the robot:** measure from the center of rotation (marked on the robot) to each edge: `Robot.FRONT_EXTENT_IN`, `REAR_EXTENT_IN`, `LEFT_EXTENT_IN`, `RIGHT_EXTENT_IN`. Front plus rear must equal the length, left plus right the width.
* **A lost robot configuration:** rebuild it from the [reference table](#reference-the-robot-configuration).
* **A new field:** measure wall to wall (the code says 141.348 in) and the audience wall to the HIVE's foot bars (51.2 in). More than 1.5 in off: tell a mentor (`FieldGeometry.java`).

## Reference: the robot configuration

Keep this table for the day a configuration is lost (a new Control Hub, a reset, or only "Rookie Team" in the list).
On the Driver Station open the three-dot menu, then Configure Robot, and make one entry for each part.

* **The names must be exactly as written, capital letters included.**
* **Each part must be set on the port it is really plugged into.** A part on the wrong port shows up as dead. For the Pinpoint the error is "Error communicating with I2C device(s) 'pinpoint'".

| Name | Part | Type | Where (the configuration that worked) |
|---|---|---|---|
| `frontLeft`, `frontRight`, `backLeft`, `backRight` | the four wheel motors | goBILDA 5202 motor | Control Hub motor ports 0, 1, 2, 3 |
| `pinpoint` | goBILDA Pinpoint (odometry computer) | goBILDA Pinpoint | Control Hub I2C **bus 3** |
| `imu` | the Control Hub's built-in gyro (field-centric drive needs it) | REV internal IMU (BHI260AP) | Control Hub I2C bus 0 |
| `servoLeft`, `servoRight` | the two corner intake servos | continuous-rotation servo | Control Hub servo ports 0, 1 |
| `intakeMotor` | the front roller | goBILDA 5202 motor | Expansion Hub motor port 0 |
| `flywheel` | the flywheel at the back | goBILDA 5202 motor | Expansion Hub motor port 1 |
| `feeder` | the feeder at the back | continuous-rotation servo | Expansion Hub servo port 0 |
| `limelight` | the Limelight 3A camera | Ethernet device (scan for it, then rename it) | Control Hub **blue** USB 3 port |

* **`imu` missing:** Configure Robot, open the configuration, **Control Hub Portal**, **Control Hub**, **I2C Bus 0**, add the built-in IMU (**REV Internal IMU**; pick BHI260AP unless the hub says BNO055) and name it `imu`. Without it "Manual TeleOp" drives robot-centric only.
* **`limelight` missing:** the camera must be on (green light, 20 s) in the blue USB 3 port. Configure Robot, open the configuration, **Control Hub Portal**, **Ethernet Devices**, scan, add **Limelight 3A**, name it `limelight`.

A copy of that configuration is `robot-config/Competition.xml`. These names are in `HardwareNames.java`. A **continuous-rotation servo** spins like a motor instead of turning to an angle. Save the configuration and make it active.
**You should see:** the configuration name on the Driver Station main screen.
**If not:** a name wrong by one letter or one capital is the usual reason.

## How it works, in ten lines

1. The Pinpoint (two small wheels and a gyro) tracks the robot's pose: its position in inches and its heading. Pedro Pathing drives to a pose using it.
2. The Limelight finds the four AprilTags of each HIVE cell. Their order and height tell the code which cell is UP.
3. The code knows where every tag is, so any HIVE tag in view tells the robot where it is on the field. The Pinpoint carries that between sightings.
4. In "BioBuzzRobot", hold D-pad up. If the camera sees the UP cell, it steers the robot straight onto the 39 in arc. Otherwise the robot **plans** with its field position: the closest safe spot on the arc, back (shooter) toward the cell.
5. It **drives** there around the walls, the HIVE frame and the FLOWERS (the POLLEN holders on the walls), checking the whole robot outline.
6. It **aligns** and holds the spot, while the camera trims the aim.
7. It **feeds** only while everything is true: position trusted, UP cell confirmed, tags in view, range in the table, robot still, shooter pointed at the cell, flywheel at speed.
8. It counts shots by the dip in flywheel speed and stops at 4 (rule G407). If the tags vanish, the feeder pauses. When the camera reads the cell DOWN, it plans for the other cell.
9. Let go of D-pad up and you drive again at once. A button held through INIT cannot start a volley.
10. Everything is written for RED. BLUE is the same numbers turned half a turn about the field center.

The logic is plain Java and is tested on a laptop with no robot (`./gradlew :TeamCode:testDebugUnitTest`).
