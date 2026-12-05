# Test day checklist

One action per box. Do the boxes in order. Read **You should see** after each one. If you do not, read **If not**.
"Step N" means step N of [`START_HERE.md`](START_HERE.md) (it has the long text). Buttons: [`CONTROLS.md`](CONTROLS.md).

> **STOP** boxes: if the check fails, do **not** do the later boxes that the STOP names. Ask a mentor.

**Already decided (do not change today unless a box says so):**
`Vision.CAMERA_RESULTS_ROLLED_180` = `true`. `AutoAimSettings.AutoShoot.MAX_UNSEEN_FLIPS` = `0` (a camera that sees no tags stops the shot after 1 s; set `1` only if you want the robot to drive across the HIVE once). `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` = `1.8`.
The 39.0 in shot anchor is **computed, not taped**: the first shots correct it (box 2.6.3).

One person always holds the Driver Station, ready to press **STOP**. Hands, hair and sleeves away from the wheels, roller and flywheel.

**With the Kinetic laptop app:** open its **Test Day** page; it loads this list, gives every box Pass / Fail / Skip, notes and INIT / START / STOP buttons for the OpMode the box names, and writes a report to `docs/test-results/`. The Driver Station is still the emergency stop.
Kinetic checks: 2.11. Before an event: section 6. How our robot uses Kinetic: [`KINETIC.md`](KINETIC.md).

## 0. Before leaving the laptop

- [ ] **0.1** Get the code to test: open the project in Android Studio and pull the latest version (**Git**, **Pull**). Ask a mentor which version to test.
  You should see: no red errors after Android Studio finishes loading. If not: ask a mentor.
- [ ] **0.2** Build with JDK 17. In Kinetic: **Code & Deploy**, JDK 17, **Build**. Or in a terminal in the project folder, with `JAVA_HOME` set to a JDK 17: `./gradlew :TeamCode:assembleDebug`
  You should see: `BUILD SUCCESSFUL`. If not: ask a mentor. Do not edit code to "fix" it.
- [ ] **0.3** Deploy by USB: plug the laptop into the Control Hub, then `adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.
  Or by Wi-Fi: join the robot's Wi-Fi, `adb connect 192.168.43.1:5555`, then the same `adb install`.
  (`adb` is in `%LOCALAPPDATA%\Android\Sdk\platform-tools`.) In Kinetic: **Code & Deploy**, pick Wi-Fi or USB, **Build & Deploy**.
  You should see: `Success` (Kinetic: every step ✓ and "the robot runs your current commit"). If not: try another USB cable (some only charge), or the other way.
- [ ] **0.4** Pack: charged batteries (3 or more for the autos), gamepad, USB cables, tape measure, painter's tape, blocks, 20 POLLEN and 3 NECTAR (section 4 refills the GARDEN and FLOWERs), a printout of this list.
- [ ] **0.5** Old Kinetic tuned values: values saved before 2026-12-02 use old setting names and are now ignored with no error.
  Ask a mentor to copy any wanted ones into the code, then delete the old file: `adb shell rm /sdcard/FIRST/kinetic/tunables.json`
  You should see: no output, or `No such file`. If not: ask a mentor.

## 1. Hardware checks

- [ ] **1.1** Fresh battery, plugged in tight. Robot on blocks (all wheels in the air).
- [ ] **1.2** Pinpoint cable is in **I2C bus 3**. Both pod cables are in: forward pod = X port, sideways pod = Y port.
- [ ] **1.3** Both pod wheels touch the floor, are pushed down by their springs and spin freely by hand (no rubbing).
- [ ] **1.4** Control Hub stands on a short edge: the "Control Hub" text faces the robot's **left**, the motor ports are on **top** (`HardwareNames.HUB_LOGO_FACING = LEFT`, `HUB_USB_FACING = BACKWARD`).
- [ ] **1.5** Limelight is upside down, faces the back, cable in the Control Hub's **blue** USB 3 port. Switch the robot on. Wait 20 s.
  You should see: a green light on the camera. If not: check the cable and the blue port.
- [ ] **1.6** Pair the Driver Station (step 3). Check that the configuration name shows on its main screen.
  The names must be exactly: `frontLeft`, `frontRight`, `backLeft`, `backRight`, `pinpoint`, `flywheel`, `feeder`, `intakeMotor`, `servoLeft`, `servoRight`, `limelight`, `imu` ([table](START_HERE.md#reference-the-robot-configuration)).
  If not: a name wrong by one letter or capital is the usual reason.
  **`imu` missing:** Configure Robot, open the configuration, **Control Hub Portal**, **Control Hub**, **I2C Bus 0**, add the built-in IMU (**REV Internal IMU**; pick BHI260AP unless the hub says BNO055) and name it `imu`. Save and activate.
  **`limelight` missing:** the camera must be on (green light, 20 s) in the blue USB 3 port. Configure Robot, open the configuration, **Control Hub Portal**, **Ethernet Devices**, scan, add **Limelight 3A**, name it `limelight`. Save and activate (step 34).
- [ ] **1.7** Look at the OpMode lists (step 5).
  You should see: TeleOp "Manual TeleOp", "00 Robot Check", "Pinpoint Live", "Pedro Pose Live", "BioBuzzRobot", "Limelight Diagnostic", "Shooter Tuner"; Autonomous "Auto Route Picker", "PedroPathingAuto_Forward", "PedroPathingAuto_Strafe". Also there: TeleOp group "Kinetic" (part of the Kinetic library): "Kinetic Device Tester" (the laptop app's **Hardware** page runs it to test one motor or servo), "Kinetic Drive Tuning" (the laptop app's **Drive Tuning** page runs it), "Kinetic Mechanism Tuning" (the laptop app's **Mechanisms** page runs it) and "Kinetic Competition Mode" (switches the laptop link off before an event: section 6, [`KINETIC.md`](KINETIC.md#competition-mode)). If not: do 0.3 again.
- [ ] **1.8** (Only with the laptop app.) Laptop on the robot's Wi-Fi. Open Kinetic.
  You should see: the robot connected (`192.168.43.1:5810`, or `:5812` if 5810 was busy), live telemetry, and on **Code & Deploy** "the robot runs your current commit". If not: Wi-Fi again; no laptop app is fine, use the Driver Station for everything (the robot behaves the same).

## 2. Software tests on the Driver Station (in this order)

### 2.1 Robot Check (robot on blocks, no POLLEN)

- [ ] **2.1.1** TeleOp, group "1 Start here", **"00 Robot Check"**. INIT. Press **Menu + A** (connects the gamepad). PLAY.
  You should see: "Step 0 of 10: Safety first". If not: read the INIT line "Gamepad 1 is now:".
- [ ] **2.1.2** Press **A** to start each check. Take the robot off the blocks for check 4 (Pinpoint), back on for checks 5 to 7 (steps 7 to 10).
  You should see: the last screen says "RESULT: ... 0 FAIL". If not: fix each FAIL with the [problem table](START_HERE.md#if-something-goes-wrong), run again.
  > **STOP** if Battery, Hardware names or Drive wheels FAIL, or Hardware names WARNs about `imu` (fix it in 1.6). A Limelight FAIL: go on, fix it in 2.5.

### 2.2 Manual TeleOp: drive and field-centric heading (robot on the floor, 6 ft / 180 cm clear)

- [ ] **2.2.1** TeleOp, group "0 Competition", **"Manual TeleOp"**. INIT. Read the screen.
  You should see: "Manual TeleOp ready. Press PLAY." and `HEADING NOT ZEROED: face the robot away from you and hold View (Back) for 0.5 s`, and no `Manual TeleOp WARNINGS` line. If it says **IMU FAILED**: field-centric is off, tell a mentor. A `Manual TeleOp WARNINGS` line names a setting: fix it (or Revert it on Kinetic).
- [ ] **2.2.2** Robot facing **away from you**. Hold **View** for 0.5 s.
  You should see: two blips on the gamepad and the `HEADING NOT ZEROED` line gone. If not: hold longer, robot still facing away.
- [ ] **2.2.3** PLAY. Hand-turn the robot **90 degrees left** (counter-clockwise), keeping it level.
  You should see: "Heading / pitch / roll (deg)" reads about **+90**, pitch and roll near 0. If not: hub mounting (step 30, "If not").
- [ ] **2.2.4** Turn it **90 degrees right** of where it began, then a **half turn**.
  You should see: about **-90**, then about **180**. If not: same as 2.2.3.
  > **STOP: heading wrong.** Press **Menu** (screen says robot-centric). Drive robot-centric only. **Skip 2.8 and 2.9.**
- [ ] **2.2.5** Face the robot away again. Hold **View** 0.5 s. Left stick forward, then right. Turn a quarter turn with the right stick, left stick forward again.
  You should see: forward = away from you, right = to your right, and after the turn it **still goes away from you**. If not: step 30. A twist or jerk = a wheel direction is wrong (mentor).
- [ ] **2.2.6** Press **Menu**, drive a little, press **Menu** again.
  You should see: the "Drive" line says robot-centric, then FIELD-CENTRIC; the gamepad rumbles each time. If not: read the "Drive" line.

### 2.3 Intake, shoot, reverse (**"Manual TeleOp"**; robot on blocks, no POLLEN)

- [ ] **2.3.1** Hold **RB** (intake is on the right bumper).
  You should see: "Now: INTAKE"; the roller and both corner servos pull inward. If not: Robot Check check 5.
- [ ] **2.3.2** Hold **RT** for 3 s, then let go.
  You should see: "SHOOTING: wheel spinning up", then "SHOOTING (feeding)" above about 822 ticks/s; at let-go the flywheel **brakes to a stop at once**. If not: problem-table row "flywheel never gets to speed". Speed reached but no "(feeding)": read the INIT warning about `Shooter.MANUAL_MIN_TPS` ([`CONTROLS.md`](CONTROLS.md) RT row).
- [ ] **2.3.3** Hold **Y**, then **B**, then **A**, then **X** (one at a time).
  You should see: indexer backward, shooter wheel backward (brakes at let-go), roller pushes out, corner servos push out. If not: tell a mentor which one.
- [ ] **2.3.4** Press **D-pad up**, then **D-pad left**.
  You should see: "Shoot speed" goes up 25 ticks/s, then back to 1125. If not: read the "Shoot speed" line.

### 2.4 Pinpoint Live (motors stay off)

- [ ] **2.4.1** TeleOp, group "1 Start here", **"Pinpoint Live"**. INIT, wait for `READY`, PLAY. Push the robot straight **forward 48 in** along the tape, then **48 in left** (step 23b).
  You should see: ticks change, and the "4-bar pods" inches line reads about **48**. If not: FAULT or ticks stay 0 = pod cable in the wrong port; about 32 = a pod wheel is not pressed on the floor.
  > **STOP** if it does not read about 48. Skip 2.7 to 2.10 and section 4. Use "Manual TeleOp" only.

### 2.5 Limelight Diagnostic (robot on the start place: RED, front touching the audience wall, right edge 49.0 in from the red wall, in line with the HIVE, tile C1; step 38)

- [ ] **2.5.1** TeleOp, group "AutoShoot", **"Limelight Diagnostic"**. INIT. Press **D-pad left** (RED). Wait. PLAY (the robot does not drive).
  You should see: Limelight line `connected=true pipeline=0 type=...` (an AprilTag type) and fps above 0. If not: camera row of the problem table; steps 35 to 37.
- [ ] **2.5.2** Read the "Frame" line (step 40).
  You should see: `OK`, `new=true` flickering, `tags` above 0, tag numbers 34 to 37. If not: tags 0 = exposure, ID filter, marker size 82.55 mm (step 36). `NO_RESULT` or `STALLED`: write down the "Frame clock" line.
- [ ] **2.5.3** Read the cluster line (step 42).
  You should see: `CLUSTER ... UP  tags=4` (the red audience-side cell is UP at the start). If not: `DOWN` or `UNKNOWN` = do 2.5.4.
- [ ] **2.5.4** **Three-move test for the upside-down switch** (step 41). (1) Lens 24 in from a tag: the **last** "Raw" number is about 24. (2) On the start place, slide the robot 6 in to its **right**: `tx` goes **up**, `left=` grows. (3) Lift the back of the robot a few inches: `ty` goes **down**.
  You should see: all three as written, so keep `CAMERA_RESULTS_ROLLED_180 = true`. If not: `tx` **and** `ty` both backwards = set it to `false`, rebuild (0.2, 0.3), test again. One backwards, or the distance wrong = mentor.
- [ ] **2.5.5** Point the camera at a blank wall.
  You should see: Frame still `OK` (no tags is healthy). If not: step 39.
- [ ] **2.5.6** Compare "IMPLIED robot position ... error vs stated" and "range to aim point" with the tape (step 43).
  You should see: errors about 1 in or less. The stated place is the middle of tile C1, 1.0 in from the HIVE line, so an x error of about 1 in is the placement. If not: fix the `Vision.CAMERA_*` numbers (step 43).
  > **STOP: no tags, or `UP` never shows.** Skip 2.8 and 2.9 (auto-aim needs the camera). Section 4 runs without it, but the partner routes (4.5) are refused and second volleys (4.4.4 to 4.4.6) are skipped.

### 2.6 Shot table (**"Shooter Tuner"**; no Pedro needed; step 19, steps 45 to 51)

- [ ] **2.6.1** Robot on the start place (front on the audience wall, right edge 49.0 in from the red wall, in line with the HIVE). Load **1** POLLEN. Nobody behind the robot.
- [ ] **2.6.2** TeleOp, group "AutoShoot", **"Shooter Tuner"**. INIT, PLAY. Press **A**. Wait for `at speed: true`. Hold **B** to feed the POLLEN. Watch it. (Kinetic's **Shooter & Vision** page shows the same speed and range.)
  You should see: "Flywheel RUNNING"; the POLLEN goes through the middle of the cell at about 1125 ticks/s (squishy flywheel + weight). If not: too high = **D-pad down** (10 ticks/s a press); step 46.
- [ ] **2.6.3** Find the **lowest** speed that scores. Press **Y** to record a row. Then tape the distance from the ball exit to the middle of the cell opening (step 19).
  You should see: the tape near 39.0 in (within about 0.5 in) and a row like `{39.0, 1125},`. If not: the computed 39.0 was off. Record the row at the tape range and tell a mentor (step 19).
- [ ] **2.6.4** Go to 2 or 3 other spots between 30 and 43 in range (to one side, at most 30 degrees; or closer). At each: set the range with **D-pad left/right**, find the lowest speed that scores, press **Y**.
  You should see: at least 3 rows. Write them down; put them in `Shooter.SHOT_TABLE` at the end of the day (steps 48 to 51). Note the "Last feed ... (dip x%)" line (step 49).

### 2.7 Pedro tests (needed for 2.8 to 2.10; 6 ft / 180 cm clear floor; steps 22 to 29)

- [ ] **2.7.1** Pedro tuners done? If not, run them in order on the web page `http://192.168.43.1:10158`: Mecanum, Pinpoint, Foresight (steps 22 to 26), and paste the results.
  > **STOP: no time, or tuners fail.** Skip 2.8 to 2.10 and section 4. Use "Manual TeleOp".
- [ ] **2.7.2** TeleOp, group "1 Start here", **"Pedro Pose Live"** (motors stay off). Robot on the floor, PLAY. Push it **forward 24 in**, then **left 24 in**, then turn it **left** a quarter turn.
  You should see: x about **+24**, then y about **+24**, then heading about **+90**. If not: a sign goes the other way = that pod direction is wrong in `pedro/Constants.java` (`xPodDirection` / `yPodDirection`: flip it, rebuild). A strafe that runs away is almost always the y sign.
  > **STOP: a sign is wrong or the numbers are far from 24.** Do not run 2.7.3 or any Pedro test. Fix it first.
- [ ] **2.7.3** Autonomous, **"PedroPathingAuto_Forward"**: INIT, PLAY (4 ft / 120 cm clear in front). Then **"PedroPathingAuto_Strafe"** (4 ft clear to the right). Each stops itself if a leg takes over 6 s or the robot gets 60 in from its start, and shows `SAFETY STOP`; the screen shows Pedro's x and y: compare them with the tape.
  You should see: each ends within about 1 to 2 in of its start. If not: steps 25 and 26 again.

### 2.8 Position, auto-aim and park (TeleOp **"BioBuzzRobot"**, group "AutoShoot"; robot on the start place, **no POLLEN**; steps 52 to 55 and 59)

- [ ] **2.8.1** INIT. Press **D-pad left** (RED). Read the screen.
  You should see: "Drive: Pedro + Pinpoint", "Gyro: hub IMU ok", the Vision line (camera running), "START POSE: NONE ..." (leave it on NONE: the camera must find the position). If an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen. Press **D-pad up** until the screen says NONE (the order is NONE, AUTO, START PLACE). If the robot was moved after the autonomous, always choose NONE. If not: "LEGACY drive" = Pedro or Pinpoint failed (name `pinpoint`, cable). No hub IMU = box 1.6.
- [ ] **2.8.2** PLAY. Do not touch the sticks. Read the `Position` lines.
  You should see: within a second `Position: KNOWN` near x 58 in, y 9 in, heading -90 deg (the start place), `set by: the camera (HIVE tags)`, `last camera fix` under 0.5 s, and a `gyro` line with the two gyros under about 2 deg apart. If not: `UNKNOWN` = the camera sees no tags (2.5; the `[last image: ...]` text says why). Numbers more than about 3 in off: write them down.
  > **STOP: position never KNOWN or more than 3 in off.** Skip 2.8.4 to 2.8.6.
- [ ] **2.8.3** Hold **D-pad up**. Nobody near the robot.
  You should see, in order: `Planning`, **`Aligning`** (the camera steers the aim). If not: read `Waiting: ...` or `Stopped: ...` (tables at step 55). `HIVE_NOT_VISIBLE` = the camera sees no tags (2.5). Let go of D-pad up.
  Watch the aim at the end: the robot turns onto the cell and stops, swinging back at most once. It must not keep turning left-right at the aim point (that was the bug of 2026-12-04).
  It swings past the aim point and back: raise `CameraServo.TURN_COAST_SEC` (0.10 -> 0.15). It stops short of the aim: lower it.
  If it still does: write down Kinetic `Robot/LoopMs` and `Limelight/ageMs`, then try `CameraServo.DEADBAND_EXIT_RATIO` 2.5 or `TURN_MIN_POWER` 0.08 (one at a time, set in INIT; START_HERE step 59).
- [ ] **2.8.4** Walk away from the tags and back: drive the robot about 1 ft off the wall, turn it to face the HIVE (the camera looks away), drive slowly about 3 ft sideways and back, then turn its back to the HIVE again.
  You should see: `Position` stays `KNOWN` while `last camera fix` counts up; when the camera sees the tags again it drops under 0.5 s and the position moves by less than about 2 in. If not: write down how far it jumped.
- [ ] **2.8.5** Turn the robot to face the HIVE again (no tags in view), still on the scoring side. Hold **D-pad up**.
  You should see: `Driving to the scoring pose` (it turns its back to the cell on the way), then `Aligning` near 39 in. Let go at once if it heads anywhere else, and write down the `Position` line.
  If not: `Stopped: APPROACH_TIMEOUT` with the robot already near the spot = it would not turn there (a wall too close by the `Position` line): write down the `Position` line.
- [ ] **2.8.6** Park assist: hold **Menu**.
  You should see: "Parking: driving to the LOADING ZONE", then "Parked: release the button". Let go. If not: "Park refused: ... does not know where it is" = `Position` was `UNKNOWN`; "no safe route" = try from the open floor.

### 2.9 Auto-shoot volley (**"BioBuzzRobot"**; field, **4 POLLEN**, shoot only into the UP cell; steps 55 to 57)

- [ ] **2.9.1** Same start place. INIT, **D-pad left** (RED), PLAY. Hold **D-pad up** until it stops.
  You should see: `Planning`, `Aligning`, **`Feeding`**, `Done: 4 shot(s)`; the gamepad buzzes twice. If not: `Waiting:` and `Stopped:` rows at step 55. Fewer than 4 although 4 were fed = raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` above 1.8.
- [ ] **2.9.2** Start again. Let go of D-pad up while the robot drives (step 56).
  You should see: the robot stops at once. If not: press **STOP**.
- [ ] **2.9.3** (If time) Tip the HIVE, then hold **D-pad up** (step 57).
  You should see: it drives to the other side and shoots the other cell. If not: it picks the wrong side = let go of D-pad up and check the camera (step 39).

### 2.10 Auto Route Picker (Autonomous, group "2 Autonomous", **"Auto Route Picker"**; needs 2.7; steps 60 to 62)

- [ ] **2.10.1** INIT. Press **Menu + A**. The screen opens on route 8 of 25, **`self_shoot_only`**. Press **D-pad left** (RED).
  You should see: `>>> READY`, `RED alliance` and `Route 8/25: SAFE: shoot 4, stay`. If not: `>>> REFUSED` = read the reason. Every route refused = the Pinpoint did not start (steps 4, 23b).
- [ ] **2.10.2** Run the routes in the order of **section 4** (after the tape tests of section 3, or now if time is short).

### 2.11 Kinetic dashboard (only with the laptop app; robot on blocks, no POLLEN; [`KINETIC.md`](KINETIC.md))

- [ ] **2.11.1** Kinetic connected (box 1.8). Open the default tabs of Kinetic 1.6: Setup, Autonomous, TeleOp, Testing, Tuning.
  Older tabs? Take the note **New default tabs**, **See them…**, **Open as a new layout** (or **File**, **Open the default tabs as a new layout**).
  You should see: the 5 tabs, and **Settings**, **About** shows Kinetic 1.6.0 or newer. If not: update Kinetic (**Help**, **Check for updates**).
- [ ] **2.11.2** **"Manual TeleOp"**: INIT, PLAY, move the left stick a little. Click the **Setup** tab (a click pauses the automatic tab switching).
  You should see: **Loop time** about ____ ms, new once a second (the mean; hardware monitor off, no **Hub health** widget on the tab: they slow the loop). **TeleOp** tab: the **Drive** wheels follow the stick; **Heading** follows the robot when you turn it by hand. If not: [`KINETIC.md`](KINETIC.md#what-the-robot-sends).
- [ ] **2.11.3** STOP. **"Shooter Tuner"**: INIT, PLAY, press **A** (flywheel on). Open the **Tuning** tab.
  You should see: the **Flywheel tuner** (Mechanism **Automatic (Shooter)**) with the target and measured speed and the 4 `FLYWHEEL_PIDF` gains, and **At speed** on. If not: [`KINETIC.md`](KINETIC.md#tune-the-flywheel-pidf).
- [ ] **2.11.4** **Shot table** card, settings (⚙): turn on **Robot record button** (`Shooter/Record row`). Click **Record row**.
  You should see: "Added row {39.0, 1125}" or "Replaced row ..." (the tuner's range and speed) and the same row under "Recorded rows" on the Driver Station. Then click **Revert** in the card to throw the test row away (do not **Send live**). If not: the flywheel must be on.
- [ ] **2.11.5** STOP. **"Auto Route Picker"**: INIT (do not PLAY).
  You should see: on the **Setup** tab, **Auto choices** shows the route and the alliance, and **Robot status** shows the route and READY or REFUSED. STOP.
- [ ] **2.11.6** **Setup** tab, **Robot status** card. Dashboard data ____ of ____ found. Click **What's missing?**
  You should see: only **Game piece** missing (no POLLEN sensor: expected). If not: the robot was switched off since 2.11.2 (do 2.11.2 to 2.11.5 again), or write down what is missing ([`KINETIC.md`](KINETIC.md#cards-that-stay-missing-and-why)).
- [ ] **2.11.7** INIT **"Manual TeleOp"**. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**.
  You should see: the labels with the badge **From robot**, the same as [`CONTROLS.md`](CONTROLS.md). If not: write down the wrong ones. STOP.
- [ ] **2.11.8** No OpMode running. **Hardware** page, **Hubs** card: turn on **Live hub readings**. Battery on the Driver Station ____ V.
  You should see: a row for the Control Hub and the Expansion Hub, each **Input** within about 0.5 V of the Driver Station battery, **Firmware** with no **!** mark (not **Older than 1.8.2**, no **Differs from**: the same on both hubs), no **Hub warnings**, no fault chip in the status bar.
  If not: write down the warning or fault and the hub; for a firmware **!** mark, write down both hub versions: a mentor updates them with REV Hardware Client (not today) (advice only until we have checked it on our robot; [`KINETIC.md`](KINETIC.md#new-in-kinetic-15)). Either way, leave the **Hardware** page at the end (it reads the hubs only while the card is on screen, and that slows the loop).

- [ ] **2.11.9** STOP. **"Shooter Tuner"**: INIT, PLAY, press **A** (flywheel on). Wait for at speed, then feed 3 POLLEN, one at a time (robot on blocks, nobody in front).
  You should see: `Shooter/Shots` (Kinetic **Telemetry**) goes 1, 2, 3, the same as "Shots counted by dip" on the Driver Station; a new INIT starts it at 0. If not: write down both numbers ([`KINETIC.md`](KINETIC.md#new-in-kinetic-16)). STOP.

Drive Tuning ("Kinetic Drive Tuning") and Mechanism Tuning ("Kinetic Mechanism Tuning") are not test-day steps: see [`KINETIC.md`](KINETIC.md#kinetic-drive-tuning) and [`KINETIC.md`](KINETIC.md#new-in-kinetic-16).

## 3. Field tests with the tape measure

- [ ] **3.1** Start place, RED: front touching the audience wall, right edge 49.0 in from the red wall, in line with the HIVE, tile C1 (step 38). BLUE: the same turned half a turn, front touching the opposite wall, tile D6.
- [ ] **3.2** Hold the robot 38, 59 and 79 in from a cluster. Measure from the ball exit to the foot line of the HIVE frame, **plus 3 in** (step 43). Compare with "range to aim point" in the Diagnostic.
  You should see: errors about 1 in or less. If not: fix the `Vision.CAMERA_*` numbers.
- [ ] **3.3** For every start, measure from the wall to the robot's **edge** (step 61).
- [ ] **3.4** Repeat 2.9.1 for **BLUE**: D-pad right at INIT, start tile D6 (step 58).
  You should see: the same messages as 2.9.1.

## 4. Autonomous test order (Autonomous, group "2 Autonomous", **"Auto Route Picker"**)

Safest first. One box = one route. Run it **RED** first, then **BLUE** if there is time (BLUE needs the blue HIVE, tags 38 to 45, with its far-side cell UP).
The numbers come from the route checker of the current code ([`autos/index.html`](autos/index.html)). Times use speeds nobody has measured yet: compare, do not trust them to the second.

* **Picker N** = the number on the INIT screen (`Route N/25: <short name>`). D-pad up / down to get there.
* **Place:** the `Start <tile>:` line on the INIT screen says the same thing in fewer words. Measure from the wall to the robot's **edge**, never to a tape mark (step 61).
  Left and right are the robot's own: stand behind it, looking where it faces.
* **POLLEN:** every route starts holding 4. "Takes" = picked up, "shoots" = fired at the HIVE.
  The first tip: the UP cell holds 3 NECTAR, so 3 POLLEN can tip it and 4 make it sure. A cell that comes up after a tip is empty and needs 8.
* At a volley the robot stands on the route's own shooting spot and the camera may **turn** it onto the cell (at most 15 degrees). It never drives it.
  Only `wall_shoot_park` and `garden_cycle` let the planner pick the spot: up to 30 degrees off the cell's center line, 31.5 to 41.5 in from it.
* **End spot:** where the robot should stop (RED). BLUE ends in the same place turned half a turn (its own LOADING ZONE, on the blue wall).

### 4.0 Before any auto (every run)

- [ ] **4.0.1** Battery: freshly charged, 12.4 V or more on the Driver Station. Change it when it drops below that.
- [ ] **4.0.2** Robot: the active configuration is `robot-config/Competition.xml` (names of box 1.6, with `imu` and `limelight`). The code is from box 0.3. The Pedro tests of 2.7 passed.
- [ ] **4.0.3** Field reset. RED: the audience-side cell is UP with the 3 NECTAR in it. BLUE: the blue HIVE's far-side (rear) cell is UP with the 3 NECTAR. The GARDEN has 4 POLLEN. Each FLOWER has 4 POLLEN. The robot holds exactly 4 POLLEN (never more, G407).
- [ ] **4.0.4** INIT "Auto Route Picker". Press **Menu + A**. D-pad up / down to the box's picker number. **D-pad left** = RED, **D-pad right** = BLUE.
  You should see: `>>> READY`, the right `RED alliance` / `BLUE alliance` and `Route N/25: <short name>`. If not: `>>> REFUSED` = read the reason, do not run.
- [ ] **4.0.5** Camera: there is no `Camera ...` line (it shows on every route whenever the Limelight is not OK). Once per start place, check that the camera sees the HIVE tags from there ("Limelight Diagnostic", `tags` above 0, box 2.5.2).
  If not: routes that shoot only at the start cell still run (with no tags in view they wait 1 s, then shoot). A second volley (4.4.4 to 4.4.6) is skipped without it, and partner routes (4.5) are refused.
- [ ] **4.0.6** Place the robot with the tape, square to the wall (the box's **Place** words).
- [ ] **4.0.7** One person holds the Driver Station, ready to press **STOP**. Everyone else off the field, except the person who plays the partner in 4.5 and 4.7:
  they stand beside the HIVE on the side of the cell that is UP at the start, out of the path in the picture, and step off the field once the HIVE has tipped. The path in the picture is clear. Film the run if you can (times).
- [ ] **4.0.8** After every run, write down: the last `Doing` line, every `PROBLEM` line, the time it stopped, and how far (tape) the robot stopped from the box's **End spot**.
- [ ] **4.0.9** During every volley, read the **`Shooter`** line: `measured / target tps, at speed yes/no, gate ...`.
  `gate open` = the feeder may run. Any other word is why it may not (`OUT_OF_RANGE`, `HEADING_ERROR`, `ROBOT_MOVING`, `FLYWHEEL_NOT_AT_SPEED`, ...); `- (ALIGN)` = still aiming; `- (starting)` = FEED just began, gate not checked yet.
  `at speed no` for a long time with measured well under target = flywheel problem (Shooter Tuner, 2.6). A volley that ends with no shot leaves a `PROBLEM` line: the last gate word, or "hopper empty, or the shot counter missed the balls" if the gate was open.
  A `CHECK: camera range X in vs odometry range Y in at the same spot` line = the camera measures the range more than 3 in off (the volley still uses the route's range).
  If you saw a CHECK line, after the run: put the robot on the anchor (as 4.2.1), measure the ball exit to the aim point with a tape (step 43) and compare it, and the camera's "range to aim point" (Limelight Diagnostic, 2.5.6), with 39.0 in.
  Off by more than 3 in: check the Limelight marker size (82.55 mm), `Vision.CAMERA_PITCH_UP_DEG` and `Vision.CAMERA_FORWARD_IN` with a tape.

### 4.1 No shooting: drive and park

- [ ] **4.1.1** Picker **9** `self_leave_park`, tile C1 (BLUE D6). Picture: [RED](autos/self_leave_park_red.svg), [BLUE](autos/self_leave_park_blue.svg)
  Place RED: Front on the audience wall. Right edge 49.0 in from the red wall. Facing the audience wall. BLUE: Front on the rear wall. Right edge 49.0 in from the blue wall. Facing the rear wall.
  Route: slides along the audience wall to the left corridor (5.7 in off the wall), backs up the corridor (shooter first), turns and slides into the LOADING ZONE. About 5 s.
  POLLEN: takes 0, shoots 0 (keeps its 4). Tips: 0. End spot: LEAVE + PARK, lower half of the LOADING ZONE, back edge 3.3 in from the red wall, facing the blue wall.
  Watch: each leg ends where the picture shows; the robot keeps clear of the HIVE in the corridor.
  You should see: `the route is over: holding the last pose`, no `PROBLEM` line, the robot within about 2 in of the end spot, not touching a wall. If not: STOP; write down the `PROBLEM` line and where it stopped.
- [ ] **4.1.2** Picker **3** `red_leave_park`, tile A3 (BLUE F4). Picture: [RED](autos/red_leave_park_red.svg), [BLUE](autos/red_leave_park_blue.svg)
  Place RED: Front on the red wall. Left edge 61.4 in from the audience wall. Facing the red wall. BLUE: Front on the blue wall. Right edge 62.2 in from the audience wall. Facing the blue wall.
  Route: drives away from the wall toward the LOADING ZONE while turning 45 degrees, then slides on into the zone. About 2.3 s.
  POLLEN: takes 0, shoots 0. Tips: 0. End spot: LEAVE + PARK with only a corner 5.4 in into the LOADING ZONE, the robot turned 45 degrees.
  Watch: the corner really ends inside the zone (at least 3 in); no wall touched at the end.
  You should see: the same as 4.1.1. If not: STOP; write down how deep the corner is in the zone.
  > **STOP: either drive route fails.** Do not run routes that drive. 4.2.1 (`self_shoot_only`) may still run.

### 4.2 Shoot in place

- [ ] **4.2.1** Picker **8** `self_shoot_only`, tile C1 (BLUE D6). Picture: [RED](autos/self_shoot_only_red.svg), [BLUE](autos/self_shoot_only_blue.svg)
  Place RED: Front on the audience wall. Right edge 49.0 in from the red wall. Facing the audience wall. BLUE: Front on the rear wall. Right edge 49.0 in from the blue wall. Facing the rear wall.
  Route: spins up and fires the 4 pre-loads at the UP cell from where it stands, then stops. About 5.5 s.
  POLLEN: takes 0, shoots 4. Tips: 1 (the first tip). End spot: where it started (no LEAVE: it still touches the wall; no PARK).
  Watch: the feeder stops only about 0.85 s after the tipping POLLEN lands, so the 4th POLLEN is probably fired too (that is the WARN, and it is fine).
  You should see: 4 POLLEN fired, 3 or 4 land, the HIVE tips, the robot does not drive. If not: shots high or short = Shooter Tuner (2.6); fewer than 4 fired = `Shooter.EMPTY_AFTER_LAST_SHOT_SEC`.
- [ ] **4.2.2** Picker **7** `self_shoot_step_off`, tile C1 (BLUE D6). Picture: [RED](autos/self_shoot_step_off_red.svg), [BLUE](autos/self_shoot_step_off_blue.svg)
  Place: as 4.2.1.
  Route: fires the 4 pre-loads from the start, then slides along the audience wall toward the red wall and stops. About 7 s.
  POLLEN: takes 0, shoots 4. Tips: 1. End spot: LEAVE only: front edge 5.7 in from the audience wall, right edge 21.1 in from the red wall.
  Watch: the slide starts only after the volley; the robot ends off every wall.
  You should see: as 4.2.1, then the robot at the end spot, not touching the wall. If not: STOP; write down the `PROBLEM` line.
  > **STOP: no shot scores.** Fix the shot (2.6) before the routes that shoot. 4.1 routes still work.

### 4.3 Shoot and park

- [ ] **4.3.1** Picker **6** `self_anchor_shoot_park` (the basic route), tile C1 (BLUE D6). Picture: [RED](autos/self_anchor_shoot_park_red.svg), [BLUE](autos/self_anchor_shoot_park_blue.svg)
  Place: as 4.2.1.
  Route: fires the 4 pre-loads from the start, slides along the audience wall to the left corridor, backs up the corridor, turns and slides into the LOADING ZONE. About 10.5 s.
  POLLEN: takes 0, shoots 4. Tips: 1. End spot: as 4.1.1 (LEAVE + PARK, lower half of the zone, back edge 3.3 in from the red wall).
  Watch: the left edge (toward the HIVE) stays about 4 in clear of the HIVE in the corridor.
  You should see: the tip, then the park; no `PROBLEM` line. If not: STOP; write down the `PROBLEM` line.
- [ ] **4.3.2** Picker **4** `wall_shoot_park`, tile C1 (BLUE D6). Picture: [RED](autos/wall_shoot_park_red.svg), [BLUE](autos/wall_shoot_park_blue.svg)
  Place RED: Front on the audience wall. Right edge 49.1 in from the red wall. Facing the audience wall. BLUE: Front on the rear wall. Right edge 49.1 in from the blue wall. Facing the rear wall.
  Route: fires 4 from (almost) the start: the planner picks the spot, about 0.5 in off the wall, about 39 in from the cell. Then it slides along the audience wall, backs up the left corridor, turns into the LOADING ZONE. About 11.6 s.
  POLLEN: takes 0, shoots 4. Tips: 1. End spot: LEAVE + PARK in the middle of the LOADING ZONE, back edge 3.3 in from the red wall, facing the blue wall.
  Watch: the robot moves at most about half an inch before the volley.
  You should see: as 4.3.1. If not: STOP; write down the `PROBLEM` line.

### 4.4 GARDEN pick-ups

- [ ] **4.4.1** Picker **10** `self_garden_carry_park`, tile C1 (BLUE D6). Picture: [RED](autos/self_garden_carry_park_red.svg), [BLUE](autos/self_garden_carry_park_blue.svg)
  Place: as 4.2.1.
  Route: fires 4 from the start, drives 49 in along the audience wall to a spot in front of the GARDEN (front edge 7.8 in off the wall), drives straight in slowly with the intake on (front edge 0.8 in off the wall), runs the intake (3 s planned), backs straight out, slides to the corridor, backs up it, parks. About 17 s.
  POLLEN: takes 4, shoots 4. Tips: 1. End spot: as 4.1.1, holding 4 POLLEN for TELEOP.
  Watch: the robot stops IN FRONT of the GARDEN and only then drives straight in (it must never slide sideways into the POLLEN); how many GARDEN POLLEN go in and how long it takes; the intake stops at 4 held.
  You should see: 4 POLLEN in the robot at the end (count them), parked. If not: write down how many and the time.
- [ ] **4.4.2** Picker **11** `self_garden_refill_ready`, tile C1 (BLUE D6). Picture: [RED](autos/self_garden_refill_ready_red.svg), [BLUE](autos/self_garden_refill_ready_blue.svg)
  Place: as 4.2.1.
  Route: fires 4 from the start, takes the 4 GARDEN POLLEN, drives back to the shooting spot 5.7 in off the wall and waits there. About 14 s.
  POLLEN: takes 4, shoots 4. Tips: 1. End spot: LEAVE only: front edge 5.7 in from the audience wall, right edge 49.0 in from the red wall (a shooting spot, 33 in from the cell).
  You should see: 4 POLLEN in the robot, stopped at the end spot. If not: write down how many and where it stopped.
- [ ] **4.4.3** Picker **5** `garden_cycle`, tile B1 (BLUE E6). Picture: [RED](autos/garden_cycle_red.svg), [BLUE](autos/garden_cycle_blue.svg)
  Place RED: Front on the audience wall. Right edge 26.1 in from the red wall. Facing the audience wall. BLUE: Front on the rear wall. Right edge 26.1 in from the blue wall. Facing the rear wall.
  Route: drives to the shooting spot the planner picks (from B1 about 25 degrees off the cell's center line, about 40 in from it) and fires 4, drives to a spot in front of the GARDEN, drives straight in and takes 3 POLLEN, backs straight out, drives off the wall. About 15 s.
  POLLEN: takes 3, shoots 4. Tips: 1. End spot: LEAVE only (no PARK): front edge 14.9 in from the audience wall, right edge 11.1 in from the red wall.
  Watch: in front of and in the GARDEN the robot's side is only 0.1 in from the red wall; a heading error of half a degree presses a corner into it.
  You should see: 3 POLLEN in the robot, no wall scraped. If not: STOP; write down what touched.
- [ ] **4.4.4** Picker **12** `self_garden_topup_step_off`, tile C1 (BLUE D6). Picture: [RED](autos/self_garden_topup_step_off_red.svg), [BLUE](autos/self_garden_topup_step_off_blue.svg)
  Place: as 4.2.1.
  Route: fires 4 from the start, takes the 4 GARDEN POLLEN, drives back to the start spot, fires again **only if the camera still sees the audience cell UP**, then slides off the wall and stops. About 21 s (about 16 s if the second volley is skipped).
  POLLEN: takes 4, shoots 4 or 8. Tips: 1 (the second volley only replaces a missed first tip). End spot: LEAVE only, as 4.2.2 (front edge 5.7 in off the audience wall, right edge 21.1 in from the red wall).
  Run it twice. (a) Normal: the first volley tips the HIVE, so the second is skipped. (b) Take the 3 NECTAR out of the UP cell first: 4 POLLEN cannot tip an empty cell, so the camera still sees it UP and the robot fires again (4 + 4 = 8 tip it).
  You should see: (a) no second volley; (b) a second volley of 4. The HIVE tips only if all 8 land (rare), so no tip in (b) is not a failure. If not: write down the `HIVE up side` line and any `volley skipped` text.
- [ ] **4.4.5** Picker **13** `self_garden_topup_park`, tile B1 (BLUE E6), a **turned** start. Picture: [RED](autos/self_garden_topup_park_red.svg), [BLUE](autos/self_garden_topup_park_blue.svg)
  Place RED: Front-left corner on the audience wall, 49.7 in from the red wall. Turned 20 degrees clockwise (seen from above, as in the diagram) from facing the audience wall.
  BLUE: Front-left corner on the rear wall, 49.7 in from the blue wall. Turned 20 degrees clockwise (seen from above, as in the diagram) from facing the rear wall.
  Route: as 4.4.4 (fire 4, GARDEN 4, back to the start spot, second volley only if the cell is still UP), then up the left corridor and park. About 24 s, the tightest of the parking routes.
  POLLEN: takes 4, shoots 4 or 8. Tips: 1. End spot: as 4.1.1 (LEAVE + PARK, lower half of the zone).
  Watch: the turned start is easy to set wrong: check the angle with the picture. Write down the time it parks.
  You should see: as 4.4.4, then the park before 30 s. If not: STOP; write down the time and the `PROBLEM` line.
- [ ] **4.4.6** Picker **14** `self_rear_bank`, tile C1 (BLUE D6). Needs the camera. Picture: [RED](autos/self_rear_bank_red.svg), [BLUE](autos/self_rear_bank_blue.svg)
  Place: as 4.2.1.
  Route: fires 4 from the start (the tip), takes the 4 GARDEN POLLEN, backs up the left corridor past the HIVE, drives across above it to the rear cell's shooting spot, waits until the camera has seen the rear cell UP and steady, fires 4 into it. About 23.5 s.
  POLLEN: takes 4, shoots 8 (4 at each cell). Tips: 1; the 4 in the rear cell are banked for the second tip (it needs 8). End spot: LEAVE only (no PARK): front edge 4.2 in from the rear wall, left edge 52.6 in from the red wall, facing the rear wall.
  Watch: it works only if the first volley tipped the HIVE; if not, it stands at the rear spot holding 4 (that is correct).
  You should see: the second volley only after `HIVE up side` shows the rear cell `(seen)`. If not: write down the `HIVE up side` line.
  > **STOP: a GARDEN route scrapes a wall or loses its way.** Fix it before the longer routes below.

### 4.5 Partner tips first (a person plays the partner)

The partner shoots our UP cell until it tips. In a test a person does it: drop POLLEN by hand into the cell that is UP at the start (RED: audience side; BLUE: far side) about **10 s** after PLAY, so the tip is done by about 12 s.
The robot must **not** shoot until its camera has seen the other cell come up. These routes need the camera: at INIT they are REFUSED without it.
Common to all: takes 0, shoots 4 into the empty cell that came up (no tip: they are 4 of the 8 the second tip needs), our tips 0; LEAVE + PARK.

- [ ] **4.5.1** Picker **16** `partner_safe_rear_wall_b6`, tile B6 (BLUE E1). Picture: [RED](autos/partner_safe_rear_wall_b6_red.svg), [BLUE](autos/partner_safe_rear_wall_b6_blue.svg)
  Place RED: Front on the rear wall. Left edge 19.1 in from the red wall. Facing the rear wall. BLUE: Front on the audience wall. Left edge 19.1 in from the blue wall. Facing the audience wall.
  Route: backs straight off the rear wall, slides east below the rear FLOWER, moves up beside it to the shooting spot (ready at 3.5 s), waits for the tip, fires 4, backs off the wall, drives across into the LOADING ZONE. About 21 s.
  Gives up waiting at 19.4 s (a tip as late as 18.9 s still works). End spot: middle of the LOADING ZONE, back edge 3.3 in from the red wall, facing the blue wall.
  Watch: the robot stands still while it waits; its left edge passes 0.9 in from the FLOWER. At the volley the camera turns it about 3 deg: its front corner comes within about 0.1 in of the rear wall (write down if it touches).
  You should see: `waiting for the camera to see the ... cell up and steady`, the volley only after the tip, then the park. If not: STOP; write down the `HIVE up side` line.
- [ ] **4.5.2** The same route (picker **16**) with **nobody tipping** the HIVE.
  You should see: no volley; at 19.4 s `PROBLEM: step 5: gave up waiting for the HIVE to tip ...`; the robot still leaves and parks (about 23 s). If not: STOP. Do not use partner routes in a match.
- [ ] **4.5.3** Picker **17** `partner_safe_red_corner_a6`, tile A6 (BLUE F1). Picture: [RED](autos/partner_safe_red_corner_a6_red.svg), [BLUE](autos/partner_safe_red_corner_a6_blue.svg)
  Place RED: Left side on the red wall. Back edge 119.3 in from the audience wall (the same as the front edge 4.2 in from the rear wall). Facing the rear wall. BLUE: Left side on the blue wall. Front edge 4.2 in from the audience wall. Facing the audience wall.
  Route: drives diagonally out of the corner, east below the rear FLOWER, 2 in up into the spot in line with the cell (ready at 3.4 s), waits, fires 4, drives off the wall and across into the zone. About 21 s.
  Gives up at 19.6 s (latest tip 19.1 s). End spot: LEAVE + PARK, middle of the zone, front edge 3.4 in from the red wall, facing the red wall.
  You should see: as 4.5.1.
- [ ] **4.5.4** Picker **18** `partner_standard_red_wall_a4`, tile A4 (BLUE F3). Picture: [RED](autos/partner_standard_red_wall_a4_red.svg), [BLUE](autos/partner_standard_red_wall_a4_blue.svg)
  Place RED: Left side on the red wall. Back edge 71.3 in from the audience wall (the same as the front edge 52.2 in from the rear wall). Facing the rear wall. BLUE: Left side on the blue wall. Front edge 52.2 in from the audience wall. Facing the audience wall.
  Route: front first up the left corridor, east below the rear FLOWER, up beside it to the wall (ready at 4.3 s), waits, fires 4, off the wall, across into the zone. About 21 s.
  Gives up at 19.4 s (latest tip 18.9 s). End spot: as 4.5.3 (front edge 3.4 in from the red wall).
  You should see: as 4.5.1.
- [ ] **4.5.5** Picker **19** `partner_standard_red_wall_a2`, tile A2 (BLUE F5). Picture: [RED](autos/partner_standard_red_wall_a2_red.svg), [BLUE](autos/partner_standard_red_wall_a2_blue.svg)
  Place RED: Left side on the red wall. Back edge 19.3 in from the audience wall. Facing the rear wall. BLUE: Left side on the blue wall. Front edge 104.2 in from the audience wall. Facing the audience wall.
  Route: slides sideways off the wall first (clear of the red-wall FLOWER), up the corridor, east along the rear side, into the spot in line with the cell (ready at 6.1 s), waits, fires 4, off the wall, into the zone. About 21 s.
  Gives up at 19.6 s (latest tip 19.1 s). End spot: as 4.5.1 (back edge 3.3 in from the red wall).
  You should see: as 4.5.1.
- [ ] **4.5.6** Picker **20** `partner_standard_b1_corridor`, tile B1 (BLUE E6). Picture: [RED](autos/partner_standard_b1_corridor_red.svg), [BLUE](autos/partner_standard_b1_corridor_blue.svg)
  Place RED: Front on the audience wall. Right edge 26.1 in from the red wall. Facing the audience wall. BLUE: Front on the rear wall. Right edge 26.1 in from the blue wall. Facing the rear wall.
  Route: backs up the left corridor (intake still toward the audience wall), turns at the top, east along the rear side, up beside the FLOWER (ready at 5.7 s), waits, fires 4, off the wall, into the zone. About 21 s.
  Gives up at 19.4 s (latest tip 18.9 s). End spot: as 4.5.1.
  You should see: as 4.5.1.
- [ ] **4.5.7** Picker **21** `partner_standard_c1_corridor`, tile C1 (BLUE D6). Picture: [RED](autos/partner_standard_c1_corridor_red.svg), [BLUE](autos/partner_standard_c1_corridor_blue.svg)
  Place RED: Front on the audience wall. Right edge 49.1 in from the red wall. Facing the audience wall. BLUE: Front on the rear wall. Right edge 49.1 in from the blue wall. Facing the rear wall.
  Route: slides left and back off the wall to the corridor, up it, turns at the top, east, into the spot in line with the cell (ready at 6.6 s), waits, fires 4, off the wall, into the zone. About 21 s.
  Gives up at 19.6 s (latest tip 19.1 s). End spot: as 4.5.3.
  You should see: as 4.5.1.
- [ ] **4.5.8** Picker **22** `partner_standard_b1_back_first`, tile B1 (BLUE E6). Picture: [RED](autos/partner_standard_b1_back_first_red.svg), [BLUE](autos/partner_standard_b1_back_first_blue.svg)
  Place RED: Back on the audience wall. Left edge 26.1 in from the red wall. Facing the rear wall. BLUE: Back on the rear wall. Left edge 26.1 in from the blue wall. Facing the audience wall.
  Route: forward up the left corridor (no turn anywhere), east along the rear side, up beside the FLOWER (ready at 5.6 s), waits, fires 4, off the wall, into the zone. About 21 s.
  Gives up at 19.4 s (latest tip 18.9 s). End spot: as 4.5.3.
  You should see: as 4.5.1.
- [ ] **4.5.9** Picker **15** `partner_rear_shoot_park`, tile B6 (BLUE E1), a **turned** start. Picture: [RED](autos/partner_rear_shoot_park_red.svg), [BLUE](autos/partner_rear_shoot_park_blue.svg)
  Place RED: Front-right corner on the rear wall, 38.3 in from the red wall. Turned 35 degrees counter-clockwise (seen from above, as in the diagram) from facing the rear wall.
  BLUE: Front-right corner on the audience wall, 38.3 in from the blue wall. Turned 35 degrees counter-clockwise (seen from above, as in the diagram) from facing the audience wall.
  Route: steps about 2 in toward the cell (39 in from it, the anchor range), waits, fires 4, drives straight off the wall, across into the zone. About 20.5 s.
  Gives up at 20.0 s (latest tip 19.5 s). End spot: as 4.5.1.
  Watch: the turned start; check the angle with the picture.
  You should see: as 4.5.1.
- [ ] **4.5.10** Picker **23** `partner_aggressive_rear_edge`, tile B6 (BLUE E1). Picture: [RED](autos/partner_aggressive_rear_edge_red.svg), [BLUE](autos/partner_aggressive_rear_edge_blue.svg)
  Place RED: Front on the rear wall. Left edge 23.6 in from the red wall. Facing the rear wall. BLUE: Front on the audience wall. Left edge 23.6 in from the blue wall. Facing the audience wall.
  Route: backs off the wall, drives to a spot 10 degrees left of the cell's line while turning 10 degrees (ready at 2.2 s), waits, fires 4, drives straight into the zone. About 20 s.
  Gives up at 20.7 s (latest tip 20.2 s). End spot: as 4.5.3.
  Watch: everything is tight: the start is at the edge of what a hand can place, the shooting spot is 2.2 in from the FLOWER plate and 32.3 in from the cell.
  You should see: as 4.5.1, with no touch of the FLOWER. If not: STOP; write down what touched.
  > **STOP: a partner route shoots before the tip, or never after it.** Do not use partner routes in a match. Write down the `HIVE up side` line.

### 4.6 FLOWER pick-up (TEST route)

- [ ] **4.6.1** Picker **24** `test_flower_pickup`, tile C1 (BLUE D6). Picture: [RED](autos/test_flower_pickup_red.svg), [BLUE](autos/test_flower_pickup_blue.svg)
  Place: as 4.2.1.
  Route: fires 4 from the start, slides along the audience wall to the left corridor, then at the red-wall FLOWER: lines up facing the red wall, drives straight in slowly, slides its **left** wheel 3.1 in sideways into the bottom POLLEN and back, 4 times, backs straight out, then drives up along the red wall into the zone. About 17.6 s (the pick-up about 7.3 s).
  POLLEN: takes 4, shoots 4. Tips: 1. End spot: LEAVE + PARK, lower half of the zone, front edge 3.4 in from the red wall, facing it, holding 4 POLLEN.
  Watch: each slide rolls one POLLEN into the robot; the chassis never touches the FLOWER plate; the heading does not drift. Time each slide.
  You should see: 4 POLLEN taken, parked. If not: STOP; write down how many came out, how far the wheel got, and the `PROBLEM` line.
  `a push of the wiggle never reached its pose` = a slide stopped short (the POLLEN did not roll, or Pedro holds loosely): try a little more `Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN` (0.75 in) or `Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC` (1.5 s).

### 4.7 Second tip (TEST route, last)

- [ ] **4.7.1** Picker **25** `test_second_tip`, tile B6 (BLUE E1). Needs the camera and an EARLY tip. Picture: [RED](autos/test_second_tip_red.svg), [BLUE](autos/test_second_tip_blue.svg)
  Place: as 4.5.1 (RED: Front on the rear wall. Left edge 19.1 in from the red wall. Facing the rear wall. BLUE: Front on the audience wall. Left edge 19.1 in from the blue wall. Facing the audience wall.)
  Tip: drop POLLEN into the UP cell right after PLAY. Tip it by **6.4 s**: the camera needs 0.5 s more to see it steady, and the robot gives up at 6.9 s.
  Route: backs off the wall, slides east below the rear FLOWER to where its left wheel lines up with it (30.1 in from the cell), waits for the tip, steps to the planner's shooting spot (about 9 in away) and fires 4, takes the 4 FLOWER POLLEN (left-wheel slide, 4 times) and comes back to the line-up spot, steps out again and fires 4 more, drives west along the rear side, then into the zone. About 27.5 s.
  POLLEN: takes 4, shoots 8 into the empty cell. Tips: 1 (the second tip: all 8 must land, no spare). End spot: as 4.5.1.
  Watch: the time of each part; how many of the 8 land; the robot keeps clear of the falling balls after the tip (it drives west first).
  You should see: two volleys, the second tip, the park before 30 s. If the tip is late: 4 `PROBLEM` lines (gave up waiting, both volleys skipped, the FLOWER pick-up skipped because it still holds 4) and the robot parks (correct).
  If the 30 s clock stops the robot before the park, that is a timing result, not a failure: write down which step it reached. Write down every time.

### 4.8 Refused routes (check once)

- [ ] **4.8.1** Picker **1** `red_b1` and **2** `red_c1` (pictures: [red_b1](autos/red_b1_red.svg), [red_c1](autos/red_c1_red.svg)).
  You should see: `>>> REFUSED: N route ERRORS: pick another route` for both (N can differ) (red_b1 drives through the wall and the HIVE; red_c1 through the HIVE). Never run them. If not: tell a mentor.

## 5. At the end

**Write down (paper, with the date):**

- [ ] Camera exposure used: ____ (step 36). `CAMERA_RESULTS_ROLLED_180` left `true`? ____
- [ ] Heading test: +90 ____ , -90 ____ , 180 ____ . Pinpoint Live inches for 48 in: ____ .
- [ ] Tape range of the anchor shot: ____ in (code says 39.0). Shot rows (range, speed): ____ . Dip: ____ %.
- [ ] Every `Waiting:`, `Stopped:` and `PROBLEM` line, and the "Frame clock" line, word for word.
- [ ] Section 4: for every route, pass or fail, the end spot error (in) and the time it stopped (the notes of box 4.0.8). Battery volts at the end ____ .
- [ ] If you changed the camera pipeline, download it again to `docs/limelight/` (step 37).

**If something fails (one line each):**

| Failed | Do this |
|---|---|
| Build or install | Boxes 0.2, 0.3. Another USB cable. Ask a mentor. |
| Robot Check FAIL | [Problem table](START_HERE.md#if-something-goes-wrong), then run it again (steps 7 to 10). |
| Heading wrong | Press **Menu**. Skip 2.8 and 2.9. Step 30 "If not". |
| Wheels go the wrong way | Step 30. Problem-table rows on driving. |
| Camera sees nothing | Problem-table rows on the camera. Steps 35 to 37 and 40. |
| Camera says `DOWN` for the UP cell | Three-move test (step 41). Problem-table row "The camera says DOWN". |
| `HIVE_NOT_VISIBLE` | Camera sees no tags: steps 40 to 42. Row `HIVE_NOT_VISIBLE` in the `Stopped:` table (`MAX_UNSEEN_FLIPS` is 0 on purpose). |
| Shots high or short | Shooter Tuner (steps 45 to 49). Problem-table rows on shots. |
| Volley ends with fewer than 4 | Raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` (1.8) or check `SHOT_DIP_FRAC` (step 49, problem table). |
| Robot will not shoot or stops | Read `Waiting:` or `Stopped:`. Tables at step 55. |
| Route REFUSED or fails | Steps 60 to 62. [`AUTOS.md`](AUTOS.md) "Run it on the robot". Use "Manual TeleOp". |
| Anything unsafe | Press **STOP**. Switch the robot off. Tell a mentor. |

## 6. Before an event (with the laptop app; [`KINETIC.md`](KINETIC.md#competition-mode))

During matches only the Driver Station may be on the robot's Wi-Fi (rules R704 and R904). Values saved on the robot from Kinetic still apply in competition mode.

- [ ] **6.1** Kinetic **Tunables** page, filter **Saved on robot**. **Write to code…** the values to keep. Build and deploy (0.2, 0.3) and commit. Then **Revert all**.
  You should see: the **Saved on robot** filter is empty. If not: **Revert** each one left.
- [ ] **6.2** Print the controller sheet: **Controllers** page, **Export PNG** (INIT each match OpMode first: [`KINETIC.md`](KINETIC.md#printed-controller-sheet)).
- [ ] **6.3** Driver Station: TeleOp, group "Kinetic", **"Kinetic Competition Mode"**. INIT.
  You should see: `Tuned values: all match the code.` If not: 6.1 again.
- [ ] **6.4** PLAY.
  You should see: `Competition mode flag written: Kinetic is off.` It stays on after a restart. STOP.
- [ ] **6.5** INIT **"Manual TeleOp"**.
  You should see: no `Kinetic laptop link ON` line and no `Manual TeleOp WARNINGS` line. If not: 6.3 and 6.4 again (a warning: fix the setting it names, then 6.1).
- [ ] **6.6** On every team laptop: Kinetic **Settings**, **Network**, **Competition mode** on.
- [ ] **6.7** Laptops off the robot's Wi-Fi during matches. Gamepads on USB cables (no Bluetooth).

**After the event:** run "Kinetic Competition Mode" again and press PLAY (`Competition mode flag removed.`). Kinetic starts again by itself.
