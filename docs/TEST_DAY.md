# Test day checklist

One action per box. Do the boxes in order. Read **You should see** after each one. If you do not, read **If not**.
"Step N" means step N of [`START_HERE.md`](START_HERE.md) (it has the long text). Buttons: [`CONTROLS.md`](CONTROLS.md).

> **STOP** boxes: if the check fails, do **not** do the later boxes that the STOP names. Ask a mentor.

**Already decided (do not change today unless a box says so):**
`Vision.CAMERA_RESULTS_ROLLED_180` = `true`. `AutoAimSettings.AutoShoot.MAX_UNSEEN_FLIPS` = `0` (a camera that sees no tags stops the shot after 1 s; set `1` only if you want the robot to drive across the HIVE once). `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` = `1.8`.
The 39.0 in shot anchor is **computed, not taped**: the first shots correct it (box 2.6.3).

One person always holds the Driver Station, ready to press **STOP**. Hands, hair and sleeves away from the wheels, roller and flywheel.

**With the Kinetic laptop app:** open its **Test Day** page; it loads this list, gives every box Pass / Fail / Skip, notes and INIT / START / STOP buttons for the OpMode the box names, and writes a report to `docs/test-results/`. The Driver Station is still the emergency stop.

## 0. Before leaving the laptop

- [ ] **0.1** Get the code to test: open the project in Android Studio and pull the latest version (**Git**, **Pull**). Ask a mentor which version to test.
  You should see: no red errors after Android Studio finishes loading. If not: ask a mentor.
- [ ] **0.2** Build with JDK 17. In Kinetic: **Code & Deploy**, JDK 17, **Build**. Or in a terminal in the project folder, with `JAVA_HOME` set to a JDK 17: `./gradlew :TeamCode:assembleDebug`
  You should see: `BUILD SUCCESSFUL`. If not: ask a mentor. Do not edit code to "fix" it.
- [ ] **0.3** Deploy by USB: plug the laptop into the Control Hub, then `adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.
  Or by Wi-Fi: join the robot's Wi-Fi, `adb connect 192.168.43.1:5555`, then the same `adb install`.
  (`adb` is in `%LOCALAPPDATA%\Android\Sdk\platform-tools`.) In Kinetic: **Code & Deploy**, pick Wi-Fi or USB, **Build & Deploy**.
  You should see: `Success` (Kinetic: every step ✓ and "the robot runs your current commit"). If not: try another USB cable (some only charge), or the other way.
- [ ] **0.4** Pack: charged batteries (2 or more), gamepad, USB cables, tape measure, painter's tape, blocks, 4 POLLEN, a printout of this list.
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
  You should see: TeleOp "Manual TeleOp", "00 Robot Check", "Pinpoint Live", "Pedro Pose Live", "BioBuzzRobot", "Limelight Diagnostic", "Shooter Tuner"; Autonomous "Auto Route Picker", "PedroPathingAuto_Forward", "PedroPathingAuto_Strafe". Also there: TeleOp group "Kinetic", "Kinetic Device Tester" (used only by the laptop app; do not run it today). If not: do 0.3 again.
- [ ] **1.8** (Only with the laptop app.) Laptop on the robot's Wi-Fi. Open Kinetic.
  You should see: the robot connected (`192.168.43.1:5810`), live telemetry, and on **Code & Deploy** "the robot runs your current commit". If not: Wi-Fi again; no laptop app is fine, use the Driver Station for everything (the robot behaves the same).

## 2. Software tests on the Driver Station (in this order)

### 2.1 Robot Check (robot on blocks, no POLLEN)

- [ ] **2.1.1** TeleOp, group "1 Start here", **"00 Robot Check"**. INIT. Press **Menu + A** (connects the gamepad). PLAY.
  You should see: "Step 0 of 10: Safety first". If not: read the INIT line "Gamepad 1 is now:".
- [ ] **2.1.2** Press **A** to start each check. Take the robot off the blocks for check 4 (Pinpoint), back on for checks 5 to 7 (steps 7 to 10).
  You should see: the last screen says "RESULT: ... 0 FAIL". If not: fix each FAIL with the [problem table](START_HERE.md#if-something-goes-wrong), run again.
  > **STOP** if Battery, Hardware names or Drive wheels FAIL. A Limelight FAIL: go on, fix it in 2.5.

### 2.2 Manual TeleOp: drive and field-centric heading (robot on the floor, 6 ft / 180 cm clear)

- [ ] **2.2.1** TeleOp, group "0 Competition", **"Manual TeleOp"**. INIT. Read the screen.
  You should see: "Manual TeleOp ready. Press PLAY." and `HEADING NOT ZEROED: face the robot away from you and hold View (Back) for 0.5 s`. If it says **IMU FAILED**: field-centric is off, tell a mentor.
- [ ] **2.2.2** Robot facing **away from you**. Hold **View** for 0.5 s.
  You should see: two blips on the gamepad and the `HEADING NOT ZEROED` line gone. If not: hold longer, robot still facing away.
- [ ] **2.2.3** PLAY. Hand-turn the robot **90 degrees left** (counter-clockwise), keeping it level.
  You should see: "Heading / pitch / roll (deg)" reads about **+90**, pitch and roll near 0. If not: hub mounting (step 30, "If not").
- [ ] **2.2.4** Turn it **90 degrees right** of where it began, then a **half turn**.
  You should see: about **-90**, then about **180**. If not: same as 2.2.3.
  > **STOP: heading wrong.** Press **D-pad right** (screen says robot-centric). Drive robot-centric only. **Skip 2.8 and 2.9.**
- [ ] **2.2.5** Face the robot away again. Hold **View** 0.5 s. Left stick forward, then right. Turn a quarter turn with the right stick, left stick forward again.
  You should see: forward = away from you, right = to your right, and after the turn it **still goes away from you**. If not: step 30. A twist or jerk = a wheel direction is wrong (mentor).
- [ ] **2.2.6** Press **D-pad right**, drive a little, press **D-pad right** again.
  You should see: the "Drive" line says robot-centric, then FIELD-CENTRIC; the gamepad rumbles each time. If not: read the "Drive" line.

### 2.3 Intake, shoot, reverse (**"Manual TeleOp"**; robot on blocks, no POLLEN)

- [ ] **2.3.1** Hold **RB** (intake is on the right bumper).
  You should see: "Now: INTAKE"; the roller and both corner servos pull inward. If not: Robot Check check 5.
- [ ] **2.3.2** Hold **RT** for 3 s, then let go.
  You should see: "SHOOTING: wheel spinning up", then "SHOOTING (feeding)" above about 950 ticks/s; at let-go the flywheel **brakes to a stop at once**. If not: problem-table row "flywheel never gets to speed".
- [ ] **2.3.3** Hold **Y**, then **B**, then **A**, then **X** (one at a time).
  You should see: indexer backward, shooter wheel backward (brakes at let-go), roller pushes out, corner servos push out. If not: tell a mentor which one.
- [ ] **2.3.4** Press **D-pad up**, then **D-pad left**.
  You should see: "Shoot speed" goes up 25 ticks/s, then back to 1300. If not: read the "Shoot speed" line.

### 2.4 Pinpoint Live (motors stay off)

- [ ] **2.4.1** TeleOp, group "1 Start here", **"Pinpoint Live"**. INIT, wait for `READY`, PLAY. Push the robot straight **forward 48 in** along the tape, then **48 in left** (step 23b).
  You should see: ticks change, and the "4-bar pods" inches line reads about **48**. If not: FAULT or ticks stay 0 = pod cable in the wrong port; about 32 = a pod wheel is not pressed on the floor.
  > **STOP** if it does not read about 48. Skip 2.7 to 2.10. Use "Manual TeleOp" only.

### 2.5 Limelight Diagnostic (robot on the start place: RED, front touching the audience wall, centered on tile C1, in line with the HIVE; step 38)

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
  You should see: errors about 1 in or less. If not: fix the `Vision.CAMERA_*` numbers (step 43).
  > **STOP: no tags, or `UP` never shows.** Skip 2.8 and 2.9 (auto-aim needs the camera). Partner routes in 2.10 need it too.

### 2.6 Shot table (**"Shooter Tuner"**; no Pedro needed; step 19, steps 45 to 51)

- [ ] **2.6.1** Robot on the start place (front on the audience wall, in line with the HIVE). Load **1** POLLEN. Nobody behind the robot.
- [ ] **2.6.2** TeleOp, group "AutoShoot", **"Shooter Tuner"**. INIT, PLAY. Press **A**. Wait for `at speed: true`. Hold **B** to feed the POLLEN. Watch it. (Kinetic's **Shooter** page shows the same speed, range and rows.)
  You should see: "Flywheel RUNNING"; the POLLEN goes through the middle of the cell at about 1300 ticks/s. If not: too high = **D-pad down** (10 ticks/s a press); step 46.
- [ ] **2.6.3** Find the **lowest** speed that scores. Press **Y** to record a row. Then tape the distance from the ball exit to the middle of the cell opening (step 19).
  You should see: the tape near 39.0 in (within about 0.5 in) and a row like `{39.0, 1300},`. If not: the computed 39.0 was off. Record the row at the tape range and tell a mentor (step 19).
- [ ] **2.6.4** Go to 2 or 3 other spots between 30 and 43 in range (to one side, at most 30 degrees; or closer). At each: set the range with **D-pad left/right**, find the lowest speed that scores, press **Y**.
  You should see: at least 3 rows. Write them down; put them in `Shooter.SHOT_TABLE` at the end of the day (steps 48 to 51). Note the "Last feed ... (dip x%)" line (step 49).

### 2.7 Pedro tests (needed for 2.8 to 2.10; 6 ft / 180 cm clear floor; steps 22 to 29)

- [ ] **2.7.1** Pedro tuners done? If not, run them in order on the web page `http://192.168.43.1:10158`: Mecanum, Pinpoint, Foresight (steps 22 to 26), and paste the results.
  > **STOP: no time, or tuners fail.** Skip 2.8 to 2.10. Use "Manual TeleOp".
- [ ] **2.7.2** TeleOp, group "1 Start here", **"Pedro Pose Live"** (motors stay off). Robot on the floor, PLAY. Push it **forward 24 in**, then **left 24 in**, then turn it **left** a quarter turn.
  You should see: x about **+24**, then y about **+24**, then heading about **+90**. If not: a sign goes the other way = that pod direction is wrong in `pedro/Constants.java` (`xPodDirection` / `yPodDirection`: flip it, rebuild). A strafe that runs away is almost always the y sign.
  > **STOP: a sign is wrong or the numbers are far from 24.** Do not run 2.7.3 or any Pedro test. Fix it first.
- [ ] **2.7.3** Autonomous, **"PedroPathingAuto_Forward"**: INIT, PLAY (4 ft / 120 cm clear in front). Then **"PedroPathingAuto_Strafe"** (4 ft clear to the right). Each stops itself if a leg takes over 6 s or the robot gets 60 in from its start, and shows `SAFETY STOP`; the screen shows Pedro's x and y: compare them with the tape.
  You should see: each ends within about 1 to 2 in of its start. If not: steps 25 and 26 again.

### 2.8 Position, auto-aim and park (TeleOp **"BioBuzzRobot"**, group "AutoShoot"; robot on the start place, **no POLLEN**; steps 52 to 55 and 59)

- [ ] **2.8.1** INIT. Press **D-pad left** (RED). Read the screen.
  You should see: "Drive: Pedro + Pinpoint", "Gyro: hub IMU ok", the Vision line (camera running), "START POSE: NONE ..." (leave it on NONE: the camera must find the position). If not: "LEGACY drive" = Pedro or Pinpoint failed (name `pinpoint`, cable). No hub IMU = box 1.6.
- [ ] **2.8.2** PLAY. Do not touch the sticks. Read the `Position` lines.
  You should see: within a second `Position: KNOWN` near x 59 in, y 10 in, heading -90 deg (the start place), `set by: the camera (HIVE tags)`, `last camera fix` under 0.5 s, and a `gyro` line with the two gyros under about 2 deg apart. If not: `UNKNOWN` = the camera sees no tags (2.5; the `[last image: ...]` text says why). Numbers more than about 3 in off: write them down.
  > **STOP: position never KNOWN or more than 3 in off.** Skip 2.8.4 to 2.8.6.
- [ ] **2.8.3** Hold **D-pad up**. Nobody near the robot.
  You should see, in order: `Planning`, **`Aligning`** (the camera steers the aim). If not: read `Waiting: ...` or `Stopped: ...` (tables at step 55). `HIVE_NOT_VISIBLE` = the camera sees no tags (2.5). Let go of D-pad up.
- [ ] **2.8.4** Walk away from the tags and back: drive the robot about 1 ft off the wall, turn it to face the HIVE (the camera looks away), drive slowly about 3 ft sideways and back, then turn its back to the HIVE again.
  You should see: `Position` stays `KNOWN` while `last camera fix` counts up; when the camera sees the tags again it drops under 0.5 s and the position moves by less than about 2 in. If not: write down how far it jumped.
- [ ] **2.8.5** Turn the robot to face the HIVE again (no tags in view), still on the scoring side. Hold **D-pad up**.
  You should see: `Driving to the scoring pose` (it turns its back to the cell on the way), then `Aligning` near 39 in. Let go at once if it heads anywhere else, and write down the `Position` line.
- [ ] **2.8.6** Park assist: hold **Menu**.
  You should see: "Parking: driving to the LOADING ZONE", then "Parked: release the button". Let go. If not: "Park refused: ... does not know where it is" = `Position` was `UNKNOWN`; "no safe route" = try from the open floor.

### 2.9 Auto-shoot volley (**"BioBuzzRobot"**; field, **4 POLLEN**, shoot only into the UP cell; steps 55 to 57)

- [ ] **2.9.1** Same start place. INIT, **D-pad left** (RED), PLAY. Hold **D-pad up** until it stops.
  You should see: `Planning`, `Aligning`, **`Feeding`**, `Done: 4 shot(s)`; the gamepad buzzes twice. If not: `Waiting:` and `Stopped:` rows at step 55. Fewer than 4 although 4 were fed = raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` above 1.8.
- [ ] **2.9.2** Start again. Let go of D-pad up while the robot drives (step 56).
  You should see: the robot stops at once. If not: press **STOP**.
- [ ] **2.9.3** (If time) Tip the HIVE, then hold **D-pad up** (step 57).
  You should see: it drives to the other side and shoots the other cell. If not: press **D-pad down** if it picks the wrong side.

### 2.10 Auto Route Picker (Autonomous, group "2 Autonomous", **"Auto Route Picker"**; needs 2.7; steps 60 to 62; stay next to the robot, ready to press STOP)

- [ ] **2.10.1** INIT. Press **Menu + A**. The screen opens on route 8 of 25, **`self_shoot_only`**. Press **D-pad left** (RED).
  You should see: `>>> READY` and the route name. If not: `>>> REFUSED` = read the reason. Every route refused = the Pinpoint did not start (steps 4, 23b).
- [ ] **2.10.2** (In autonomous the camera aims too: while it sees the UP cell it turns the robot onto it before feeding. It only turns, it does not drive; the route decides where to stand.) Read "where to put the robot". Place the robot with the tape, measuring from the wall to the robot's **edge**, not the tape mark (step 61). Clear the path. PLAY.
  You should see: the robot shoots 4 POLLEN and does not move, then stops. If not: press STOP, read the PROBLEM line.
- [ ] **2.10.3** Same with **`self_shoot_step_off`** (route 7; **D-pad up/down** to choose).
  You should see: shoots 4, then steps off the wall (out of the LOADING ZONE). If not: STOP; write down the PROBLEM line.
- [ ] **2.10.4** Same with **`self_anchor_shoot_park`** (route 6).
  You should see: shoots 4, then parks in the LOADING ZONE. If not: STOP; write down the PROBLEM line.
  If the shooter is broken, run **`self_leave_park`** (route 9; no shooting, it leaves the wall and parks).
  > **STOP: any of the first three fails.** Do not try partner routes. Use "Manual TeleOp".
- [ ] **2.10.5** Only if all three worked: one partner route, for example `partner_safe_rear_wall_b6` ([`AUTOS.md`](AUTOS.md)). It waits for the partner's tip and needs the camera.
  You should see: `>>> READY` (REFUSED if the camera is down). If not: skip it.
- [ ] **2.10.6** (If time) TEST route **`test_flower_pickup`** (route 24): shoots 4, then takes the 4 POLLEN of the red-wall FLOWER with a sideways slide, then parks.
  You should see: each slide rolls one POLLEN into the robot and the chassis never touches the FLOWER plate. If not: STOP; write down how far the wheel got and the PROBLEM line.
- [ ] **2.10.7** (If time) TEST route **`test_second_tip`** (route 25): someone tips our HIVE's audience cell by 6 s (by hand or a partner robot).
  You should see: after the camera sees the rear cell up it shoots 4, takes 4 from the rear FLOWER, shoots 4 more (8 = the second tip), parks. Write down the time of each part.

## 3. Field tests with the tape measure

- [ ] **3.1** Start place, RED: front touching the audience wall, centered on tile C1, in line with the HIVE (step 38). BLUE: the same turned half a turn, front touching the opposite wall, tile D6.
- [ ] **3.2** Hold the robot 38, 59 and 79 in from a cluster. Measure from the ball exit to the foot line of the HIVE frame, **plus 3 in** (step 43). Compare with "range to aim point" in the Diagnostic.
  You should see: errors about 1 in or less. If not: fix the `Vision.CAMERA_*` numbers.
- [ ] **3.3** For every start, measure from the wall to the robot's **edge** (step 61).
- [ ] **3.4** Repeat 2.9.1 for **BLUE**: D-pad right at INIT, start tile D6 (step 58).
  You should see: the same messages as 2.9.1.

## 4. At the end

**Write down (paper, with the date):**

- [ ] Camera exposure used: ____ (step 36). `CAMERA_RESULTS_ROLLED_180` left `true`? ____
- [ ] Heading test: +90 ____ , -90 ____ , 180 ____ . Pinpoint Live inches for 48 in: ____ .
- [ ] Tape range of the anchor shot: ____ in (code says 39.0). Shot rows (range, speed): ____ . Dip: ____ %.
- [ ] Every `Waiting:`, `Stopped:` and `PROBLEM` line, and the "Frame clock" line, word for word.
- [ ] Routes that worked: `self_shoot_only` ____ `self_shoot_step_off` ____ `self_anchor_shoot_park` ____ . Battery volts at the end ____ .
- [ ] If you changed the camera pipeline, download it again to `docs/limelight/` (step 37).

**If something fails (one line each):**

| Failed | Do this |
|---|---|
| Build or install | Boxes 0.2, 0.3. Another USB cable. Ask a mentor. |
| Robot Check FAIL | [Problem table](START_HERE.md#if-something-goes-wrong), then run it again (steps 7 to 10). |
| Heading wrong | Press **D-pad right**. Skip 2.8 and 2.9. Step 30 "If not". |
| Wheels go the wrong way | Step 30. Problem-table rows on driving. |
| Camera sees nothing | Problem-table rows on the camera. Steps 35 to 37 and 40. |
| Camera says `DOWN` for the UP cell | Three-move test (step 41). Problem-table row "The camera says DOWN". |
| `HIVE_NOT_VISIBLE` | Camera sees no tags: steps 40 to 42. Row `HIVE_NOT_VISIBLE` in the `Stopped:` table (`MAX_UNSEEN_FLIPS` is 0 on purpose). |
| Shots high or short | Shooter Tuner (steps 45 to 49). Problem-table rows on shots. |
| Volley ends with fewer than 4 | Raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` (1.8) or check `SHOT_DIP_FRAC` (step 49, problem table). |
| Robot will not shoot or stops | Read `Waiting:` or `Stopped:`. Tables at step 55. |
| Route REFUSED or fails | Steps 60 to 62. [`AUTOS.md`](AUTOS.md) "Run it on the robot". Use "Manual TeleOp". |
| Anything unsafe | Press **STOP**. Switch the robot off. Tell a mentor. |
