# Start here: your first day with the robot

This is the guide for a robot day. You do not need to have run an FTC robot before.
Do the steps in order and tick each box. After every step, read the **You should see** line.
If you do not see it, read the **If not** line. If that does not help, ask a mentor before you go on.

- Test day? Use the short tick list [`TEST_DAY.md`](TEST_DAY.md). It follows this guide. Its section 4 is the order to test the autonomous routes.
- Every button of every OpMode: [`CONTROLS.md`](CONTROLS.md).
- The Kinetic laptop app (live graphs, tuning, the shot table, competition mode): [`KINETIC.md`](KINETIC.md).

**Contents**

* [What this robot does and what you need](#what-this-robot-does-and-what-you-need)
* [Match day](#match-day)
* [How to read this guide](#how-to-read-this-guide)
* [Measured values (2026-12-02)](#measured-values-2026-12-02) (steps 4, 11 to 17, 20, 21, 32 and 33 are done)
* [Get the code onto the robot and connect](#get-the-code-onto-the-robot-and-connect) (steps 1 to 6)
* [Run the Robot Check](#run-the-robot-check) (steps 7 to 10)
* [Measure the robot](#measure-the-robot) (step 18)
* [Tune driving with Pedro](#tune-driving-with-pedro) (steps 22 to 31)
* [Set up the Limelight camera](#set-up-the-limelight-camera) (steps 34 to 44)
* [Build the shot table](#build-the-shot-table) (steps 19 and 45 to 51)
* [Try auto-shoot on the field mat](#try-auto-shoot-on-the-field-mat) (steps 52 to 59)
* [Autonomous](#autonomous) (steps 60 to 62)
* [If something goes wrong](#if-something-goes-wrong)
* [Reference: the robot configuration](#reference-the-robot-configuration)
* [How it works, in ten lines](#how-it-works-in-ten-lines)
* [Measure later, for the planned autonomous routes](#measure-later-for-the-planned-autonomous-routes)

## What this robot does and what you need

**The game.** The game is BIOBUZZ. Each alliance has one **HIVE** with two **cells**: one on the audience side and one on the far side.
Exactly one cell is tipped **UP**, and only the UP cell can score. You score by launching **POLLEN** (the balls) into it.
Enough POLLEN **tips** the HIVE: the UP cell swings down and the other cell comes up.
At the start the UP cell holds 3 **NECTAR** (heavier balls), so 3 POLLEN can tip it and 4 make it sure. After a tip the new UP cell is empty and needs 8.
A robot may hold at most 4 POLLEN. Launching into the DOWN cell, or at the outside of a cell, is a foul (rule G417).

**The robot.** A goBILDA StarterBot with mecanum wheels (wheels that let it slide sideways).

* The **intake** is at the front: a roller and two corner servos.
* The **shooter** is at the back: a **flywheel** (a fast wheel that throws the POLLEN) and a **feeder**, also called the indexer (a servo that pushes one POLLEN at a time into the flywheel).
* A **Limelight** camera on top faces the back, like the shooter. It is mounted upside down (step 36b). It finds **AprilTags** (black and white square codes with a number) on the HIVE.

**Two TeleOps.** A TeleOp is the driver-controlled part of a match.

* **"Manual TeleOp"**: you aim and shoot by hand. Use it at competition.
* **"BioBuzzRobot"**: hold **D-pad up** and the robot drives itself in front of the UP cell, aims with the camera and shoots every POLLEN it holds. Let go and you drive again. This one is for testing.

**You need:**

* a laptop with Android Studio and this project;
* the Robot Controller (**RC**: the Control Hub on the robot) and a **Driver Station** (**DS**: the phone or tablet app that starts programs);
* an Xbox-style gamepad;
* a charged robot battery, USB cables, a tape measure, painter's tape and a ruler;
* blocks that hold the robot with its wheels in the air;
* about 6 ft (180 cm) of clear, smooth floor in each direction;
* a field mat or field with a HIVE, and some POLLEN.

**Safety rules for the whole day:**

1. Put the robot on blocks (all four wheels in the air) whenever a step says so.
2. Keep hands, hair and sleeves away from the wheels, the front roller and the back flywheel.
3. Take the POLLEN out before a motor test (the shot table steps need one POLLEN).
4. One person always holds the Driver Station, ready to press **STOP**.
5. When the robot drives itself ("BioBuzzRobot" or an autonomous route), stand clear. In "BioBuzzRobot" let go of D-pad up to take control back; in an autonomous press STOP.
6. Shoot only into the cell that is UP.

## Match day

**First time at an event:** do steps 2 (install), 3 (pair), 5 (check the OpMode lists) and 30 (drive "Manual TeleOp").

**Before the event (once, with the Kinetic laptop app):** do [`TEST_DAY.md`](TEST_DAY.md) section 6.
Values saved on the robot from Kinetic still apply in matches, so write them into the code and revert them.
Then run "Kinetic Competition Mode" (group "Kinetic") on the Driver Station: INIT, PLAY. It switches the laptop link off until you run it again.
During matches no laptop may be on the robot's Wi-Fi (rule R704). Details: [`KINETIC.md`](KINETIC.md#competition-mode).

**Before every match (about 60 seconds):**

1. Put in a fresh battery.
2. Check that the Driver Station shows the configuration name.
3. Choose TeleOp, group "0 Competition", "Manual TeleOp". Press INIT. The screen must show no error,
   no `Manual TeleOp WARNINGS` line, and no `Kinetic laptop link ON` line (if it shows, run "Kinetic Competition Mode" first).
   A `Manual TeleOp WARNINGS` line names a setting: fix it (or Revert the saved value on Kinetic) before the match.
   A long "Placeholders still to measure" list is normal: those numbers are for planning autonomous routes.
4. Put at most 4 POLLEN in the robot.
5. Connect the gamepad: press **Menu and A** together.
   A second person's gamepad 2 (optional): press **Menu and B** together. Never press Menu and A on the second pad: it takes over driving.
   Logitech gamepad: the light next to **MODE** must be off. When it is on, the D-pad drives the robot and the left stick works like the D-pad.
6. Stand at your alliance wall (red or blue). Turn the robot to face away from you, toward the other alliance's wall (not away from the audience). Hold **View** for half a second until the gamepad blips twice.
   The line `HEADING NOT ZEROED` must be gone from the screen.
7. Drive it once (stick forward, stick right, turn right). Press each reverse button (Y, B, A, X).
   Check that the flywheel stops when you let go of the right trigger.

**Autonomous:** run the "Auto Route Picker" (steps 60 to 62). When AUTO ends, the Driver Station has already picked "Manual TeleOp": press INIT, then PLAY.
The robot is probably not facing away from you now. Turn it to face away and hold View 0.5 s, or press Menu for robot-centric drive.

## How to read this guide

* Each step has a box and a number: `- [ ] 12.` Numbers go from 1 to 62. A few also have a letter (23b, 25b, 36b).
  Numbers never change, because other files point to them. Steps that are already done are in the [Measured values](#measured-values-2026-12-02) table.
* Names in `code style` are real names in the code. The unit is in the name: `_IN` inches, `_DEG` degrees, `_SEC` seconds, `_TPS` ticks per second.
  A **tick** is one count of a motor's encoder (its rotation counter), so ticks per second is a speed.
* An **OpMode** is one program the Driver Station can start. Its name is shown in quotes, like "00 Robot Check".
* The **robot configuration** is the list of motors, servos and sensors, each with a name, saved on the Driver Station. The code finds every part by that exact name, capital letters included.
* ★ marks the measurements that matter most for shooting.

**The settings files.** Every number you might change is in a settings file in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/`.
In Android Studio press `Shift` twice and type the file name. To find a name in all files, press `Ctrl+Shift+F`.

| To change | File |
|---|---|
| How the robot behaves: sizes (`Robot`), shooter (`Shooter`), camera mount (`Vision`), camera steering (`CameraServo`), driving feel (`Driving`), intake powers (`IntakePower`), auto timings (`Auto`) | `BioBuzzConstants.java` |
| A gamepad button | `Controls.java` |
| A Driver Station device name (only if the configuration changes) | `HardwareNames.java` |
| Game rules and field sizes (a mentor, only after a Q&A or a test on a real HIVE) | `GameRules.java`, `FieldGeometry.java` |
| Advanced, ask a mentor: auto-aim, park, positioning, route checker, Robot Check | `AutoAimSettings.java`, `AutoPlanning.java`, `DiagnosticsSettings.java` |
| Pedro drive tuning (the tuners write it) | `pedro/Constants.java`, called **the Pedro file** below |

A name like `Shooter.SHOT_TABLE` means the constant `SHOT_TABLE` in the block `Shooter` of `BioBuzzConstants`.
Names in other files start with the file: `Controls.INTAKE_BUTTON`, `AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN`.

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
3. Press the green Run button again (step 2) to install the new code. It takes about a minute.

If a TeleOp refuses to start at INIT, its message names the setting that is wrong.

## Measured values (2026-12-02)

These steps are done. Measure again only if the robot changes.

| Step | What | Result |
|---|---|---|
| 4 | Robot configuration | Saved and active on the Control Hub. The Pinpoint is on I2C **bus 3**. If it is ever lost, rebuild it from [the reference table](#reference-the-robot-configuration). |
| 11 | Open the settings file | Nothing to do: see "How to read this guide". |
| 12 | Center of rotation | Marked on the robot with tape: 8.661 in (220 mm) from the back, half way across (8.892 in, 225.85 mm, to each side). |
| 13 | ★ Center of rotation to each edge | `Robot.FRONT_EXTENT_IN` 9.139 (the length minus the rear distance), `REAR_EXTENT_IN` 8.661, `LEFT_EXTENT_IN` 8.892, `RIGHT_EXTENT_IN` 8.892. |
| 14 | Outline | `Robot.LENGTH_IN` 17.80, `Robot.WIDTH_IN` 17.785 (451.7 mm). Fits the 18 in start cube (rule R102). |
| 15 | ★ Where the ball leaves | `Robot.LAUNCH_POINT_FORWARD_IN` -6.011 (2.65 in in from the back edge), `Robot.LAUNCH_POINT_LEFT_IN` -0.197 (the flywheel middle is 5 mm right). |
| 16 | How high the ball leaves | 5.975 in above the floor (for reference only). |
| 17 | Flat intake wheels | `Robot.INTAKE_REACH_IN` 2.657 (67.5 mm past the front of the chassis U-channel; the intake pivots, so measure from the U-channel), `INTAKE_WHEEL_OFFSET_IN` 6.142 (156 mm from the center line to each axle), `INTAKE_WHEEL_DIAMETER_IN` 2.795 (71 mm). Axle 1.575 in (40 mm) up, wheel 0.945 in (24 mm) thick: for reference only. |
| 20 | Pinpoint pods | The Pinpoint Tuner result (2026-11-30) in the Pedro file: `xPodOffset` -0.17, `yPodOffset` -1.29 (in; left and forward are positive). Use these, not tape numbers. |
| 21 | Finish the list | Done: the step 17 numbers are no longer in `PLACEHOLDERS`. |
| 32 | Camera mount | Faces the back (`Vision.CAMERA_YAW_DEG` 180), upside down, tilted 40 degrees up, in the Control Hub's **blue** USB 3 port. |
| 33 | ★ Camera position | `Vision.CAMERA_FORWARD_IN` -4.286 (4.375 in in from the back edge), `CAMERA_LEFT_IN` 0.0, `CAMERA_HEIGHT_IN` 14.25, `CAMERA_PITCH_UP_DEG` 40.0. Step 43 checks them. |

Front plus rear must equal the length, and left plus right the width. "BioBuzzRobot" refuses to start if they do not.
If you add a part that sticks out, measure again: the Robot Check and both TeleOps warn when the robot is larger than the 18 in cube.

## Get the code onto the robot and connect

- [ ] **1. Open the project and charge the battery.** Open this project in Android Studio. Wait until the progress bar at the bottom ends.
  **You should see:** no red errors in the build messages.
  **If not:** ask a mentor. Do not change code to "fix" a build error. The build needs JDK 17.

- [ ] **2. Install the code on the robot.** Plug the laptop into the Robot Controller with a USB cable. Choose `TeamCode` next to the green Run triangle and press Run.
  **You should see:** "BUILD SUCCESSFUL", then the app opens on the Robot Controller.
  **If not:** try another cable (some only charge). Check that the Robot Controller is on.

- [ ] **3. Switch the robot on and pair the Driver Station.** On the Driver Station open the three-dot menu, then Settings, then the pairing page. Choose your robot.
  **You should see:** the robot battery voltage and a ping time on the Driver Station.
  **If not:** switch the robot off and on, and pair again.

- [ ] **5. Look at the OpMode lists.**
  **You should see:** under TeleOp: "Manual TeleOp" (group "0 Competition"); "00 Robot Check", "Pinpoint Live" and "Pedro Pose Live" (group "1 Start here");
  "BioBuzzRobot", "Limelight Diagnostic" and "Shooter Tuner" (group "AutoShoot"); "Kinetic Device Tester", "Kinetic Drive Tuning", "Kinetic Mechanism Tuning" and "Kinetic Competition Mode" (group "Kinetic", from the Kinetic library: the laptop app's Hardware page runs the Device Tester, its Drive Tuning page runs Drive Tuning, its Mechanisms page runs Mechanism Tuning; run Competition Mode before an event, see Match day).
  Under Autonomous: "Auto Route Picker" (group "2 Autonomous"), "PedroPathingAuto_Forward" and "PedroPathingAuto_Strafe".
  **If not:** step 2 did not finish. Run it again.

- [ ] **6. Find your gamepad buttons.** Look at the picture in [`CONTROLS.md`](CONTROLS.md). In the Robot Check you will use A (yes) and B (no) a lot.

## Run the Robot Check

The Robot Check tests every part of the robot, one check at a time. **Nothing moves until you press a button**, and every test is short and gentle.

- [ ] **7. Prepare.** Robot on blocks, all four wheels in the air. Take the POLLEN out. Use a fresh battery. One person holds the Driver Station, ready to press STOP.

- [ ] **8. Start it.** TeleOp, group "1 Start here", "00 Robot Check". Press INIT.
  Connect the gamepad: press **Menu and A** together (a second pad uses **Menu and B**). Press PLAY.
  **You should see:** "Step 0 of 10: Safety first".
  **If not:** the gamepad is not connected. The INIT screen says "Gamepad 1 is now:" and the gamepad type.

- [ ] **9. Follow the screen.** The screen says "Step 3 of 10" and so on. This guide calls those **checks**, so they are not mixed up with its own steps.
  Press A to start each check:

  * **Check 0, Safety first:** you confirm the robot is on blocks and everyone is clear.
  * **Check 1, Battery:** 12.4 V or more passes. Below 11.0 V fails: charge the battery.
  * **Check 2, Hardware names:** every name in the [reference table](#reference-the-robot-configuration) is in the configuration.
  * **Check 3, Drive wheels:** each wheel spins gently for 0.6 s. Say if the top of the wheel moved toward the FRONT (the intake end). It also FAILS a wheel whose encoder cable is not reporting: that wheel would run away in Manual TeleOp.
  * **Check 4, Pinpoint odometry:** (odometry = tracking where the robot is with small wheels on the floor.) Take the robot off the blocks. Push it straight forward about 12 in, then turn it a quarter turn counter-clockwise by hand. The motors do not move.
  * **Check 5, Intake:** the roller, then each corner servo, spins for 1.5 s. Say if each one pulled inward. The roller's encoder is checked too.
  * **Check 6, Flywheel:** it spins up to 1125 ticks per second. Keep hands away from the back.
  * **Check 7, Feeder:** it turns forward for 1 s, then backward for 0.5 s. Say if it turned the right way.
  * **Check 8, Limelight camera:** hold a HIVE tag (number 30 to 45) at arm's length behind the robot. The camera faces the BACK.
  * **Check 9, Gamepad:** press every button and both triggers once. Each one shows SEEN.
  * **Check 10, Summary:** the list of results (step 10).

  Put the robot back on the blocks for checks 5 to 7.
  **You should see:** PASS, WARN or FAIL for each check.
  **If not:** press B if anything looks wrong. B also stops a running motor at once.

- [ ] **10. Read the summary and fix every FAIL.** The last screen lists every check and says what to fix. D-pad up and down scroll it.
  Fix each FAIL ([If something goes wrong](#if-something-goes-wrong) helps) and run the check again until there is no FAIL.
  If you skipped a check with Y, run the whole Robot Check again without skipping before a match.
  **You should see:** "RESULT: ... 0 FAIL".
  **If not:** a wheel that turned the wrong way: do what the Robot Check advice says. That is step 23 AND the matching `setDirection` in `subsystems/MecanumDrive.java` `configureMotors()` (ask a mentor; it is the opposite value). Then check that "Manual TeleOp" drives straight (step 30). A missing Limelight is fixed in steps 34 to 44. Come back here after those steps.

## Measure the robot

The code treats the robot as **one point** with a direction. That point is the **center of rotation**: the spot that stays still when the robot turns on the spot.
The point plus the direction is the **pose**: a position in inches and a **heading** (the way the robot faces). The Pinpoint reports the pose.

**The center of rotation is not the middle of the robot.** The intake sticks out at the front. From the center of rotation the outline reaches
9.139 in to the front, 8.661 in to the rear and 8.892 in to each side (step 13). Every "does the robot fit here?" check uses these distances.

**The field frame.** Positions are in inches from the inside corner where the red wall meets the audience wall.
Stand behind the audience wall, looking at the field: the red wall is on your left. "The wall" always means its inside face.

- [ ] **18. Later: measure your field once.** Every field number in the code comes from the official drawing. Real fields differ by about 1 in.
  Along the middle of the field, measure: (a) from the inside of the red wall to the inside of the blue wall (the code says 141.348 in);
  (b) from the audience wall to the near end of the HIVE's two foot bars (the metal bars of the HIVE frame on the floor; the code says 51.2 in).
  **You should see:** numbers within about 1.5 in of the code.
  **If not:** tell a mentor. Do not change `FieldGeometry.java` yourself: other numbers depend on it.

## Tune driving with Pedro

**Pedro Pathing** is the library that drives the robot to a point or along a line using its pose. **Foresight** is the part of Pedro that turns "go there" into wheel power;
it needs to know how this robot speeds up and brakes. Pedro has four **tuners** (small programs that measure the robot).
They run in a **web page**, not in the Driver Station list. Run them in this order: each one needs the one before it to be right.
The Pinpoint and Foresight Tuners last ran on 2026-11-30; their results are in the Pedro file. Run them again after a change to the wheels, the pods or the weight.

- [ ] **22. Open the tuner page.** Join the laptop to the robot's own Wi-Fi (the same network as the Driver Station). **Keep the Driver Station connected.** Open `http://192.168.43.1:10158` in a browser.
  **You should see:** a page with Mecanum Tuner, Pinpoint Tuner, Foresight Tuner and Tests.
  **If not:** check the laptop's Wi-Fi and that the Driver Station shows the robot connected. Reload the page.

- [ ] **23. Mecanum Tuner** (robot on blocks). Enter the four motor names `frontLeft`, `frontRight`, `backLeft` and `backRight`. It spins each wheel in turn.
  After each wheel, say whether it spun **Forward** (the top of the wheel moved toward the front) or **Reversed**.
  At the end it shows a block of code. Copy only the four `Direction` lines (for example `c.frontLeftDirection.set(...)`) into `drivetrainConfig` in the Pedro file.
  These directions are used by "BioBuzzRobot", the autonomous and the Robot Check. "Manual TeleOp" does not use them: its wheel directions are in `subsystems/MecanumDrive.java`.
  **You should see:** four lines with FORWARD or REVERSE.
  **If not:** if the wrong wheel spun, a motor is in the wrong port. Fix the cable and start again.

- [ ] **23b. Check that the pods count ("Pinpoint Live").** TeleOp, group "1 Start here", "Pinpoint Live". INIT, wait for "READY", then PLAY. The motors stay off.
  Push the robot straight **forward** exactly 48 in along a tape measure. Read the screen. Then push it 48 in to the **left** and read it again.
  **You should see:** READY, ticks that change as you push, and the **4-bar** inches line about 48 (our pods are 4-bar pods).
  **If not:**
  * FAULT, or ticks that stay at 0: the Pinpoint cannot see that pod. Plug its cable into the right port (forward pod = X, sideways pod = Y).
  * Much less than 48 (for example 32): a pod wheel is not working. Each pod wheel must touch the floor, be pushed down by its spring and turn freely. Lift the robot, spin each pod wheel by hand and look for rubbing.
  * Both pods count right, but the Pedro tests still drive too far: run the Foresight Tuner (step 26).

- [ ] **24. Pinpoint Tuner, first half: directions.** Enter the name `pinpoint` and choose the goBILDA 4-bar pod.
  Push the robot straight **forward**, then straight to the **left**, when it asks. It tells you whether each pod is Forward or Reversed.

- [ ] **25. Pinpoint Tuner, second half: offsets.** On the last screen ("Offsets Identification"), turn the robot slowly **counter-clockwise** on the spot until the heading reads about **3.14** (half a turn), then press stop. It prints the two pod offsets in inches.
  **Run the whole Pinpoint Tuner three times** and use the **average** of each offset.
  Copy `xPodOffset`, `yPodOffset`, `xPodDirection` and `yPodDirection` into `localizerConfig` in the Pedro file.
  **You should see:** offsets within about 0.5 in of step 20 (-0.17 and -1.29).
  **If not:** if the three runs differ by more than 0.5 in, the spin was uneven: spin slower, exactly to 3.14. If the average and step 20 still disagree by more than 0.5 in, do step 25b.

- [ ] **25b. Spin test: does the robot really turn about the center-of-rotation mark?** Clear floor, 3 ft (1 m) all around, fresh battery.
  On the tuner page choose Tests, then "Localization Test". INIT and PLAY. The screen shows the **Pose**: x and y in inches, heading in radians, all starting at zero.
  With the right stick, turn the robot slowly **counter-clockwise** until the heading reads about **3.14**. Let go and write down x and y.
  Do it three times (STOP, then PLAY, sets the Pose back to zero) and average x and y.
  **You should see:** x and y both within about 1 in of zero. Then the Pedro file is right.
  **If not:** the robot turns about a point x/2 in **forward** and y/2 in to the **left** of the mark. In the Pedro file:
  new `yPodOffset` = old `yPodOffset` minus x/2, and new `xPodOffset` = old `xPodOffset` minus y/2. Run this step again.
  Then tell a mentor: every distance measured from the center of rotation must move by the same amount.
  With s = x/2 and t = y/2: `Robot.FRONT_EXTENT_IN` minus s, `REAR_EXTENT_IN` plus s, `LAUNCH_POINT_FORWARD_IN` minus s, `Vision.CAMERA_FORWARD_IN` minus s;
  `Robot.LEFT_EXTENT_IN` minus t, `RIGHT_EXTENT_IN` plus t, `LAUNCH_POINT_LEFT_IN` minus t, `Vision.CAMERA_LEFT_IN` minus t.
  Example: x = -5.8 in means the robot turns 2.9 in behind the mark, so `FRONT_EXTENT_IN` becomes 9.139 + 2.9 = 12.039 and `REAR_EXTENT_IN` becomes 8.661 - 2.9 = 5.761.

- [ ] **26. Foresight Tuner** (6 ft / 180 cm of clear floor in front and beside, fresh battery). It runs short tests: top speed forward and sideways, braking, turning and position correction.
  The robot drives, brakes and **coasts past its target** on every run. Keep the start values it shows (drive 48 in; 30 in/s; braking 36 in, minimum 15 in). Stand clear.
  At the end it prints a complete `foresightConfig` block. **Paste it over the old `foresightConfig`** in the Pedro file.
  **You should see:** the tuner ends and shows the block. (The 2026-11-30 run gave a top speed of about 63 in/s forward and 53 in/s sideways.)
  **If not:** if a test stops or the robot barely moves, check the battery and start the Foresight Tuner again.

- [ ] **27. Run Tests: Hold Test and Line Test.** On the tuner page choose Tests. The Hold Test holds the robot in place: push it a little. The Line Test drives a 48 in line.
  **You should see:** the robot returns to its place, and ends the Line Test within about 1 to 2 in of its target with no wobble.
  **If not:** run the Foresight Tuner again (step 26).

- [ ] **28. Run "PedroPathingAuto_Forward".** First check the signs with TeleOp "Pedro Pose Live" (group "1 Start here", motors off):
  push the robot forward 24 in (x about +24), left 24 in (y about +24), and turn it left (heading goes up).
  A sign that goes the wrong way is a wrong pod direction in the Pedro file, and makes a strafe run away: fix it first.
  Then choose Autonomous, "PedroPathingAuto_Forward", INIT, PLAY, with 4 ft (120 cm) clear in front. The robot drives 48 in forward and back.
  It stops itself if a leg takes over 6 s or the robot gets 60 in from its start (`SAFETY STOP`) and shows Pedro's x and y.
  **You should see:** it ends within about 1 to 2 in of where it began.
  **If not:** run steps 25 and 26 again.

- [ ] **29. Run "PedroPathingAuto_Strafe".** The same, sideways: 48 in to the robot's right and back. Keep 4 ft (120 cm) clear to the right.
  **You should see:** it ends within about 1 to 2 in of where it began.

- [ ] **30. Drive "Manual TeleOp".** TeleOp, group "0 Competition", "Manual TeleOp". INIT, then PLAY.
  Stand behind the robot with the robot facing **away from you**. Hold **View** for half a second (the gamepad blips twice). Drive with the sticks.
  It starts in **field-centric** drive: stick up drives away from you, stick right drives to your right, however the robot is turned. **Menu** switches to robot-centric and back.
  **You should see:** left stick forward = away from you, left stick right = to your right, right stick right = turns clockwise.
  Turn the robot a quarter turn and push the left stick forward again: it must **still go away from you**.
  **The heading test** (once, before or after PLAY). The screen line "Heading / pitch / roll (deg)" must read, with the robot level:
  a quarter turn **counter-clockwise** about **+90**; a quarter turn **clockwise** about **-90**; a half turn about **180**; pitch and roll near 0.
  Do all four: a wrong setting can pass the first turn and fail the rest.
  Until you hold View, the screen shows `HEADING NOT ZEROED: face the robot away from you and hold View (Back) for 0.5 s`. It must be gone before you drive field-centric.
  If the screen says **IMU FAILED**, the hub's gyro did not start: the robot drives robot-centric only. Tell a mentor.
  If **IMU LOST** shows while driving (long buzz), the gyro stopped answering for about 1 s: the robot drives robot-centric until it answers again (about 0.5 s of good reads). Then it goes back to field-centric by itself, unless the screen says `IMU came back: hold View (Back) to zero, then Menu (Start)` (the heading jumped): face the robot away from you, hold View, then press D-pad right. Tell a mentor.
  **If not:**
  * The heading changes the wrong way, or changes when you tilt the robot: the hub mounting settings are wrong. Our hub stands on a short edge, the "Control Hub" text facing the robot's **left** and the motor ports on **top**:
    `HardwareNames.HUB_LOGO_FACING = LEFT` and `HardwareNames.HUB_USB_FACING = BACKWARD`. Change one at a time, install (step 2) and test again. Ask a mentor if none pass.
  * "Manual TeleOp" goes the wrong way in robot-centric mode, or twists instead of driving straight: a wheel direction is wrong in `subsystems/MecanumDrive.java`. Ask a mentor.
  * In "BioBuzzRobot" (it drives with Pedro): set `Driving.BIOBUZZROBOT_FORWARD_REVERSED`, `BIOBUZZROBOT_STRAFE_REVERSED` or `BIOBUZZROBOT_TURN_REVERSED` to the other value (`true` or `false`), one at a time. A wrong wheel: redo step 23.

- [ ] **31. Run the Robot Check again** (step 8). Check that "Drive wheels" and "Pinpoint odometry" pass.
  **You should see:** PASS for both. Turning the robot on the spot should not slide its position more than about 3 in.
  **If not:** the pod offsets are wrong. Repeat steps 25 and 25b.

## Set up the Limelight camera

A **pipeline** is one saved set of detection settings inside the Limelight. The code uses **pipeline 0** and switches the camera to it at INIT.

- [ ] **34. Check the Limelight is in the robot configuration.** If the configuration already has `limelight`, tick this box.
  If not: Configure Robot, scan. The Limelight appears under Ethernet devices. Rename it `limelight`. Save and activate.
  **You should see:** the name `limelight` in the configuration.

- [ ] **35. Open the Limelight settings page.** The Limelight 3A has only **one** USB-C port, which is also its cable to the Control Hub.
  Unplug the camera from the Control Hub and plug it into the laptop (the laptop powers it). Wait 20 s. Then open:
  Windows `http://172.28.0.1:5801`, Mac or Linux `http://172.29.0.1:5801` (`http://limelight.local:5801` may also work).
  If none opens, use the **Limelight Hardware Manager** app: scan, then double-click the camera.
  On a new or reset camera, do step 37 (upload) first, then steps 36 and 36b. Then plug the camera back into the Control Hub's **blue** USB 3 port and wait 20 s.
  **You should see:** the Limelight page with the camera picture.
  **If not:** wait 20 s and try the other address. Try another USB-C cable.

- [ ] **36. Set up pipeline 0** like this. A new or reset camera: upload the team's file first (step 37), then check every row. Our camera: check the rows once, set the ID filter and do the exposure routine.

  | Tab | Setting | Value |
  |---|---|---|
  | Input | Pipeline type | Fiducial Markers |
  | Input | Resolution | 1280x960 (640x480 only if the frame rate is too low) |
  | Input | Stream Orientation | **Upside-down** (step 36b) |
  | Input | Black level | 0 |
  | Input | Sensor gain | start at 15 |
  | Standard | Family | AprilTag Classic 36h11 |
  | Standard | Marker size | **82.55 mm** (3.25 in). The default is 101.6 mm: you MUST change it |
  | Standard | ID filter | exactly `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45` |
  | Standard | Detector downscale | 2 (try 1 if the range is short) |
  | Standard | Crop / area | none; minimum area at its lowest |
  | Advanced | **Full 3D** | **ON** (without it there are angles but no distances) |

  **Exposure:** start at **1400** (the team's file). Raise it until a cluster of 4 tags is detected solidly from the shooting distance.
  Then drive and turn the robot, lower it until detection starts to fail, and back off a little. Write the value here: ____.
  Leave the camera pose on the Advanced tab at zero (the code does not use it).
  **You should see:** a green box around each HIVE tag in the picture.

- [ ] **36b. The camera is mounted upside down.** Two things follow.
  (a) **The picture.** In pipeline 0, tab **Input**, set **Stream Orientation** to **Upside-down**. This only turns the picture in the browser. It does **not** change `tx`, `ty` or any other number the camera sends.
  (b) **The numbers.** The numbers still come from the upside-down sensor, so left/right and up/down are backwards. The code turns them round with `Vision.CAMERA_RESULTS_ROLLED_180 = true`.
  That one switch turns `tx`, `ty` **and** the 3D position together. The three-move test (step 41) confirms it.
  Do **not** flip `Vision.TX_POSITIVE_IS_RIGHT` or `Vision.TY_POSITIVE_IS_UP` instead: those change one angle only, for a camera where only **one** angle is backwards.
  **You should see:** the picture the right way up; after step 41, `tx` goes up when the tag moves right in the picture, and `ty` goes down when you lift the back of the robot.
  **If not:** if the implied position of step 43 is mirrored even after step 41 passes, tell a mentor (`Vision.CAMERA_SPACE_CONVENTION`).

- [ ] **37. Upload the team's pipeline, and back it up.** The team's pipeline is `docs/limelight/AprilTagsFTC_pipeline0.vpr` (36h11, 82.55 mm, Full 3D on, downscale 2, Upside-down, exposure 1400). New camera firmware erases pipelines, so keep this file safe.
  **To upload:** on the Limelight page select pipeline 0, click the **upload** button next to the pipeline name and pick that file.
  **Then set the ID filter by hand:** the file's filter is EMPTY. Type `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45`, then download the pipeline over the file so the project copy has it too.
  **Backup by command** (PowerShell, in the project folder):
  `curl.exe "http://limelight.local:5807/pipeline-atindex?index=0" -o docs/limelight/AprilTagsFTC_pipeline0.vpr`
  (Type `curl.exe`: in PowerShell `curl` means another command.) If `limelight.local` does not open, use the camera's IP address.
  Redo the exposure routine of step 36 under the field's lights.
  The code never uploads a pipeline and does not check what slot 0 holds: look at `type=` in the Diagnostic (step 39). It must be an AprilTag type (`pipe_fiducial`).

- [ ] **38. Put the robot on the start place.** RED: front touching the audience wall, right edge 49.0 in from the red wall: in line with the HIVE, on tile C1 (the third tile from the red wall, in the row along the audience wall).
  BLUE: the same place turned half a turn around the field center: front touching the wall opposite the audience, tile D6.

- [ ] **39. Run "Limelight Diagnostic".** TeleOp, group "AutoShoot". INIT. Choose the alliance with D-pad left (red) or D-pad right (blue).
  Wait until the "Limelight" line shows the camera running: `connected=true pipeline=0 type=... fps=.. temp=..C cpu=..%`. Press PLAY. The robot does not drive.
  A **frame** is one result from the camera. A **tag** is one AprilTag. A **cluster** is the four tags of one HIVE cell.
  **You should see:** a "Frame" line with `OK`, and a line for every tag it sees.
  (`rejectedRange=` on the Frame line counts tags dropped for being out of range, once per camera frame.)
  **If not:** see the camera rows of [If something goes wrong](#if-something-goes-wrong).
  If the Frame line says `NO_RESULT` or `STALLED`, write down the "Frame clock" line under it and tell a mentor.

- [ ] **40. Frame and tag checks.**
  (a) The Frame line says `OK`, `new=true` flickers and `tags` is more than 0. If `tags` is 0: check the pipeline, exposure and pitch, and that the HIVE is in view.
  (b) The tag numbers are 30 to 45: red audience side 34-37, red far side 30-33, blue audience side 38-41, blue far side 42-45.
  (c) A tag line that says "no 3D" means Full 3D is off (step 36).
  (d) The tag line shows the family. It must be `36H11C` (step 36).

- [ ] **41. The three-move test.** This shows the camera's directions are right. Do it with `Vision.CAMERA_RESULTS_ROLLED_180` as shipped (the "Vision switches" line shows it).
  The camera looks out of the BACK, so the right side of the picture is the robot's **left**. `tx` is how far right of the middle a tag is, `ty` how far above (degrees).
  1. **Distance.** Hold the lens about **24 in** from a tag. The **last** number on the "Raw" line must be about 24. (At 24 in the cluster may read DOWN: that is normal here.)
  2. **Sideways.** Put the robot on the start place (step 38). Slide it about 6 in to **its right**: `tx` goes **up** and the cluster's `left` number **grows**. Slide it left: both go down.
     (No `centre` line? Watch `left=` on a tag's own line instead.)
  3. **Up and down.** Lift the back of the robot a few inches: `ty` goes **down**. Lower it: `ty` goes up.
  **You should see:** all three as written.
  **If not:**
  * `tx` **and** `ty` both backwards: set `Vision.CAMERA_RESULTS_ROLLED_180` the other way (`true` to `false`, or `false` to `true`). Install (step 2) and test again.
  * Only **one** is backwards: flip only that switch (`Vision.TX_POSITIVE_IS_RIGHT` or `Vision.TY_POSITIVE_IS_UP`).
  * `tx` and `ty` are fine but `left` goes the wrong way, or the distance move is wrong: ask a mentor.

- [ ] **42. UP or DOWN.** For the cell tipped up toward the robot, the screen must say `UP`. At the start of a match the RED audience-side cell and the BLUE far-side cell are UP.
  **You should see:** "CLUSTER ... UP  tags=4".
  **If not:**
  * `DOWN` or `UNKNOWN`: do step 41 again, from the start place (from about 24 in, DOWN is normal).
  * No `CLUSTER` line although tags show: the Diagnostic only shows the HIVE of the alliance chosen at INIT. Check the alliance and the tag numbers.
  * `UP` but no `centre`, `range` or `IMPLIED` lines: Full 3D is off, or a tag line says "no 3D". Fix step 36.

- [ ] **43. Implied position and range.** The line "IMPLIED robot position ... error vs stated: dx= dy=" should be within about **1 in**.
  **The range** is the distance from the **ball exit** to the aim point. To measure it: hold a tape level from the ball exit to the **foot line** of the HIVE frame at the end you shoot into, then **add 3 in**.
  Hold the robot at a range of 38, 59 and 79 in from a cluster and compare "range to aim point" with the tape.
  **You should see:** errors of about 1 in or less.
  The stated place is the middle of tile C1, 1.0 in from the step 38 place (in line with the HIVE), so dx of about -1 in (RED; +1 in BLUE) is the placement, not a camera error.
  Change the camera numbers only if dx is off by more than about 2 in, or dy or the range is off by more than 1 in.
  **If not:** correct `Vision.CAMERA_FORWARD_IN`, `CAMERA_LEFT_IN`, `CAMERA_HEIGHT_IN` and `CAMERA_PITCH_UP_DEG`. A height error shows as a range error; a pitch error shows as a range error that grows with distance.

- [ ] **44. Tidy up.** If you changed a camera number, keep its word VERIFY and install the code (step 2).
  After step 36b, run the Limelight Diagnostic once more (steps 39 to 43).
  In "BioBuzzRobot" the camera gives the robot's **position on the field**: any HIVE tag of either alliance works (2 or more tags of one cell also give the heading).
  The Pinpoint carries the position between sightings; the camera never writes the odometry. While the camera sees the UP cell it also steers the aim directly (`CameraServo`).

### Limelight go / no-go (before the field test)

Tick each box. If one fails, go to the step in brackets.

- [ ] The configuration has the Limelight named `limelight` (step 34). The Diagnostic says `connected=true pipeline=0`, an AprilTag type and fps above 0 (about 20 is normal). A much lower fps, or a Frame line of `STALE`: go back to downscale 2 or 640x480.
- [ ] Pipeline 0 is the team's AprilTag pipeline with the ID filter set (step 37) and Full 3D on (step 36).
- [ ] Marker size 82.55 mm and Stream Orientation Upside-down (step 36).
- [ ] Frame `OK`, `new=true` flickers and `tags` is above 0 from the shooting spot (step 40).
- [ ] At a blank wall the Frame line still says `OK` (no tags is a healthy answer).
- [ ] If the Frame line ever says `NO_RESULT` or `STALLED`, you wrote down the "Frame clock" line (step 39).
- [ ] The three-move test passes (step 41).
- [ ] The UP cell says `UP` (step 42) and the implied position is within about 1 in (step 43).
- [ ] `CameraServo.ENABLED` is `true` (the camera steers the aim).
- [ ] `AutoAimSettings.AutoShoot.REQUIRE_HIVE_CONFIRMATION` is `true` (never shoot at a cell the camera has not seen UP).
- [ ] You did not update the Limelight software before the field test. (If you did, upload the pipeline again: step 37.)
- [ ] Exposure written down: ____.

## Build the shot table

The shooter has one fixed angle. To reach the HIVE from different distances, the flywheel spins at different speeds.
The **shot table** `Shooter.SHOT_TABLE` lists, for several distances, the speed that scores. Each row is `{range in inches, speed in ticks per second}`.
Today it has three rows, `{30, 1125}`, `{37, 1125}` and `{43, 1125}`. It is marked TUNE: improve it with steps 45 to 51.

**The speed depends on the flywheel.** Same ranges (30 to 43 in), speed that scores:

| Flywheel | Speed (ticks/s) |
|---|---|
| goBILDA flywheel | 1300 |
| goBILDA flywheel + weight | 1175 |
| Squishy flywheel + weight (now) | 1125 |

Change the flywheel = check the shot again and set `Shooter.SHOT_TABLE` and `Shooter.MANUAL_TARGET_TPS` to the new speed.

**The range** is the distance from the **ball exit** (step 15) to the aim point, the middle of the cell's opening.
To measure it: a tape from the ball exit to the **foot line** of the HIVE frame at the end you shoot into, level with the floor, then **add 3 in** (2.95 in exactly).

**The anchor shot.** The robot's front against the audience wall, in line with the HIVE, scores at about 1125 ticks/s (squishy flywheel + weight).
Its range, **39.0 in**, is computed from the field and robot numbers, not taped. Step 19 checks it.

With the Kinetic laptop app, its **Shot table** card can record the rows and write them into the code: [`KINETIC.md`](KINETIC.md#build-the-shot-table-with-the-shooter-tuner).

- [ ] **19. Check the anchor range.** Work it out from your numbers: 51.2 (audience wall to the HIVE foot bar, or your step 18 number)
  minus (`Robot.FRONT_EXTENT_IN` plus the step 15 distance without its minus sign) plus 2.95.
  Example: 51.2 - (9.139 + 6.011) + 2.95 = 39.0 in.
  Then re-measure the distance from the ball exit to the cell opening center with a tape: robot front-on to the audience wall, in line with the HIVE, tape level from the lip of the ramp to the middle of the cell's opening (look from the side).
  **You should see:** the sum and the tape agree within about 0.5 in, near 39.0 in.
  **If not:** measure steps 15 and 18 again. If both still say something else (for example 38 in), write it down and tell a mentor:
  `AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN` and `Shooter.TUNER_START_RANGE_IN` (both 39.0) follow this number.

- [ ] **45. Set up.** Put the robot at a measured range from the HIVE, in line with the cell. Load one POLLEN. Everyone stands clear of the back of the robot.

- [ ] **46. Run "Shooter Tuner".** TeleOp, group "AutoShoot". INIT, PLAY. Press A to start the flywheel. D-pad up and down change the speed by 10 ticks/s (hold LB for 50). Wait for `at speed: true`.
  Hold B to feed one POLLEN and watch where it goes.
  **You should see:** "Flywheel RUNNING", the target and measured speeds, "Shots counted by dip", and your recorded rows.
  **If not:** if `at speed` never becomes true, see "flywheel never gets to speed" in the problem table.

- [ ] **47. Find the speed that scores, for at least three ranges between 30 and 43 in.** For each range, find the **lowest** speed that sends the POLLEN through the middle of the opening.
  Too fast flies over the cell. Hitting the outside of a cell is a foul.
  Set the range to your tape number with D-pad left and right (0.5 in a press, 2 in with LB held). Press Y to **record a row** (X clears them).
  Against the audience wall, in line, the range is at most 39.0 in. For longer ranges stand to one side (at most 30 degrees off the line: `AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG`). For shorter ones stand closer.
  **You should see:** at least three rows like `{30.0, 1125},`.

- [ ] **48. Paste the rows into `Shooter.SHOT_TABLE`**, sorted by range. The shipped rows ({30, 1125}, {37, 1125}, {43, 1125}) are for the squishy flywheel + weight (see the flywheel table above).
  The robot only stands where the table covers: from the first range + 1.5 in to the last range - 1.5 in (`Shooter.RANGE_MARGIN_IN`). A table that is too narrow gives `NO_FEASIBLE_POSE`.

- [ ] **49. Look at the dip.** Each POLLEN slows the flywheel a little. The tuner shows "Last feed: lowest speed ... (dip x%)".
  Set `Shooter.SHOT_DIP_FRAC` (now 0.05) to about **half the smallest dip** you see: a dip of 4 % is 0.04, so type 0.02.
  The robot counts a shot by this dip. If `SHOT_DIP_FRAC` is too small, the flywheel never gets back above the dip line and the robot counts **zero shots**. If you see "shots counted = 0", raise it a little.

- [ ] **50. Check the feeder.** `Shooter.FEEDER_FORWARD_POWER` (0.3) should push one POLLEN at a time. Check `Shooter.FEED_SECONDS_PER_SHOT` (0.9 s).
  If the feeder turns the wrong way when it feeds, set `Shooter.FEEDER_INVERTED` to `true`.

- [ ] **51. Install the code again** (step 2).

## Try auto-shoot on the field mat

- [ ] **52. Place the robot** on the start place (step 38): RED, front touching the audience wall, tile C1, in line with the HIVE. Put in at most 4 POLLEN.
  Measure from the wall to the robot's **edges**, never to the tape mark.

- [ ] **53. Start "BioBuzzRobot".** TeleOp, group "AutoShoot". INIT. Choose the alliance with D-pad left (red) or D-pad right (blue). The gamepad light turns red or blue.
  **You should see:** "Drive: Pedro + Pinpoint", "Gyro: hub IMU ok", "Placeholders still to measure", the Vision line, and "START POSE: NONE ...".
  If an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen. If the robot was moved after the autonomous, never use AUTO.
  Press **D-pad up** until it says **START PLACE** (the robot stands on the start place; the order is NONE, AUTO, START PLACE).
  **If not:** "LEGACY drive" means Pedro or the Pinpoint did not start (check the name `pinpoint` and the cable). An error that names a setting: fix that number and run again.

- [ ] **54. Press PLAY.** The robot now assumes it stands on the start place until the camera checks it.
  **You should see:** `Position: KNOWN ... (start pose: the camera has not checked it yet)`, then within a second `Position: KNOWN` with `set by: the camera (HIVE tags)`.
  With START POSE: NONE the line says `UNKNOWN` until the camera sees HIVE tags.

- [ ] **55. Hold D-pad up.** Watch the screen and your hands.
  **You should see, in order:** `Planning` (may flash by), `Driving to the scoring pose` (skipped if already in place), `Aligning`, `Feeding`, `Done: 4 shot(s)`.
  The gamepad buzzes once when the robot arrives and twice when it is done.
  **If not:** read the `Waiting: ...` or `Stopped: ...` line and look it up in the tables below.

  **`Waiting:` the feeder is paused until this clears** (the first reason in this order is shown):

  | Word | Meaning | What to do |
  |---|---|---|
  | `POSE_UNTRUSTED` | The robot does not know its field position. | Let the camera see HIVE tags. |
  | `HIVE_UNCONFIRMED` | The camera works but has not yet confirmed which cell is UP. | Keep the UP cell's tags in view. |
  | `TAGS_LOST` | The UP cell's tags disappeared (the HIVE may be tipping). | Wait. Keep the HIVE in the camera's view. |
  | `OUT_OF_RANGE` | The range is outside the shot table. | Step 48: add rows. |
  | `ROBOT_MOVING` | The robot is not still yet. | Wait. |
  | `HEADING_ERROR` | The shooter does not point at the cell yet. | Wait. |
  | `FLYWHEEL_NOT_AT_SPEED` | The flywheel is not at speed. | Problem table: "flywheel never gets to speed". |
  | `VOLLEY_COMPLETE` | 4 shots fired (rule G407). | Let go. |

  **`Stopped:` the robot gave up; you have the sticks until you let go of D-pad up:**

  | Word | Meaning | What to do |
  |---|---|---|
  | `NO_POSE` | The position is unknown. | Let the camera see HIVE tags, then press again. |
  | `NO_FEASIBLE_POSE` | No safe spot to shoot from. | Step 48 (table too narrow), or drive to open floor. |
  | `APPROACH_TIMEOUT`, `APPROACH_STALLED` | Driving to the spot took too long, or the robot was blocked. | Clear the way. Check the Pedro tuning (steps 26 to 29). |
  | `ALIGN_TIMEOUT` | It could not settle on the aim in time. | Check the camera (steps 41 to 43). |
  | `SPINUP_TIMEOUT (gate: ...)` | The feeder was never allowed to run. The word after `gate:` is the `Waiting:` reason. | Look that word up above. |
  | `DRIVER_OVERRIDE` | You pushed the left stick hard. | Let go of D-pad up and press it again. |
  | `HIVE_NOT_VISIBLE` | The camera sees no tags (after about 1 s). | Steps 40 to 42. |
  | `FEED_TIMEOUT` | No shot was counted. | Step 49 (`Shooter.SHOT_DIP_FRAC`). |

- [ ] **56. Let go mid-way.** Start again and let go of D-pad up while the robot drives.
  **You should see:** the robot stops and gives you control at once.

- [ ] **57. Tip the HIVE and shoot again.** Tip the HIVE by hand or by shooting, then hold D-pad up again.
  **You should see:** the robot drives to the other side and shoots at the other cell. If it goes to the wrong side, let go of D-pad up and check the camera steps.
  **If not:** see the row "wrong side" in the problem table.

- [ ] **58. Repeat for BLUE.** Choose BLUE at INIT with D-pad right. Start in tile D6, front against the wall opposite the audience.
  **You should see:** the same messages as in step 55.

- [ ] **59. Check the auto-aim with and without tags in view.** No start pose is needed (START POSE: NONE).
  Stand the robot a few feet from the HIVE with its back toward it, so the camera sees the tags. INIT "BioBuzzRobot", PLAY. Wait for `Position: KNOWN`, then hold D-pad up.
  **You should see:** `Aligning`: the camera steers the robot onto the cell at about 39 in, then `Feeding`.
  **Then without tags:** drive the robot so its front faces the HIVE (the camera looks away), still on the scoring side, and hold D-pad up.
  **You should see:** `Driving to the scoring pose` (it turns its back to the cell on the way), then `Aligning` and `Feeding`. From the far side of the HIVE it drives around the HIVE, never through it.
  **If not:**
  * `NO_POSE`: the `Position` line said `UNKNOWN`. Let the camera see HIVE tags first.
  * It drives to a wrong place: let go, compare the `Position` line with the tape (step 43) and write it down.
  * It turns the wrong way while the camera steers: step 41.
  * It drives past the 39 in spot and back: lower `CameraServo.MOVE_KP`. It stops short: raise `CameraServo.MOVE_MIN_POWER` or `TURN_MIN_POWER`.
  * It turns left-right at the aim point (hunts): below about 5 deg every turn uses `TURN_MIN_POWER`, so `TURN_KP` does not help there.
    The code already takes off the turn made since the camera's image (about 0.1 s old) and stops the turn early by the coast.
    It swings past the aim point and back: raise `CameraServo.TURN_COAST_SEC` (0.10 -> 0.15). It stops short of the aim: lower it.
    Then try, one at a time (set in INIT): `CameraServo.DEADBAND_EXIT_RATIO` 2.5, or `TURN_MIN_POWER` 0.08 (not lower than the power that still turns the robot).
    Also read Kinetic `Robot/LoopMs`: a slow loop makes it worse.

## Autonomous

The "Auto Route Picker" runs an autonomous route. All routes, and how to choose one, are in [`AUTOS.md`](AUTOS.md).

- [ ] **60. Start the picker and choose.** Do steps 22 to 29 first: the picker needs Pedro and the Pinpoint.
  Autonomous, group "2 Autonomous", "Auto Route Picker". INIT. Connect gamepad 1 (**Menu and A** together).
  The screen opens on **route 8, `self_shoot_only`** (the robot never moves): it shows `Route 8/25: SAFE: shoot 4, stay`, and the first line says `>>> READY`.
  D-pad down and D-pad up move through the list (it wraps round). Then press D-pad left (RED) or D-pad right (BLUE).
  Routes 1 and 2 (`red_b1`, `red_c1`) are REFUSED (they drive through a wall or the HIVE). They are kept only as examples.
  **The order to test the routes, safest first, is section 4 of [`TEST_DAY.md`](TEST_DAY.md).** It starts with route 9 `self_leave_park` (no shooting) and route 8 `self_shoot_only`.
  **If the shooter is broken:** route 9 `self_leave_park` (no shooting, no camera: it leaves the wall and parks).
  **You should see:** `Route N/25: <short name>` (route 9 `self_leave_park` is `SAFE: no shooting, park`) and `RED alliance` or `BLUE alliance`.
  **If not:**
  * The D-pad does nothing: the gamepad is not connected. Press Menu and A again.
  * The first line says `>>> REFUSED, EVERY route: odometry failed (reason)`: Pedro or the Pinpoint did not start, or the Pinpoint is not `READY`. Check the name `pinpoint`, its I2C cable and both pod cables (step 23b), restart the robot app, and use "Manual TeleOp" meanwhile.

- [ ] **61. Place the robot with a tape measure.** Read the `Start <tile>:` line: **where to put the robot**. Put the side that faces the wall **on** the wall, square to it.
  Measure from the wall to the robot's **edge**, never to the tape mark.
  **You should see:** the distances on the screen match your tape.
  **If not:** move the robot. Never start from a different place: the robot believes it stands where the screen says.

- [ ] **62. Wait for READY, clear the path, stand back, press PLAY.** There must be no `Camera ...` line (it shows only when the Limelight is not working).
  **You should see:** `>>> READY` on the first line. After PLAY the robot follows the route. The screen shows the step, the POLLEN it holds and the time left. Then it stops.
  **If not:** `>>> REFUSED: <short reason>` means the robot will not move: fix it or pick another route (the full reason shows after PLAY; route ERRORs are in [`autos/index.html`](autos/index.html)). A `Camera` line: check the Limelight's cable, power and name before you run. During a run, press STOP and read the `PROBLEM` line.
  What has not been checked on the robot yet is listed at the end of "Run it on the robot" in [`AUTOS.md`](AUTOS.md).

## If something goes wrong

| What you see | What to try |
|---|---|
| A TeleOp refuses to start at INIT, with a message about errors | The message names the setting. Fix that number. ("Manual TeleOp" stops only for errors in the settings it uses.) |
| The Driver Station does not list the OpModes | Run step 2 again. |
| Stick forward, robot goes backward (or slides or turns the wrong way) | "BioBuzzRobot": flip `Driving.BIOBUZZROBOT_FORWARD_REVERSED`, `BIOBUZZROBOT_STRAFE_REVERSED` or `BIOBUZZROBOT_TURN_REVERSED` (`true` / `false`), one at a time. "Manual TeleOp": ask a mentor (`subsystems/MecanumDrive.java`). |
| The robot twists instead of driving straight, or the Robot Check says a wheel went backward | A wheel direction is wrong. Do what the Robot Check advice says: there are two copies. Pedro: redo step 23. "Manual TeleOp": the matching `setDirection` in `subsystems/MecanumDrive.java` `configureMotors()` (ask a mentor; it is the opposite value). Run the Robot Check again and check that "Manual TeleOp" drives straight (step 30). |
| The Pedro tuner page does not open | The laptop must be on the robot's Wi-Fi and the Driver Station must stay connected. Try `http://192.168.43.1:10158` again. |
| "BioBuzzRobot" says "LEGACY drive" | Pedro or the Pinpoint did not start. Check the name `pinpoint`, the cable and the Robot Check Pinpoint check. |
| The camera is not seen: "NO Limelight", `NOT_CONNECTED`, `NO_RESULT`, `STALE`, `STALLED` or `WRONG_PIPELINE` | Check the cable in the blue port. Wait 20 s after power-on. The name must be exactly `limelight`. Pipeline 0 must be the AprilTag pipeline (steps 36 and 37). |
| The camera sees no tags | Check pitch, exposure (redo it under the field's lights), marker size 82.55 mm, the ID filter and Full 3D (steps 36 and 37). Is the HIVE in view? |
| The flywheel never gets to speed (`FLYWHEEL_NOT_AT_SPEED`, `SPINUP_TIMEOUT`) | Use a fresh battery. Check the flywheel cable and encoder (Robot Check). The target must stay below about 2800 ticks/s. `Shooter.AT_SPEED_BELOW_FRAC`, `AT_SPEED_ABOVE_FRAC` and `AT_SPEED_RISE_SEC` set the "at speed" window. |
| The robot will not shoot | Read the `Waiting:` or `Stopped:` line and use the tables in step 55. |
| A POLLEN is **jammed** in the indexer or the flywheel | Hold **Y** (the indexer runs slowly backward) or **B** (the flywheel runs slowly backward). In "BioBuzzRobot", let go of D-pad up first. A POLLEN stuck in the front: hold **A** (roller) or **X** (corner servos). If it will not come free, switch the robot off and free it by hand with a mentor. The jam speeds are `Shooter.FEEDER_REVERSE_POWER` and `Shooter.FLYWHEEL_UNJAM_POWER` (0.15 each; never above 0.5). |
| Every shot at one distance is high or short | "BioBuzzRobot": change that row of `Shooter.SHOT_TABLE` (lower speed for high, higher for short). "Manual TeleOp": press D-pad up or down until it scores, write the speed down, and after the match set `Shooter.MANUAL_TARGET_TPS` to it and `Shooter.MANUAL_MIN_TPS` to about three quarters of it (now 822 of 1125). |
| Shots are wrong only beyond some distance | Add table rows out to that distance. |
| Every shot lands to one side | Is the ball exit really where `Robot.LAUNCH_POINT_LEFT_IN` says? |
| The volley ends with 3 or fewer although 4 were fed | Raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` (1.8 s). Or `Shooter.SHOT_DIP_FRAC` is too big. |
| It counts shots that did not happen | `Shooter.SHOT_DIP_FRAC` is too small, or raise `Shooter.SHOT_REFRACTORY_SEC`. |
| It counts no shots although balls leave | `Shooter.SHOT_DIP_FRAC` is too small (step 49). Raise it a little. |
| It feeds two POLLEN at once, or jams | Change `Shooter.FEEDER_FORWARD_POWER`. Check `Shooter.FEED_MODE` = `GATED_PER_BALL` and `Shooter.FEED_SECONDS_PER_SHOT`. |
| The feeder runs the wrong way | Set `Shooter.FEEDER_INVERTED` to `true`. |
| "BioBuzzRobot" creeps when you let go of the sticks | Raise `Driving.BIOBUZZROBOT_STICK_DEADBAND` a little. |
| One shot, then a long pause | Lower `Shooter.AT_SPEED_RISE_SEC`, or raise `Shooter.AT_SPEED_BELOW_FRAC` a little. |
| It goes to the wrong side after a tip | Let go of D-pad up. Check the camera steps (the camera alone decides which cell is up). Settings: `AutoAimSettings.Tags.HIVE_CONFIRM_FRAMES`, `HIVE_CONFIRM_SEC`, `HIVE_LOST_SEC`. |
| It switches sides in the middle of a volley when nothing tipped | Raise `AutoAimSettings.Tags.HIVE_LOST_SEC` (the tags were blocked for a moment). |
| It swings wide near the wall or the HIVE | Lower `AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN` or `WALL_CLEARANCE_IN`. Check the robot size numbers. |
| The camera says DOWN for the UP cell | Step 41. If `tx` **and** `ty` are both backwards, set `Vision.CAMERA_RESULTS_ROLLED_180` the other way. (From about 24 in, DOWN is normal.) |
| Tags show but no cluster line in the Limelight Diagnostic | The Diagnostic shows only the HIVE of the alliance chosen at INIT: RED tags 30 to 37, BLUE tags 38 to 45. Check that all four tags of the cell are in view, the marker size and Full 3D. |
| In the Pedro tuners or tests the robot drives much farther than 48 in (or the tuner prints offsets of 0) | Run "Pinpoint Live" (step 23b). FAULT or zero ticks = a pod cable or port. About 32 in for a real 48 in = a pod wheel is not pressed on the floor or does not turn freely. |
| The position slowly drifts | Normal between camera sightings; the next HIVE tag in view corrects it (the `last camera fix` line). If the `gyro` line says `(gyros disagreed)`, check the Pinpoint cable (`AutoAimSettings.Positioning.HEADING_SOURCE`). If it says the hub IMU turns the wrong way, fix `HardwareNames.HUB_LOGO_FACING` / `HUB_USB_FACING` with the step 30 heading test (ask a mentor). |
| The `Position` line stays `UNKNOWN` | The camera must see 2 or more tags of one HIVE cell (back of the robot toward the HIVE). The text in `[last image: ...]` says why the last image was not used. |

## Reference: the robot configuration

Keep this table for the day a configuration is lost (a new Control Hub, a reset, or only "Rookie Team" in the list).
On the Driver Station open the three-dot menu, then Configure Robot, and make one entry for each part.

* **The names must be exactly as written, capital letters included.**
* **Each part must be set on the port it is really plugged into.** A part on the wrong port shows up as dead. For the Pinpoint the error is "Error communicating with I2C device(s) 'pinpoint'". The Pinpoint is on I2C **bus 3**.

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

A copy of that configuration is `robot-config/Competition.xml`. These names are in `HardwareNames.java`. A **continuous-rotation servo** spins like a motor instead of turning to an angle. Save the configuration and make it active.
**You should see:** the configuration name on the Driver Station main screen.
**If not:** a name wrong by one letter or one capital is the usual reason.

## How it works, in ten lines

1. The Pinpoint (two small wheels and a gyro) tracks the robot's pose. Pedro drives to a pose using it.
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
On the robot (2026-11-30), camera-first auto-aim reached `Feeding`. Driving to the scoring pose by field position has not been tested on the robot yet.

## Measure later, for the planned autonomous routes

You do not need these on a normal robot day. They feed the route planner ([`AUTOS.md`](AUTOS.md)).
`Auto.` names are in `BioBuzzConstants`. If a number in `GameRules.java` looks wrong, tell a mentor instead of changing it.

* **HIVE tip numbers.** FIRST's field guides say an empty cell tips with the 8th POLLEN (7 do not) and a cell with the 3 NECTAR tips with the 3rd POLLEN (2 do not).
  Check it on your HIVE: 3 NECTAR gently at the back of the UP cell, then 2 POLLEN (no tip), then 3 (tip); an empty cell with 7, then 8.
  Weigh a few POLLEN and NECTAR on a kitchen scale (AndyMark lists 0.055 lb and 0.091 lb): the code counts one NECTAR as 5/3 POLLEN (`GameRules.NECTAR_POLLEN_EQUIVALENT_NUMERATOR` and `_DENOMINATOR`).
* **Where tipped balls land.** Tip a HIVE. Mark where the first balls touch the floor, measured out from the HIVE's middle line, and time how long until everything stops rolling:
  `GameRules.TIP_SPILL_REACH_IN` (40 in), `TIP_SPILL_MARGIN_IN` (6 in), `TIP_SPILL_CLEAR_SEC` (3 s). A robot may not catch what a tipped HIVE releases (rule G409).
* **Does the 4th POLLEN go in?** Film a volley of 4 at a HIVE that the 3rd POLLEN tips. Count frames: how long a POLLEN is in the air (`Auto.BALL_FLIGHT_SEC`, 0.5 s), and how long from the tipping POLLEN landing until the feeder stops (`Auto.TIP_STOP_LATENCY_SEC`, 0.85 s).
* **The partner team.** Ask whether their autonomous shoots the first tip of the HIVE, and when it is done: `Auto.PARTNER_FIRST_TIP_DONE_SEC` (12 s is a guess).
* **LEAVE and the wall.** Ask a referee whether a robot touching the wall in the LOADING ZONE at the end of AUTO keeps LEAVE (`AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN`, 1.5 in).
* **The FLOWER pick-up.** One flat intake wheel slides into the bottom POLLEN of a FLOWER and rolls it out over the ring's lip. Try it by hand with both wheels,
  then run the route `test_flower_pickup`.
  The numbers: `Auto.FLOWER_WHEEL_START_OFFSET_IN`, `FLOWER_WHEEL_PRESS_OFFSET_IN`, `FLOWER_WIGGLE_PUSH_HOLD_SEC`, `FLOWER_WIGGLE_RELEASE_HOLD_SEC`, `FLOWER_WIGGLE_TURN_SEC`, `FLOWER_WIGGLE_CYCLES_PER_POLLEN` and `FLOWER_CHASSIS_CLEARANCE_IN`.
  The POLLEN starts OUTBOARD of the pressing wheel (`FLOWER_WHEEL_BALL_INBOARD` = false): that works best on the robot.
  The robot slides sideways about 3.1 in toward the ball and back, facing the wall. The spinning wheel must pull the ball toward the robot.
  Watch the robot during one wiggle: the chassis must stay off the FLOWER plate and the heading must not drift.
  Also measure the real FLOWER: wall to the middle of the POLLEN stack (drawing: 2.634 in), the hole the bottom POLLEN sits in (3.04 in; rule book 2.79 in), the height of the ring's lip (0.35 in; rule book 0.43 in),
  and which parts of the robot are taller than 11.44 in (the FLOWER's wall bracket sticks out 1.67 in from the wall at 11.44 to 11.84 in up).
  With the ball outboard the slide reaches in the model (a turn cannot: with the ball inboard the wheels fall about 0.9 in short). Check whether the robot body can drive over the 0.35 in bottom ring (ground clearance is about 0.94 in), and tell a mentor.
  Details: "Taking POLLEN from a FLOWER" in [`AUTOS.md`](AUTOS.md).
* **The real top of the Limelight** (`Robot.HEIGHT_IN`, about 15 in): measure from the floor to the very top of the camera. The planner adds 1 in (`AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN`, 16 in) to decide which parts of the HIVE the robot can pass under.
* **The lane under the HIVE** (only if a route uses it): the distance between the inner faces of the two foot bars (about 45.5 in), and between the leg stubs at your tallest part's height. Push the robot through by hand with the camera on: nothing may touch.
