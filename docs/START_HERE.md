> **Test day? Use the short tick-box list [`docs/TEST_DAY.md`](TEST_DAY.md): it follows this guide step by step.**

# Start here: your first day with the robot

This is the one guide for the robot day. You do not need to have run an FTC robot before. Do the steps in
order, tick each box, and read the "You should see" line after every step. If you do not see it, read the
"If not" line. If that does not help, ask a mentor before you go on.

> **TEST-DAY ORDER (robot tests). Do these in order and tick the boxes below.**
> 1. **Robot check:** step 5, then steps 7 to 10.
> 2. **Drive and field-centric heading:** step 30. Robot facing away from you, hold View 0.5 s, then do the heading test. No Pedro needed.
> 3. **Limelight Diagnostic:** steps 34 to 44 (step 38 is the start place, step 39 runs it), then the go / no-go list. No Pedro needed.
> 4. **Pedro and Pinpoint:** steps 22 to 26, then the tests 27 to 29. Items 6 and 7 of this list need them.
> 5. **Shot table:** step 19, then steps 45 to 51 (the Shooter Tuner needs no Pedro).
> 6. **Auto-aim and auto-shoot volley:** steps 52 to 58 ("Aligning" is the aim, "Feeding" is the volley).
> 7. **Auto Route Picker:** steps 60 to 62.
>
> **Later, not needed for these tests:** steps 17, 18, 21 and 59, and "Measure later" at the end.

> **Event day only (automatic shooting is not ready): use "Manual TeleOp"** (TeleOp, group "0 Competition"). You aim and shoot by hand.
> **Hold the right trigger to shoot:** the flywheel spins up and the feeder pushes POLLEN in as soon as the flywheel is fast enough, and when you let go the flywheel brakes to a stop at once.
> **Hold the right bumper to take POLLEN in.** Hold the left bumper to drive slowly while you aim. Every mechanism has a hold-to-reverse button:
> right bumper (indexer), B (shooter wheel), A (intake roller), X (the two corner servos, the "feelers"). All the buttons are in the [Controller map](#controller-map).

> **Which build is this?** This branch is `main` (the competition build, manual controls) **plus** field-centric drive (D-pad right switches, hold View to set the heading) and the Limelight fixes.
> Neither is tested on the robot yet. On `main` the Manual TeleOp drives robot-centric and D-pad right and View do nothing. Make any event-day change on `main`, not on this branch.
>
> **Event day, only these steps:** 2 (install), 3 (pair), 5 (check the OpMode lists) and 30 (drive the Manual TeleOp).
> **Event day, skip:** the Pedro tuners (22 to 29), the Limelight (32 to 44), the shot table (45 to 51), auto-shoot (52 to 59) and autonomous (60 to 62).
>
> **Before every match (about 60 seconds):** fresh battery; the Driver Station shows the configuration name; "Manual TeleOp" (group "0 Competition") is selected and INIT shows no error; at most 4 POLLEN; gamepad paired; robot facing away from you, then hold View 0.5 s until two blips (zeroes the field-centric heading). The line `HEADING NOT ZEROED` must be gone from the screen.
> Drive it once (stick forward, stick right, turn right), press each reverse button, and check that the flywheel stops when you let go of the right trigger.
> A long "Placeholders still to measure" list at INIT is normal: those numbers are for planning autonomous routes.
>
> **Autonomous:** do not run "RedAlliance_C1" (it drives through the HIVE frame), "RedAlliance_B1" (it turns into the wall) or "AutoPath" (a test) in a match. After AUTO ends, the Driver Station preselects "Manual TeleOp" (check the name), then INIT and PLAY. The robot is probably not facing away from you now: turn it to face away and hold View 0.5 s, or press Y for robot-centric drive.

**Contents**

* [What this robot does and what you need](#what-this-robot-does-and-what-you-need)
* [How to read this guide](#how-to-read-this-guide)
* [Get the code onto the robot and connect](#get-the-code-onto-the-robot-and-connect) (steps 1 to 6; the configuration of step 4 is done)
* [Run the Robot Check](#run-the-robot-check) (steps 7 to 10)
* [Measure the robot](#measure-the-robot) (steps 11 to 21; done: 11 to 16 and 20; later: 17, 18 and 21; step 19 sits in the shot-table part)
* [Tune driving with Pedro](#tune-driving-with-pedro) (steps 22 to 31)
* [Set up the Limelight camera](#set-up-the-limelight-camera) (steps 32 to 44; steps 32 and 33 are done)
* [Build the shot table](#build-the-shot-table) (steps 19 and 45 to 51)
* [Controller map](#controller-map) (every button, for every OpMode)
* [Try auto-shoot on the field mat](#try-auto-shoot-on-the-field-mat) (steps 52 to 59)
* [Autonomous](#autonomous) (steps 60 to 62: the Auto Route Picker)
* [If something goes wrong](#if-something-goes-wrong)
* [Reference: the robot configuration](#reference-the-robot-configuration) (the table of names, for the day a configuration is lost)
* [How it works, in ten lines](#how-it-works-in-ten-lines)
* [Measure later, for the planned autonomous routes](#measure-later-for-the-planned-autonomous-routes)

## What this robot does and what you need

**The game.** The game is BIOBUZZ. Each alliance has one **HIVE** with two **cells**, one on the audience side and
one on the far side. Exactly one cell is tipped **UP** (it can score). You score by launching **POLLEN** (the balls)
into the UP cell. Enough POLLEN **tips** the HIVE: the UP cell swings down and the other cell comes up. At the
start of a match the UP cell holds 3 **NECTAR** (heavier balls), so the first tip needs only 3 POLLEN. We start with 4
POLLEN, so one is spare. After a tip the new UP cell is empty, so every later tip needs 8 POLLEN. A robot may hold at most
4 POLLEN. Launching into the DOWN cell, or into the outside of a cell, is a foul (rule G417).

**The robot.** It is a goBILDA StarterBot with mecanum wheels (wheels that let it slide sideways). The
**intake** is at the front. The **shooter** is at the back: a **flywheel** (a fast spinning wheel that throws the
POLLEN) and a **feeder** (also called the indexer: a servo that pushes one POLLEN at a time into the flywheel). A
**Limelight** camera on top faces the back, like the shooter (it is mounted upside down: see step 36b). It finds **AprilTags** (black and white square codes
with a number) on the HIVE.

**What it can do for you.** This is the **"BioBuzzRobot"** OpMode (a TeleOp: the driver-controlled part of a match). In it, **hold D-pad up** and the robot drives
itself to the closest legal spot in front of the UP cell, turns its back to the cell, aims with the camera and
shoots every POLLEN it holds. Let go and you have control again. (In the "Manual TeleOp", D-pad up makes the shooting speed faster and nothing drives itself.)

**You need:**

* a laptop with Android Studio and this project;
* the Robot Controller (**RC**: the Control Hub, or a phone, on the robot) and a **Driver Station** (**DS**: the phone or tablet app you use to start programs);
* an Xbox-style gamepad (the Xbox controller or the Logitech F310);
* a charged robot battery, USB cables, a tape measure, painter's tape, a ruler;
* blocks to hold the robot with its wheels in the air;
* a big sheet of paper and a marker pen (only if you ever redo step 12);
* a clear stretch of smooth floor, about 6 ft (180 cm) in each direction;
* a field mat or field with a HIVE, and some POLLEN.

**Safety rules for the whole day:**

* Put the robot on blocks (all four wheels in the air) whenever a step says so.
* Keep hands, hair and loose sleeves away from the wheels, the front rollers and the back flywheel.
* Take the POLLEN out of the robot before a motor test (the shot table steps need one POLLEN).
* One person always holds the Driver Station and is ready to press **STOP**.
* When the robot drives itself (only in "BioBuzzRobot"), stand clear. Let go of D-pad up to take control back. (In the "Manual TeleOp", D-pad up only makes the shooting speed faster.)
* Shoot only into the cell that is UP.

## How to read this guide

* Steps have a box and a number: `- [ ] 12.` Numbers go from 1 to 62; a few steps also have a letter (23b, 25b, 36b). A step ticked `- [x]` is **already done** (the robot configuration and most of the measuring): it stays as one line with its result, so every step number still means the same thing everywhere in this guide.
* Names in `code style` are real names in the code. Units are in the name: `_IN` is inches, `_DEG` degrees, `_SEC` seconds, `_TPS`
  ticks per second. A **tick** is one count of a motor's encoder (its built-in rotation counter), so "ticks per
  second" is a speed.
* An **OpMode** is one program that the Driver Station can start. Its name is shown in quotes, like "00 Robot Check".
* The **robot configuration** is the list of motors, servos and sensors, each with a name, that you save on the Driver
  Station. The code finds every part by that exact name, capital letters included.
* ★ marks the measurements that matter most for shooting.

**The constants file.** Every number you will change is in one file. In Android Studio press `Shift` twice and type
`BioBuzzConstants`. Its path is `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BioBuzzConstants.java`. A **constant** is a named number.
Names are written `Group.NAME`, for example `Robot.FRONT_EXTENT_IN` is the constant `FRONT_EXTENT_IN` inside the
block called `Robot`. Press `Ctrl+F` to find a name.

Above every number is a comment that starts with one word. You will see these words on the robot screen too:

| Word | Meaning |
|---|---|
| FIXED | From the rule book or the field drawing. Do not change. |
| ADD | A placeholder that waits for your measurement. |
| VERIFY | Probably right. Check it once. |
| TUNE | A start value that you will adjust by testing. |
| MEASURED | Our own tape measurement, with its date. Measure it again if the robot changes. Do not tune it. |
| Derived | Worked out from other numbers. Do not change it: change the numbers it is made of. |

**How to change a number** (every time):

1. Type the new number in the constants file.
2. If its word was ADD, change the word in the comment to VERIFY (or TUNE), and delete the number's name from the
   list called `PLACEHOLDERS` near the top of the file. (Both TeleOps, "Manual TeleOp" and "BioBuzzRobot", print that list at INIT as "Placeholders still to
   measure". A test checks that the list and the words agree.)
3. Press the green Run button again (step 2) to install the new code on the robot. It takes about a minute.

A second file, `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/Constants.java`, holds the settings for **Pedro**, the
driving library. We call it the **Pedro file**. Pedro's own tuners write its numbers (steps 23 to 26).

## Get the code onto the robot and connect

- [ ] **1. Open the project and charge the battery.** Open this project in Android Studio and wait until the
  progress bar at the bottom ends. Charge the robot battery.
  **You should see:** no red errors in the build messages.
  **If not:** ask a mentor. Do not change code files to "fix" a build error.

- [ ] **2. Install the code on the robot.** Plug the laptop into the Robot Controller with a USB cable. Choose `TeamCode`
  in the box next to the green Run triangle and press Run.
  **You should see:** "BUILD SUCCESSFUL" and then the app opens on the Robot Controller.
  **If not:** try another cable (some cables only charge). Make sure the Robot Controller is switched on.

- [ ] **3. Switch the robot on and pair the Driver Station.** On the Driver Station open the three-dot menu, then Settings,
  then the pairing page for your Robot Controller, and choose your robot.
  **You should see:** the Driver Station shows the robot battery voltage and a ping time (in milliseconds).
  **If not:** switch the robot off and on, and pair again.

- [x] **4. Open the robot configuration.** Done (2026-11-13): the configuration is saved and active on the Control Hub, and the stable code works with it. The table of names is in [Reference: the robot configuration](#reference-the-robot-configuration). Each part must be set on the port it is really plugged into (the Pinpoint is on I2C **bus 3**). If the Control Hub ever loses its configuration (the list shows only "Rookie Team"), make it again from that table.

- [ ] **5. Look at the OpMode lists.**
  **You should see:** under TeleOp: "Manual TeleOp" (group "0 Competition"), "00 Robot Check" and "Pinpoint Live" (group "1 Start here"), "BioBuzzRobot", "Limelight Diagnostic" and "Shooter Tuner" (group "AutoShoot").
  Under Autonomous: "Auto Route Picker" (group "2 Autonomous"), "RedAlliance_B1", "RedAlliance_C1", "RedAlliance_LeavePark", "PedroPathingAuto_Forward", "PedroPathingAuto_Strafe" and "AutoPath".
  You will also see "IntakeTest", "LauncherTest" and "MecanumDriveTest" with no group: they are old single-part tests, so ignore them ("IntakeTest" spins the roller at full power as soon as you press PLAY; "MecanumDriveTest" now stops all four wheels when you press STOP).
  **If not:** step 2 did not finish. Run again.

- [ ] **6. Find your gamepad buttons.** Open the [Controller map](#controller-map) below once and look at the picture. In the Robot Check you will use the A button (yes) and the B button (no) a lot.

## Run the Robot Check

The Robot Check is a guided test of every part of the robot. It walks you through it one check at a time. **Nothing moves until you
press a button**, and every test is short and gentle.

- [ ] **7. Prepare.** Put the robot on blocks so all four wheels hang in the air. Take the POLLEN out. Use a fresh
  battery. One person holds the Driver Station ready to press STOP.

- [ ] **8. Start it.** On the Driver Station choose TeleOp, group "1 Start here", "00 Robot Check". Press INIT.
  Connect the gamepad: press **Menu and A** together (Menu is also called Start, so this is Start and A). Press PLAY.
  **You should see:** "Step 0 of 10: Safety first".
  **If not:** the gamepad is not connected. The INIT screen says "Gamepad 1 is now:" and the gamepad type.

- [ ] **9. Follow the screen, one check at a time.** The screen says "Step 3 of 10" and so on. In this guide we call those **checks**, so they are not mixed up with the numbered steps of the guide.
  Press A (yes, continue) to start each check. The checks are:

  * **Check 0, Safety first:** you promise the robot is on blocks and everyone is clear.
  * **Check 1, Battery:** reads the volts. 12.4 V or more passes. Below 11.0 V fails: charge the battery.
  * **Check 2, Hardware names:** checks that every name in the [reference table](#reference-the-robot-configuration) is in the configuration.
  * **Check 3, Drive wheels:** each wheel spins gently for 0.6 s. You say if the top of the wheel moved toward the FRONT (the intake end).
  * **Check 4, Pinpoint odometry:** **odometry** means tracking where the robot is with small wheels that roll on the
    floor. Take the robot off the blocks. Push it straight forward about 12 in (a ruler). Then turn it on the spot
    a quarter turn counter-clockwise. The motors do not move: you move the robot by hand.
  * **Check 5, Intake:** the roller, then each corner servo, spin for 1.5 s. You say if each pulled POLLEN inward.
  * **Check 6, Flywheel:** it spins up to 1200 ticks per second. Keep hands away from the back.
  * **Check 7, Feeder:** it turns forward for 1 s and then backward for 0.5 s. You say if it turned the right way.
  * **Check 8, Limelight camera:** hold a HIVE tag (number 30 to 45) in front of the camera at arm's length. The camera faces the BACK.
  * **Check 9, Gamepad:** press every button and both triggers once. Each one shows SEEN.
  * **Check 10, Summary:** the list of results (step 10).

  Put the robot back on the blocks for checks 5 to 7 if you took it off for check 4.
  **You should see:** a result for each check: PASS, WARN or FAIL.
  **If not:** press B (no) if anything looks wrong. B also stops a running motor at once.

- [ ] **10. Read the summary and fix every FAIL.** The last screen lists every check with PASS, WARN or FAIL, and says what
  to fix. Use the D-pad up and down buttons to scroll. Fix each FAIL (the table [If something goes wrong](#if-something-goes-wrong) helps), run the
  check again, and repeat until there is no FAIL. If you skipped a check with Y, run the whole Robot Check again
  without skipping before a match.
  **You should see:** a line that says "RESULT: ... 0 FAIL".
  **If not:** a wheel that turned the wrong way is fixed in step 23. A missing Limelight is fixed in steps 32 to 44. You can come back here after those steps.

## Measure the robot

The code treats the robot as **one point** with a direction. That point is the **center of rotation**: the
spot that stays still when the robot turns on the spot. The point plus the direction is called the **pose**
(position in inches, and **heading**: the way the robot faces). The Pinpoint reports the pose.

**The center of rotation is not the middle of the robot.** The outline is 17.80 in long and 17.62 in wide (the team measured it), but the
intake sticks out at the front. From the center of rotation the outline is about 9.8 in to the front, 8.0 in to the
rear and 8.8 in to each side. Every check of "does the robot fit here?" uses these four distances. A wrong number here
makes the robot hit walls or stand in the wrong place.

**The field frame.** Positions are measured in inches from the inside corner where the red wall meets the audience wall.
The wall means the inside face, the face a robot can touch. A robot that touches a wall with its front has its center point
at its own front distance from that wall (the file's `Robot.FRONT_EXTENT_IN` is the distance from the center point to the front edge).
(Stand behind the audience wall, looking at the field: the red wall is on your left.)

- [x] **11. Open the constants file.** Nothing to do here: "How to read this guide" says how (block `Robot`).

- [x] **12. Find the center of rotation.** Done (2026-11-13): marked on the robot with tape. It is 8.03 in from the back and exactly half way across the width.

- [x] **13. ★ Measure the four distances from that mark to the edges of the robot.** Done (2026-11-13), in block `Robot`: `FRONT_EXTENT_IN` 9.77 (the 17.80 in length minus the rear distance, not taped separately), `REAR_EXTENT_IN` 8.03, `LEFT_EXTENT_IN` 8.81 and `RIGHT_EXTENT_IN` 8.81. The sums match the outline (front + rear = `Robot.LENGTH_IN`, left + right = `Robot.WIDTH_IN`), and "BioBuzzRobot" refuses to start at INIT if they ever stop matching. (The Manual TeleOp does not use these numbers.)

- [x] **14. Measure the whole outline.** Done (2026-11-13): `Robot.LENGTH_IN` 17.80 and `Robot.WIDTH_IN` 17.62 (the drawing says 17.80 and 17.80). The robot fits the 18 in start cube (rule R102) with 0.38 in to spare in width and 0.20 in in length. If you add a part that sticks out, measure again: the Robot Check and the INIT screen of both TeleOps warn "larger than the 18 in start cube" if the robot grows past 18 in.

- [x] **15. ★ Measure where the ball leaves the robot.** Done (2026-11-13): `Robot.LAUNCH_POINT_FORWARD_IN` -5.38 (behind the center: the drawing's 6.58 does not fit this ramp) and `Robot.LAUNCH_POINT_LEFT_IN` -0.16 (the ball leaves about 0.16 in to the right of the center line). Taping the sideways number once more is optional: it is only about 0.2 degrees of aim at 38 in.

- [x] **16. Measure how high the ball leaves.** Done (2026-11-13): `Robot.LAUNCH_HEIGHT_IN` 5.975. Later: check `Robot.LAUNCH_ANGLE_DEG` (68.5, from the drawing) with a protractor or a phone level app. It only feeds the physics check on the Shooter Tuner screen.

- [ ] **17. Later (only for FLOWER pick-ups): measure the two flat intake wheels** (the discs that lie flat at the front corners). Three numbers, with a ruler, in inches:
  `Robot.INTAKE_REACH_IN` (how far a wheel's front tip sticks out in front of the metal frame; the file says 2.7),
  `Robot.INTAKE_WHEEL_OFFSET_IN` (how far the middle of each wheel is from the robot's center line; 6.1) and
  `Robot.INTAKE_WHEEL_DIAMETER_IN` (how wide a wheel disc is; 2.8).

- [ ] **18. Later (not needed for the test day): measure your field once.** Every field number in the code comes from the official field drawing. Real fields differ by about 1 in.
  Measure, along the middle of the field: (a) from the inside face of the red wall to the inside face of the blue wall (the code says
  `Field.SIZE_IN` = 141.348 in; the rule book says "about 144"); (b) from the audience wall to the near end of the HIVE's two foot bars (the
  metal bars of the HIVE frame that lie on the floor): the code uses 51.2 in.
  **You should see:** numbers within about 1.5 in of the code.
  **If not:** tell a mentor before you change `Field.SIZE_IN`: other numbers move with it.

- [x] **20. Where the Pinpoint pods are.** Done (2026-11-13), measured from the center-of-rotation mark: the forward-measuring (x) pod is about 0.42 in to the right of the center line and about 1 in in from the back of the robot; the sideways-measuring (y) pod is about 5.1875 in from the back and about 6.34 in to the right of the center line. In the Pedro file (`pedro/Constants.java`) that is `xPodOffset` **-0.42** (left is positive, so right is negative) and `yPodOffset` **-2.8425** (the back is 8.03 in behind the center, 8.03 - 5.1875 = 2.8425 behind). Steps 25 and 25b compare the tuner with these numbers.

- [ ] **21. Later (after step 17): finish the list.** Steps 13 to 16 are already out of `PLACEHOLDERS`. For each number of step 17 that is marked ADD (`INTAKE_REACH_IN` and `INTAKE_WHEEL_OFFSET_IN`), change ADD to VERIFY in its comment and delete its name from `PLACEHOLDERS` (see "How to change a number"). Run the code again (step 2).
  **You should see:** the INIT screen of the Manual TeleOp and of "BioBuzzRobot" no longer lists the names you did. (Names that start with `Auto.` are for planning autonomous routes on a computer. Ignore them today.)
  **If not:** a name still listed means it is still in `PLACEHOLDERS`.

## Tune driving with Pedro

**Pedro Pathing** is the library that drives the robot to a point or along a line using its pose. **Foresight** is
Pedro's way of turning "go there" into wheel power. It needs to know how this robot speeds up and brakes. Pedro has four **tuners**
(small programs that measure the robot). They are not in the Driver Station list. They run in a **web page**.
Run them in this order: each one needs the one before it to be right.

- [ ] **22. Open the tuner page.** Join the laptop to the same Wi-Fi network as the Driver Station (the Robot Controller's own
  network). **Keep the Driver Station connected.** In a web browser open `http://192.168.43.1:10158`.
  **You should see:** a page that lists the tuners: Mecanum Tuner, Pinpoint Tuner, Foresight Tuner and Tests.
  **If not:** check that the laptop is on the Robot Controller's Wi-Fi and the Driver Station shows the robot connected. Reload the page.

- [ ] **23. Mecanum Tuner** (robot on blocks). It asks for the four motor names, then spins each wheel one at a time. Enter
  `frontLeft`, `frontRight`, `backLeft` and `backRight`. After each wheel, say whether it spun **Forward** (the top of the wheel moved toward the front
  of the robot) or **Reversed**. At the end it shows a block of code. Copy only the four `Direction` lines (for example
  `c.frontLeftDirection.set(...)`) into `drivetrainConfig` in the Pedro file. Pedro uses these directions (so do "BioBuzzRobot", the autonomous programs and the Robot Check). The Manual TeleOp does not: its wheel directions are in `MecanumDrive.configureMotors`.
  **You should see:** four lines with FORWARD or REVERSE.
  **If not:** if the wrong wheel spun, a motor is plugged into the wrong port. Fix the cable and start again.

- [ ] **23b. Check that the pods count, and which kind they are ("Pinpoint Live").** TeleOp, group "1 Start here", "Pinpoint Live". Press INIT, wait for "READY", then PLAY.
  The motors stay off. Push the robot straight **forward** exactly 48 in along a tape measure and stop. Read the screen. Then push it 48 in to the **left** and read it again.
  **You should see:** the status READY, ticks that go up (or down) as you push, and for ONE of the two pod kinds the inches line reads about 48 (the kind you have).
  **If not:** a FAULT status, or ticks that stay at 0, means the Pinpoint cannot see that pod: plug its encoder cable into the right Pinpoint port (forward pod = X, sideways pod = Y).
  The team's pods are **4-bar** pods (the file says so), so the **4-bar** line must read about 48. If it reads much less (for example 32 in), the pod wheels are not turning properly: each pod wheel must touch the floor and be pressed down by its spring, must turn freely, and must not skid.
  Lift the robot, spin each pod wheel by hand and look for rubbing; set the robot down and check that both wheels are pushed against the floor. Then try again.
  If both pods count correctly here but the Pedro tests still drive too far, the cause is the speed numbers, not the pods: run the Foresight Tuner (step 26). (The Pedro file still has Pedro's example numbers.)
  (If the pods were swingarm pods, the "swingarm" line would read 48 and you would set `c.podType` to `goBILDA_SWINGARM_POD`. If neither line reads 48, choose "Custom" in step 24.)

- [ ] **24. Pinpoint Tuner, first half: directions.** Enter the name `pinpoint` and choose your pod type (the kind you found in step 23b; the file starts with the goBILDA 4-bar pod).
  Then push the robot straight **forward** when it asks, and straight to the **left** when it asks.
  The tuner tells you whether each pod must be Forward or Reversed.

- [ ] **25. Pinpoint Tuner, second half: offsets.** The last screen is "Offsets Identification". Turn the robot slowly on the spot **counter-clockwise** until
  the "heading" on the screen reads about **3.14** (half a turn, in radians), then press stop. It prints the two pod offsets in inches.
  **Run the whole Pinpoint Tuner three times** and use the **average** of the three results for each offset. Compare them with your tape
  numbers from step 20: they should agree within about 0.5 in. Copy `xPodOffset`, `yPodOffset`, `xPodDirection` and `yPodDirection` into `localizerConfig` in the Pedro file.
  **You should see:** offsets close to the tape numbers of step 20 (the file has -0.42 and -2.8425 in).
  **If not:** if the three runs differ by more than about 0.5 in, the spin was uneven. Spin slower and exactly to 3.14.
  If the tuner average and the tape numbers disagree by more than 0.5 in, do step 25b: the tuner turns the robot by hand, but the robot turns itself with its wheels, so step 25b decides which numbers are right.

- [ ] **25b. Spin test: does the robot really turn about the center-of-rotation mark?** Use the floor with 3 ft (1 m) clear all around and a fresh battery.
  The pod offsets say where the pods are compared with the center of rotation. If the wheels really turn the robot about some other point, the position slides while the robot turns.
  On the tuner page (step 22) choose Tests, then "Localization Test". Press INIT and PLAY. The screen shows the **Pose**: x and y in inches, heading in radians. All three start at zero.
  Use the right stick to turn the robot slowly **counter-clockwise** (push the stick left) until the heading reads about **3.14** (half a turn). Let go and write down x and y.
  Do this three times (press STOP and then PLAY to set the Pose back to zero) and use the average of x and of y.
  **You should see:** x and y both within about 1 in of zero. Then the robot turns about the mark and the numbers in the Pedro file are right.
  **If not:** the robot turns about a point x/2 in **forward** and y/2 in to the **left** of the mark (a negative number means backward or right). Change the Pedro file: new `yPodOffset` = old `yPodOffset` minus x/2, and new `xPodOffset` = old `xPodOffset` minus y/2. Run this step again: the Pose should now stay within 1 in.
  Then the true center of rotation is not where step 12 put it. Tell a mentor, and move every distance that is measured from it by the same amount. Let s = x/2 and t = y/2.
  Forward and back: `Robot.FRONT_EXTENT_IN` minus s, `Robot.REAR_EXTENT_IN` plus s, `Robot.LAUNCH_POINT_FORWARD_IN` minus s, `Vision.CAMERA_FORWARD_IN` minus s.
  Left and right: `Robot.LEFT_EXTENT_IN` minus t, `Robot.RIGHT_EXTENT_IN` plus t, `Robot.LAUNCH_POINT_LEFT_IN` minus t, `Vision.CAMERA_LEFT_IN` minus t.
  Front plus rear must still be 17.80 in and left plus right 17.62 in. Example: x = -5.8 in means the robot turns 2.9 in behind the mark, so `FRONT_EXTENT_IN` becomes 9.77 + 2.9 = 12.67 and `REAR_EXTENT_IN` becomes 8.03 - 2.9 = 5.13.

- [ ] **26. Foresight Tuner** (6 ft / 180 cm of clear floor in front of and beside the robot, fresh battery). It runs a long list of short tests:
  top speed forward and sideways, braking, turning and position correction. The robot will drive, brake and **coast past its target**
  on every run. Keep the start values it shows (drive 48 in; 30 in/s; braking 36 in, minimum 15 in). Stand clear.
  At the end it prints a complete `foresightConfig` block. **Paste it over the old `foresightConfig`** in the Pedro file and delete the old "PROVISIONAL" note.
  The numbers in the file at the start are Pedro's example numbers, not yours.
  **You should see:** the tuner ends and shows the block. (Pedro's example numbers in the file say 72.7 in per second forward and 52.3 sideways. Yours will be different.)
  **If not:** if a test stops or the robot barely moves, check the battery and start the Foresight Tuner again.

- [ ] **27. Run Tests: Hold Test and Line Test.** In the tuner page choose Tests. The Hold Test makes the robot hold its place. The Line Test (48 in) makes it drive a line.
  Push the robot a little during the Hold Test.
  **You should see:** the robot returns to its place, and ends the Line Test within about 1 to 2 in of its target with no wobble.
  **If not:** run the Foresight Tuner again (step 26).

- [ ] **28. Run "PedroPathingAuto_Forward".** First check the signs with TeleOp "Pedro Pose Live" (group "1 Start here", motors off): push the robot forward 24 in (x about +24), left 24 in (y about +24) and turn it left (heading up); a wrong sign is a wrong pod direction in `pedro/Constants.java` and makes a strafe run away. Both path tests stop themselves after 6 s or 60 in (`SAFETY STOP`) and show Pedro's x and y. On the Driver Station choose Autonomous, "PedroPathingAuto_Forward", INIT, PLAY, with 4 ft (120 cm) of clear floor in front. The robot drives 48 in forward and 48 in back.
  **You should see:** it ends within about 1 to 2 in of where it began.
  **If not:** run steps 25 and 26 again.

- [ ] **29. Run "PedroPathingAuto_Strafe".** The same, sideways: 48 in to the robot's right and back, so keep 4 ft (120 cm) of clear floor to the right.
  **You should see:** it ends within about 1 to 2 in of where it began.

- [ ] **30. Drive the TeleOp.** Choose TeleOp, group "0 Competition", "Manual TeleOp", INIT, then PLAY. Stand behind the robot, with the robot facing **away from you**, and hold **View** for half a second (the gamepad blips twice). Drive with the sticks on the floor.
  The Manual TeleOp starts in **field-centric** drive: stick up drives the robot away from you and stick right drives it to your right, even after the robot has turned. Press **D-pad right** to switch to robot-centric drive and back.
  **You should see:** left stick forward = robot goes away from you, left stick right = robot goes to your right, right stick right = robot turns clockwise. Now turn the robot a quarter turn (right stick) and push the left stick forward again: it must **still go away from you**.
  **The heading test (do it once, before PLAY or after):** the screen has a line "Heading / pitch / roll (deg)". With the robot level on the floor, turn it by hand and check **all four**:
  a quarter turn **counter-clockwise** (to the left) reads about **+90**; a quarter turn **clockwise** reads about **-90**; a half turn reads about **180**; and **pitch and roll stay near 0** when the robot is level (tip the front up and the pitch changes; tip the left side up and the roll changes).
  Doing only the first turn is not enough: a wrong USB setting can read +90 there and still be wrong everywhere else. If the screen says **IMU FAILED**, the Control Hub's gyro did not start: field-centric drive is off and the robot drives robot-centric only; tell a mentor.
  You can also hold **View** before PLAY (robot facing away from you) to set "forward".
  Until you do, the Driver Station shows `HEADING NOT ZEROED: face the robot away from you and hold View (Back) for 0.5 s` (in INIT and while driving). It goes away when the heading is zeroed or when you press D-pad right for robot-centric drive. **Check that this line is gone before you drive field-centric.** If the gyro failed (IMU FAILED) the line does not show, because field-centric drive is off.
  **If not:** if the heading changes the wrong way or when you tilt the robot, the Control Hub mounting settings are wrong. The team's hub stands on a short edge with the "Control Hub" text facing out to the robot's **left** and the motor / encoder ports on **top**. That is `Hardware.HUB_LOGO_FACING = LEFT` and `Hardware.HUB_USB_FACING = BACKWARD` (the USB ports are on the hub's top edge when the text is upright, so they point toward the back of the robot).
  If the heading test still fails, change one setting at a time, install the code (step 2) and run the four-turn heading test again. First try the other directions at right angles to the logo direction for `HUB_USB_FACING` (UP, DOWN, FORWARD). If +90 and -90 are swapped, or a half turn reads wrong, `HUB_LOGO_FACING` may be wrong too: try RIGHT, UP or DOWN for it (the USB value must stay at right angles to it, or the Robot Check reports an error). Ask a mentor if none pass. If the robot goes the wrong way in **robot-centric** mode, or twists or jerks instead of driving straight, one wheel direction is wrong in `MecanumDrive.configureMotors`. The Manual TeleOp uses the simple drive in `mechanisms/mecanumdrive/MecanumDrive.java` (no odometry).
  In BioBuzzRobot: it drives with Pedro, so flip `Controls.MANUAL_FORWARD_SIGN`, `MANUAL_STRAFE_SIGN` or `MANUAL_TURN_SIGN` between `1.0` and `-1.0`, one at a time. If a wheel is wrong, redo the Mecanum Tuner (step 23). These settings and the Pedro file do not change the Manual TeleOp.

- [ ] **31. Run the Robot Check again** (step 8) and check that "Drive wheels" and "Pinpoint odometry" pass.
  **You should see:** PASS for both. In the Pinpoint check, turning the robot on the spot should not slide its position more than about 3 in.
  **If not:** a position that slides while turning means the pod offsets are wrong: repeat steps 20, 25 and 25b.

## Set up the Limelight camera

A **pipeline** is one saved set of detection settings inside the Limelight. The code uses **pipeline 0**: at INIT it switches the camera to it (see step 37).

- [x] **32. Mount the camera.** Done: it faces the back (the same way as the shooter), hangs **upside down** and is tilted about 40 degrees up, on the Control Hub's **blue** USB 3 port (step 36b says what upside down changes). If the camera ever shows no green light about 20 s after power-on, check the cable and that it is in the blue port.

- [x] **33. ★ Measure the camera.** Done (2026-11-13), block `Vision`: `CAMERA_FORWARD_IN` -3.655 (the lens is 4.375 in in front of the back, so 8.03 - 4.375 behind the center), `CAMERA_LEFT_IN` 0.0, `CAMERA_HEIGHT_IN` 14.25 and `CAMERA_PITCH_UP_DEG` 40.0. Step 43 checks them against a tape.

- [ ] **34. Check the Limelight is in the robot configuration.** If the configuration from step 4 already has `limelight`, tick this box and go on. If not: Configure Robot, scan for devices. The Limelight appears when you scan (it may be listed under Ethernet devices); rename it `limelight`. Save and activate.
  **You should see:** the name `limelight` in the configuration.

- [ ] **35. Open the Limelight settings page.** The Limelight 3A has only **one** USB-C port, and that port is also its cable to the Control Hub. So unplug the camera from the Control Hub and plug it into the laptop (the laptop gives it power). Wait 20 s. Then open the page:
  Windows laptop: `http://172.28.0.1:5801`. Mac or Linux laptop: `http://172.29.0.1:5801`. (`http://limelight.local:5801` may also work.)
  If none of them opens, use the **Limelight Hardware Manager** app: scan, then double-click the camera.
  On a new or reset camera, do step 37 (upload) first, then step 36 and step 36b. When they are done, plug the camera back into the Control Hub's **blue** USB 3 port and wait 20 s.
  **You should see:** the Limelight web page with the camera picture.
  **If not:** wait 20 s after plugging it in and try the other address. Try another USB-C cable.

- [ ] **36. Set up pipeline 0** exactly like this. **New or reset camera: upload the team's file first (step 37), then check every row below. Camera already set up: skip the upload.** The team's pipeline 0 was set up from its saved file, so on the team's camera look at the rows once, then set the ID filter (the file's is empty) and do the exposure routine.

  | Tab | Setting | Value |
  |---|---|---|
  | Input | Pipeline type | Fiducial Markers |
  | Input | Resolution | 1280x960 (640x480 only if the frame rate is too low) |
  | Input | Stream Orientation | **Upside-down** (the camera is mounted upside down: step 36b) |
  | Input | Black level | 0 |
  | Input | Sensor gain | start at 15 |
  | Standard | Family | AprilTag Classic 36h11 (the Diagnostic's tag line shows each tag's family and says when it is not `36H11C`, so a wrong family is easy to see) |
  | Standard | Marker size | **82.55 mm** (3.25 in). The default is 101.6 mm, so you MUST change it |
  | Standard | ID filter | type exactly `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45` (the team's file has an EMPTY filter: step 37) |
  | Standard | Detector downscale | 2 (try 1 if the range is short) |
  | Standard | Crop / area | none; keep the minimum area at its lowest |
  | Advanced | **Full 3D** | **ON** (without it the robot gets angles but no distances) |

  **Exposure:** the team's file has an exposure of **1400**. Start there. Then do the field routine: raise it until a cluster of 4 tags is detected solidly from the shooting distance. Then drive and turn the robot, lower it until detection
  starts to fail, and back off a little. Write the final value here: ____. The camera pose on the Advanced tab is not used by the code. Leave it at zero.
  **You should see:** a green box around each HIVE tag in the picture.

- [ ] **36b. The camera is mounted upside down.** The team's Limelight hangs upside down (the lens is centered and about 14.25 in above the floor, tilted about 40 degrees up). Two things follow.
  (a) **The picture.** In the Limelight web page open pipeline 0, tab **Input**, and set **Stream Orientation** to **Upside-down** (the other choices are 90 degrees clockwise, 90 degrees counter-clockwise and the two mirrors).
  This only turns the picture you see in the browser, so the HIVE looks the right way up and you can aim and check it. The Limelight's own documents say it does **NOT** change `tx`, `ty` or any other number the camera sends:
  those still come from the upside-down sensor. (Older Limelight software had a "camera orientation" setting that did; it was removed in 2024 and the documents tell teams to flip the numbers themselves in code.)
  (b) **The numbers.** The Limelight does **not** turn `tx`, `ty` or the 3D position the right way up for you. They still come from the upside-down sensor, so left and right and up and down are backwards. So the code ships with `Vision.CAMERA_RESULTS_ROLLED_180 = true`.
  That one switch turns `tx`, `ty` **and** the sideways and up-down parts of the 3D position around together. The three-move test (step 41) confirms it: if `tx` and `ty` turn out to be already correct without it (with the switch on, both are backwards), set the switch to `false`.
  Do **not** flip `Vision.TX_POSITIVE_IS_RIGHT` and `Vision.TY_POSITIVE_IS_UP` instead: they change the two angles only and would leave the 3D position backwards. (Those two switches are for a camera where only **one** angle is backwards.)
  If you change a switch, install the code (step 2) and test again.
  **You should see:** the picture the right way up in the browser; after the test, `tx` goes up when the tag moves to the right of the picture and `ty` goes down when you lift the back of the robot.
  **If not:** if the implied position of step 43 is mirrored left to right or up and down even after the three-move test passes, tell a mentor: the 3D numbers of the camera may use the other axis order (`Vision.CAMERA_SPACE_CONVENTION`; flip it only if the last number of the "Raw" line is not the distance).
  **Run the Limelight Diagnostic again after this step** (steps 39 to 43).

- [ ] **37. Upload the team's pipeline, and back it up.** The team's exported pipeline is in the project: `docs/limelight/AprilTagsFTC_pipeline0.vpr` (tag family 36h11, marker size 82.55 mm, Full 3D on, detector downscale 2, stream orientation set to Upside-down, exposure 1400, pipeline type `pipe_fiducial`). New camera firmware erases pipelines, so keep this file safe.
  **To put it on a camera** (new or reset camera): on the Limelight page select pipeline 0, then click the **upload** button next to the pipeline name (the one next to the download button) and pick `docs/limelight/AprilTagsFTC_pipeline0.vpr`. Then check that the picture is the right way up (the file's stream orientation is already set) and note the exposure.
  **One thing to set by hand.** The file has an **EMPTY** ID filter, so the camera would accept every tag. After the upload, type exactly this into the ID filter: `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45`. Then download the pipeline again over the file (the download button next to the pipeline name), so the copy in the project has the filter too.
  **Backup by command.** In PowerShell, in the project folder, run:
  `curl.exe "http://limelight.local:5807/pipeline-atindex?index=0" -o docs/limelight/AprilTagsFTC_pipeline0.vpr`
  (In PowerShell `curl` is an alias for another command, so type `curl.exe`.) If `limelight.local` does not open, use the camera's IP address instead.
  How well the camera sees the tags depends on the room lighting, so **redo the exposure routine of step 36 under the field's lights**.
  The code switches the camera to pipeline 0 at INIT (and retries until the camera accepts it) and never uploads a pipeline. It does **not** check that slot 0 holds an AprilTag pipeline, so look at `type=` in the Diagnostic's Limelight line (step 39): it must be an AprilTag type (the file says `pipe_fiducial`).

- [ ] **38. Put the robot on the start place** (for the Limelight Diagnostic). For the RED alliance: front touching the audience wall, the robot centered on tile C1 (the third tile
  from the red wall, in the row along the audience wall), in line with the HIVE. For BLUE: the same place turned half a turn around the field center, with the front touching the wall opposite
  the audience wall, in tile D6. (The code calls this the default start pose.)

- [ ] **39. Run "Limelight Diagnostic".** TeleOp, group "AutoShoot". Press INIT. Choose the alliance with D-pad left (red) or D-pad right (blue). Wait until the "Limelight" line shows the camera running. That line looks like this: `connected=true pipeline=0 type=... fps=.. temp=..C cpu=..%`.
  Press PLAY. The robot does not drive. **A frame** is one result from the camera. A **tag** is one AprilTag. A **cluster** is the four tags of one HIVE cell.
  **You should see:** a "Frame" line with `OK`, and a line for every tag it sees. The Frame line also shows `rejectedRange=`: it counts tags dropped for being out of range, **once per camera frame** (so it grows at the camera's frame rate, about 30 to 90 a second, not at the loop rate). Read it as "tag drops per frame".
  **If not:** see "If something goes wrong", the camera rows.
  **If the Frame line says `NO_RESULT` or `STALLED`:** look at the "Frame clock" line under it (the camera's `ts`, the hub clock and which one the code uses) and tell the programmers what it says.

- [ ] **40. Frame and tag checks.** (a) The Frame line says `OK`, `new=true` flickers on and off, and `tags` is more than 0. If `tags` is 0: check the pipeline, exposure and pitch, and that the camera can see the HIVE tags.
  (b) The tag numbers are 30 to 45, in the right group: red audience side 34-37, red far side 30-33, blue audience side 38-41, blue far side 42-45.
  (c) If a tag line says "no 3D", Full 3D is off (step 36).
  (d) The tag line shows the tag's family. If it says the family is not `36H11C`, fix the Family row of step 36.

- [ ] **41. The three-move test.** This takes a few minutes and shows the camera's directions are right. **Do it with `Vision.CAMERA_RESULTS_ROLLED_180` set the way the code ships it** (the Diagnostic's "Vision switches" line shows which switches are on). The camera looks out of the BACK, so the picture's **right** side is the robot's **left**.
  Hold the robot (by hand) and point the camera straight at a tag. Look at the tag's line on the screen (`tx`, `ty` in degrees: `tx` is how far right of the middle of the picture, `ty` how far above).
  1. **Distance** (hold the robot at 24 in for this move only). Hold the lens about **24 in** from the tag (use the tape). One of the three numbers on the "Raw" line is about 24: it must be the **last** one (the distance straight out of the lens).
     At 24 in the height vote says DOWN and there may be no cluster `centre` line. That is normal here, so do not worry about it.
  2. **Sideways.** Now put the robot on the start place of step 38, where the cluster reads UP about 58 in away, and do moves 2 and 3 there. Slide the robot about 6 in to **its right**. The tag moves toward the right of the picture, so `tx` goes **up**, and the `left` number of the cluster's `centre` line **grows**.
     Slide the robot about 6 in to **its left** instead: `tx` goes **down**, and the `left` number **shrinks**.
     If there is no `centre` line, watch the `left=` value on a tag's own line instead. It also grows when the robot moves right.
  3. **Up and down.** Lift the back of the robot (the camera end) a few inches with a block. The tag sinks in the picture, so `ty` goes **down**. Lower it: `ty` goes up.
  **A shortcut: the Raw line.** The "Raw" numbers are exactly what the camera sends, before the code changes anything. Slide the robot to its right: if the first Raw number (x) **falls**, and when you lift the back the second Raw number (y) **falls**, then the numbers come from the upside-down sensor and the switch must be `true`. If x and y both **rise** instead, the Limelight already turned them and the switch must be `false`. (This works when the last Raw number is the distance, as in move 1.)
  **You should see:** all three moves behave as written.
  **If not:** the camera is upside down (step 36b). Look at what the two angles do.
  * `tx` **and** `ty` are both backwards (moves 2 and 3 are both the other way round; the cluster's `left` number usually goes the wrong way too): change `Vision.CAMERA_RESULTS_ROLLED_180` the other way. If it is already `true`, set it to `false` (the Limelight had already turned the numbers). If it is `false`, set it to `true`. This one switch fixes the angles **and** the 3D position together. Install the code (step 2) and run the test again.
  * Only **one** of them is backwards: flip that one single switch (`Vision.TX_POSITIVE_IS_RIGHT` or `Vision.TY_POSITIVE_IS_UP`) instead.
  * `tx` and `ty` are fine, but the cluster's `left` number goes the wrong way: ask a mentor.
  * The **distance** move (1) is wrong: ask a mentor. The setting is `Vision.CAMERA_SPACE_CONVENTION`: flip it only if the last number of the Raw line is not the distance.

- [ ] **42. UP or DOWN.** For the cell that is tipped up toward the robot, the screen must say `UP`. At the start of a match the RED audience-side cell is UP, and the BLUE far-side cell is UP.
  **You should see:** "CLUSTER ... UP  tags=4".
  **If not:**
  * `DOWN` or `UNKNOWN`: the camera is not upright, or step 41 is not right. Do the three-move test again. Also check where the robot stands: from very close (about 24 in) the height vote says DOWN, so use the start place of step 38.
  * No `CLUSTER` line at all, although tag lines show: the Diagnostic only shows the HIVE of the alliance you chose at INIT. Press D-pad left (red) or D-pad right (blue) at INIT, and check the tag numbers (see the row "tags are detected but no cluster line appears" in [If something goes wrong](#if-something-goes-wrong)).
  * `UP`, but no `centre`, `range` or `IMPLIED` lines: Full 3D is off, or one of the tags has no 3D position (a tag line says "no 3D"). Fix step 36.

- [ ] **43. Implied position and range.** Find the line "IMPLIED robot position ... error vs stated: dx= dy=". It should be within about **1 in**.
  **What is the range?** It is the distance from the **ball exit** to the aim point (read "The range" in [Build the shot table](#build-the-shot-table)). To measure it: hold the tape level with the floor from the ball exit to the **foot line** of the HIVE frame at the end you shoot into, then **add 3 in**.
  Then hold the robot at a range of 38, 59 and 79 in from a cluster (measured that way) and compare the "range to aim point" with the tape.
  **You should see:** errors of about 1 in or less.
  **If not:** correct `Vision.CAMERA_FORWARD_IN`, `CAMERA_LEFT_IN`, `CAMERA_HEIGHT_IN` and `CAMERA_PITCH_UP_DEG` until they agree. A height error shows as a range error. A pitch error shows as
  a range error that grows with distance.

- [ ] **44. Tidy up.** The four camera numbers are the team's measurements, so they are already out of `PLACEHOLDERS`. If you changed one, keep its marker VERIFY. Run the code again (step 2).
  **After step 36b, run the Limelight Diagnostic once more** (steps 39 to 43): the picture's orientation changes what the camera sees, so check the frame, the three-move test and the implied position again.
  The camera also corrects the robot's position when the Pinpoint drifts, and fixes a wrong start position: that is **on** (`Vision.POSE_CORRECTION_ENABLED` is `true`) whenever the HIVE's AprilTags are in view, and odometry alone is used when none are. If the camera mount is wrong the corrections pull the wrong way, so check step 43 first and watch the "Camera pose fix" line (step 59).

### Limelight go / no-go (before the field test)

Tick each box. If one fails, use the step in brackets.

- [ ] The configuration contains the Limelight renamed `limelight` (step 34). At INIT the Diagnostic's Limelight line says `connected=true pipeline=0` with an AprilTag type (the file says `pipe_fiducial`) and an fps above 0 (about 20 is normal at 1280x960 with downscale 2; a much lower number, or a Frame line of `STALE`, means go back to downscale 2 or to 640x480).
- [ ] Pipeline 0 is the AprilTag pipeline of `docs/limelight/AprilTagsFTC_pipeline0.vpr`, with the ID filter set to `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45` (step 37) and Full 3D on (step 36).
- [ ] The marker size is 82.55 mm and the Stream Orientation is Upside-down (step 36).
- [ ] The Diagnostic's Frame line says `OK`, `new=true` flickers and `tags` is more than 0 from the shooting spot (step 40).
- [ ] Point the camera at a blank wall: the Frame line must still say `OK`, with `new=true` flickering (no tags is a healthy answer, not an error).
- [ ] If the Frame line says `NO_RESULT` or `STALLED` at any time, look at the "Frame clock" line under it and write down what it says (step 39).
- [ ] The three-move test passes (step 41), with `Vision.CAMERA_RESULTS_ROLLED_180` set as the test says.
- [ ] The cell that is tipped up toward the robot says `UP` (step 42), and the implied position agrees with the stated pose within about 1 in (step 43).
- [ ] `Vision.POSE_CORRECTION_ENABLED` is `true` and the "Camera pose fix" line says `applied` while the HIVE tags are in view (step 59).
- [ ] `AutoShoot.REQUIRE_HIVE_CONFIRMATION` is still `true` (the robot never shoots at a cell the camera has not seen UP).
- [ ] You did not update the Limelight software before the field test. (If you did, upload the pipeline again: step 37.)
- [ ] You wrote down the exposure you used: ____.

## Build the shot table

The shooter has one fixed angle. To reach the HIVE from different distances, you change how fast the flywheel spins. The **shot table** lists, for several
distances, the flywheel speed that scores. It is `Shooter.SHOT_TABLE`. Each row is `{range in inches, speed in ticks per second}`. The three rows in the file are
placeholders except one: `{39.0, 1200}`, the spot where the team saw a good shot (its range is computed from the field and robot numbers, not measured with a tape: check it, see step 19).

**The range.** It is the distance from the **ball exit** (step 15) to the aim point (the middle of the cell's opening). To measure it: hold a tape from the ball exit to the
**foot line** of the HIVE frame at the end you shoot into (the near edge of the foot bar), level with the floor, then **add 3 in** (2.95 in exactly: the aim point is that far inside the foot line). The one good shot the team saw: robot **front against the audience wall**,
in line with the HIVE, range 39.0 in (computed), speed about 1200 ticks per second, slightly high (the best speed is probably a little lower).

- [ ] **19. Check the one good shot.** The team saw a good shot with the robot's front touching the audience wall, in line with the HIVE: the POLLEN went through the middle of the opening, slightly high, at about 1200 ticks per second.
  Nobody measured the distance with a tape: the code **computes** it from the field and the robot numbers, **39.0 in** from the ball exit to the cell. The shot table row `{39.0, 1200}` uses it.
  Work out the same range from your numbers: 51.2 (audience wall to the HIVE foot bar, or your own number from step 18) minus (`Robot.FRONT_EXTENT_IN` plus the distance from step 15, without its minus sign) plus 2.95.
  Example: 51.2 - (9.77 + 5.38) + 2.95 = 39.0 in.
  Then re-measure the distance from the ball exit to the cell opening center with a tape: stand the robot front-on to the audience wall, in line with the HIVE, and hold the tape level from the lip of the ramp to the middle of the cell's opening (look from the side).
  **You should see:** the sum and the tape agree within about 0.5 in, near 39.0 in.
  **If not:** if they disagree, measure steps 15 and 18 again. If the sum and the tape agree with each other but say something else (for example 38 in), the computed 39.0 in was off: in step 47 change the table row `{39.0, 1200}` to the range your
  tape says. Its speed stays 1200. Check the row with the Shooter Tuner (steps 45 to 47) before you trust the rows next to it.

- [ ] **45. Set up.** Put the robot at a measured range from the HIVE, in line with the cell (the cell axis is the middle of the 20 in wide opening). Load one POLLEN. Everyone stands clear of the back of the robot, where the POLLEN is thrown.

- [ ] **46. Run "Shooter Tuner".** TeleOp, group "AutoShoot". INIT, PLAY. Press A to start the flywheel. D-pad up and down change the speed by 10 ticks per second (hold the left bumper for 50). Wait for `at speed: true`.
  Hold B to feed one POLLEN and watch where it goes.
  **You should see:** a screen with "Flywheel RUNNING", the target and measured speeds, "Shots counted by dip", and your recorded rows.
  **If not:** if `at speed` never becomes true, see "flywheel never at speed" in the problem table.

- [ ] **47. Find the speed that scores, for at least three ranges between 30 and 44 in.** For each range, find the **lowest** speed that sends the POLLEN through the middle of the opening. Too fast flies over the cell. Hitting the outside of a cell is a
  foul. Set the range to your tape number with D-pad left and right (0.5 in per press, 2 in with the left bumper held). Press Y to **record a row**. The rows appear on the screen and in the robot log. (X clears them.)
  A robot against the audience wall, in line, reaches at most 39.0 in. For longer ranges stand to one side of the line (no more than 20 degrees: `AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG`). For shorter ones stand closer to the HIVE.
  If step 19 told you to move the 39.0 row, do it now: use the range your tape says and keep the speed.
  **You should see:** at least three rows like `{30.0, 1150},`.

- [ ] **48. Paste the rows into `Shooter.SHOT_TABLE`**, sorted by range, replacing the old rows. Change its marker from ADD to TUNE and delete `Shooter.SHOT_TABLE` from `PLACEHOLDERS`.
  The robot only stands where the table covers: from the first range + `Shooter.RANGE_MARGIN_IN` (1.5 in) to the last range - 1.5 in. A table that is too narrow gives `NO_FEASIBLE_POSE`.

- [ ] **49. Look at the dip.** Each POLLEN makes the flywheel slow down a little. The tuner screen shows "Last feed: lowest speed ... (dip x%)". Set `Shooter.SHOT_DIP_FRAC` (file: 0.05) to about **half the smallest dip** you see. A dip of 4 % is 0.04, so you would type 0.02.
  The robot uses the dip to count shots. After a counted shot it counts the next one only when the flywheel is back above the dip line (the target speed times (1 - `SHOT_DIP_FRAC`), minus a small floor).
  **Caution:** if `SHOT_DIP_FRAC` is too small, the flywheel may never get back above that line, and the robot counts **zero shots** although balls leave. If you see "shots counted = 0", raise `SHOT_DIP_FRAC` a little.

- [ ] **50. Check the feeder.** `Shooter.FEEDER_FORWARD_POWER` (0.3) should push one POLLEN at a time. Check `Shooter.FEED_SECONDS_PER_SHOT` (0.9 s).
  If the feeder turns the wrong way when it feeds, set `Shooter.FEEDER_INVERTED` to `true`.

- [ ] **51. Run the code again** (step 2).

## Controller map

Gamepad 1 drives. Gamepad 2 (if you have one) can also press the shooter, intake, reverse and speed buttons. Use Xbox-style gamepads. A, B, X and Y are the four round buttons on the right (A bottom, B right, X left, Y top). LB and RB are the bumpers on top, LT and RT are the triggers, LS and RS are the stick buttons (push a stick straight down). **Menu** is also called **Start** and **View** is also called **Back**. (A PlayStation pad works too: cross is A, circle is B, square is X, triangle is Y, Options is Menu and Share is View.)

```
  LT = left trigger                      RT = right trigger
  LB = left bumper                       RB = right bumper
.----------------------------------------------------------.
|                                                          |
|               VIEW      [ XBOX ]      MENU               |
|                                                          |
|  LEFT STICK                                FACE BUTTONS  |
|  (push = LS)                                          Y  |
|                                                   X   B  |
|  D-PAD                                                A  |
|     UP                                                   |
|  LEFT  RIGHT                                RIGHT STICK  |
|    DOWN                                     (push = RS)  |
|                                                          |
'----------------------------------------------------------'
```

### TeleOp: "Manual TeleOp" (use this at competition)

You aim and shoot by hand. Nothing automatic runs: no camera, no odometry. It needs only the drive motors, the shooter, the intake and the Control Hub's built-in gyro (the `imu`, for field-centric drive).
Pick TeleOp, group "0 Competition", "Manual TeleOp". A second gamepad (gamepad 2), if you have one, can press the shooter, intake, reverse and shooting-speed
buttons too, so one person can drive while another shoots.

**Hold** means: keep it pressed. **Press** means: one quick press.

| Control | What it does | Setting that changes it |
|---|---|---|
| Left stick | **Field-centric drive** (the default): stick up always drives the robot **away from you**, stick right always to **your right**, however the robot is turned. In robot-centric mode (press D-pad right) the directions are the robot's own. | `Manual.FIELD_CENTRIC_START`; the simple drive in `MecanumDrive` |
| Right stick | Left and right: turn (right = clockwise). | the simple drive in `MecanumDrive` |
| **Right trigger (RT)** | **Hold: SHOOT.** The flywheel spins up and the feeder pushes POLLEN in as soon as the flywheel is fast enough (about 80% of the shooting speed: 950 ticks per second at the normal 1200): both from this one button. **Let go and the flywheel brakes to a stop at once** and the feeder stops. | `Controls.TRIGGER_THRESHOLD`, `Shooter.MANUAL_TARGET_TPS` (1200), `Shooter.MANUAL_MIN_TPS` (950: keep it about 80 percent of the target), `Shooter.FLYWHEEL_BRAKE_ON_STOP` (true) |
| **Right bumper (RB)** | **Hold: INTAKE.** The front roller and both corner servos (the "feelers") pull POLLEN in. It never runs while you shoot or clear a jam (the robot may hold at most 4 POLLEN). It is on the right hand so the left hand can drive slowly (left stick + LB) at the same time. | `Controls.INTAKE_BUTTON` |
| Left bumper (LB) | **Hold: slow mode.** Driving and turning at about a third of the speed, for careful aiming. | `Manual.SLOW_MODE_BUTTON`, `Manual.SLOW_MODE_SCALE` |
| D-pad up, D-pad down | **Press:** the shooting speed one step faster or slower (25 ticks per second each; 800 to 1600). The screen shows the speed. | `Manual.SPEED_UP_BUTTON`, `SPEED_DOWN_BUTTON`, `SPEED_STEP_TPS`, `SPEED_MIN_TPS`, `SPEED_MAX_TPS` |
| D-pad left | **Press:** back to the normal shooting speed. | `Manual.SPEED_RESET_BUTTON` |
| D-pad right | **Press:** switch between field-centric and robot-centric drive. The screen says which one is on and the gamepad rumbles. | `Manual.DRIVE_MODE_BUTTON` |
| View (Back) | **Hold half a second:** "the robot faces forward right now". It zeroes the heading that field-centric drive uses. Do it at the start of the match with the robot facing away from you, and again if the robot was turned by hand. | `Manual.HEADING_RESET_BUTTON`, `Manual.HEADING_RESET_HOLD_SEC` |

**The reverse buttons.** Every mechanism has one. Hold it and that mechanism runs backward; let go and it stops. They work together in any combination.

| Control | What runs backward | Setting that changes it |
|---|---|---|
| Y | The **indexer** (the feeder), slowly. Frees a POLLEN stuck between the feeder and the flywheel. It stops any shooting. | `Controls.UNJAM_INDEXER_BUTTON`; `Shooter.FEEDER_REVERSE_POWER` |
| B | The **shooter flywheel**, slowly. Frees a POLLEN stuck in the flywheel. When you let go it brakes. It stops any shooting. | `Controls.UNJAM_SHOOTER_BUTTON`; `Shooter.FLYWHEEL_UNJAM_POWER` |
| A | The **intake roller**: pushes a POLLEN out of the front. Beats taking POLLEN in. | `Controls.REVERSE_INTAKE_BUTTON`; `Controls.INTAKE_REVERSE_POWER` (0.5) |
| X | **Both corner servos** (the "feelers"): push a POLLEN out. Hold A and X together to push everything out. | `Controls.REVERSE_FEELERS_BUTTON`; `Controls.FEELER_REVERSE_POWER` (0.5) |

If you hold several buttons, the order of importance is: clearing a jam, then shooting, then taking POLLEN in. Pushing POLLEN out works at any time.
The screen says what the robot is doing now (SHOOTING, INTAKE, CLEARING A JAM, REVERSING), the shooting speed and whether slow mode is on.
Not used: the Xbox button, Menu, the left trigger, the stick buttons.

### TeleOp: "BioBuzzRobot" (automatic shooting and parking, for testing)

The same shooter, intake and reverse buttons as the Manual TeleOp (right trigger = shoot, right bumper = intake, Y, B, A and X = reverse; left bumper = slow mode),
plus the automatic features. Gamepad 2's shooter, intake and reverse buttons work here too. Y or B on either gamepad cancels an auto-score.
The D-pad is used by the automatic features here, so there is no shooting-speed trim: it shoots at `Shooter.MANUAL_TARGET_TPS`.
It drives with Pedro and the Pinpoint, so run the Pedro tuners (steps 22 to 29) first.

| Control | What it does | Setting that changes it |
|---|---|---|
| Left stick | Drive: forward and back, slide left and right. **Field-centric by default:** stick up = away from the audience wall, however the robot is turned (while auto-aim, auto-shoot or park assist is working the sticks are robot-centric, and field-centric comes back the moment you let go) (it uses the odometry heading, so the start pose must be right). **Y** switches to robot-centric (the robot's own directions) and back. Pushing it hard (past 0.6 for 0.15 s) while the robot drives itself cancels the automatic drive. | `Controls.MANUAL_FORWARD_SIGN`, `MANUAL_STRAFE_SIGN`, `MANUAL_DRIVE_SCALE`, `STICK_DEADBAND`; `AutoShoot.DRIVER_OVERRIDE_STICK`, `DRIVER_OVERRIDE_SEC` |
| Right stick | Left and right: turn (right = clockwise). | `Controls.MANUAL_TURN_SIGN`, `MANUAL_TURN_SCALE`, `STICK_DEADBAND` |
| D-pad up | **Hold:** auto-score. The robot drives to the scoring spot, aims and shoots. Let go to stop and take over. | `Controls.SHOOT_BUTTON` |
| D-pad down | **Press:** "the other cell is up". Flips which cell the robot thinks is UP. | `Controls.TOGGLE_HIVE_BUTTON` |
| D-pad left | Before PLAY (INIT) only: choose the RED alliance. After PLAY: not used. | `Controls.ALLIANCE_RED_BUTTON` |
| D-pad right | Before PLAY (INIT): choose the BLUE alliance. **After PLAY: press to switch between field-centric and robot-centric drive** (one buzz = field-centric, two blips = robot-centric). | `Controls.ALLIANCE_BLUE_BUTTON`, `Controls.FIELD_CENTRIC_TOGGLE_BUTTON` |
| Right trigger (RT) | Hold: shoot by hand (see the Manual TeleOp above). | `Controls.TRIGGER_THRESHOLD` |
| Right bumper (RB) | Hold: take POLLEN in. | `Controls.INTAKE_BUTTON` |
| Left bumper (LB) | **Hold: slow mode** (a third of the speed) for careful aiming. It is on the left hand, so you can drive slowly and take POLLEN in at the same time. | `Manual.SLOW_MODE_BUTTON`, `Manual.SLOW_MODE_SCALE` |
| Y, B, A, X | Hold: indexer / shooter flywheel / intake roller / corner servos run backward (see the Manual TeleOp above). Y and B (on gamepad 1 or gamepad 2) also cancel auto-score. | `Controls.UNJAM_INDEXER_BUTTON`, `UNJAM_SHOOTER_BUTTON`, `REVERSE_INTAKE_BUTTON`, `REVERSE_FEELERS_BUTTON` |
| View (Back) | **Hold half a second** with the robot's FRONT facing AWAY from you: it sets the robot's heading (the only thing a person sets). The position comes from odometry and is corrected by the Limelight whenever HIVE AprilTags are in view. Works only when it is not auto-scoring. | `Controls.HEADING_ZERO_BUTTON`, `Manual.HEADING_RESET_HOLD_SEC` |
| Menu (Start) | **Hold:** park assist. The robot drives itself into your own LOADING ZONE by a safe road, stops there and holds. The screen says "Parked: release the button". Letting go, pushing the left stick hard, or holding the shoot or a jam button gives the sticks back at once. Do this at the end of the match for the 5 PARK points. It needs a trusted position (the start pose or the View reset). Do not press A or B while you hold Menu: on the Driver Station, Menu (Start) with A or B pairs the gamepad again. | `Controls.PARK_BUTTON` |
| Xbox button, stick buttons (LS, RS), left trigger | Not used. | none |

While the robot auto-scores, the right trigger, the right bumper, A and X do nothing (the intake and the corner servos are switched off), because it may hold at most 4 POLLEN. A jam button (right bumper or B, on gamepad 1 or gamepad 2) cancels the auto-score and then works as written.
If you still hold D-pad up when you let go of a jam button, the auto-score can start again: let go of D-pad up first. The screen says **CLEARING A JAM** while you hold a jam button.

### "00 Robot Check"

| Control | What it does | Setting that changes it |
|---|---|---|
| A | Yes. Continue. Start the check you are on. | `RobotCheck.YES_BUTTON` |
| B | No, or "there is a problem". Stops a running motor at once. | `RobotCheck.NO_BUTTON` |
| Y | Skip this check (the safety check cannot be skipped). | `RobotCheck.SKIP_BUTTON` |
| X | Do the check again. | `RobotCheck.REPEAT_BUTTON` |
| Right stick push (RS) | In the gamepad check: finish early. | `RobotCheck.GAMEPAD_FINISH_BUTTON` |
| D-pad up, D-pad down | Scroll the summary when it is longer than the screen. | `RobotCheck.SCROLL_UP_BUTTON`, `RobotCheck.SCROLL_DOWN_BUTTON` |
| Every button and both triggers | In the gamepad check they are only tested, they do nothing. | `RobotCheck.GAMEPAD_BUTTONS_TO_CHECK` |
| Sticks, left stick push (LS), Xbox button | Not used. | none |

A press that comes less than 0.4 s after the screen changed is ignored (`RobotCheck.BUTTON_LOCKOUT_SEC`).

### "Limelight Diagnostic"

| Control | What it does | Setting that changes it |
|---|---|---|
| D-pad left | During INIT only: choose RED. | `Controls.ALLIANCE_RED_BUTTON` |
| D-pad right | During INIT only: choose BLUE. | `Controls.ALLIANCE_BLUE_BUTTON` |
| Everything else | Not used. The robot does not drive. | none |

### "Shooter Tuner"

| Control | What it does | Setting that changes it |
|---|---|---|
| D-pad up / down | **Press:** flywheel target speed +10 / -10 ticks per second. | `Shooter.TUNER_SPEED_STEP_TPS` |
| D-pad right / left | **Press:** recorded range +0.5 / -0.5 in. | `Shooter.TUNER_RANGE_STEP_IN` |
| Left bumper (LB) | **Hold** while you press D-pad: big steps (50 ticks per second, 2 in). | `Shooter.TUNER_SPEED_BIG_STEP_TPS`, `Shooter.TUNER_RANGE_BIG_STEP_IN` |
| A | **Press:** flywheel start / stop. | fixed in the code |
| B | **Hold:** feed POLLEN (only while the flywheel runs). | fixed in the code; `Shooter.FEEDER_FORWARD_POWER` |
| Y | **Press:** record a row with the current range and speed. | fixed in the code |
| X | **Press:** forget all recorded rows. | fixed in the code |
| Everything else | Not used. | none |

### Autonomous: "Auto Route Picker"

You use it **before PLAY** (INIT) with gamepad 1. After PLAY the robot drives by itself and no button does anything.

| Control | What it does | Setting that changes it |
|---|---|---|
| D-pad up | **Press:** the route before this one in the list (the list goes round). | `Run.MENU_PREVIOUS_ROUTE_BUTTON` |
| D-pad down | **Press:** the next route in the list. | `Run.MENU_NEXT_ROUTE_BUTTON` |
| D-pad left | **Press:** choose the RED alliance. | `Run.MENU_RED_BUTTON` |
| D-pad right | **Press:** choose the BLUE alliance. | `Run.MENU_BLUE_BUTTON` |

The Menu button (park assist) is a TeleOp button: it is in the table of "BioBuzzRobot" above and does nothing in the Auto Route Picker.

## Try auto-shoot on the field mat

- [ ] **52. Place the robot** on the default start place (step 38): RED, front touching the audience wall, centered on tile C1, in line with the HIVE, facing the wall. Put in the POLLEN the way you do in a match (at most 4).
  Measure the robot's **edges**, never the tape mark, when you place it.

- [ ] **53. Start "BioBuzzRobot".** INIT. Choose the alliance with D-pad left (red) or D-pad right (blue). The gamepad light turns red or blue.
  **You should see:** "Drive: Pedro + Pinpoint", any constants warnings, "Placeholders still to measure", the Vision line (the camera running), and "Start pose: default: center of tile C1, front against the audience wall" (or "carried over from the previous OpMode" if you ran an OpMode with the same alliance in the last 5 minutes; see step 54).
  **If not:** in BioBuzzRobot, "LEGACY drive" (the simple drive, without Pedro) means Pedro or the Pinpoint failed to start (check the name `pinpoint` and the cable). An error that names a constant means that number is wrong: fix it and run again.

- [ ] **54. Press PLAY.** The robot now believes it stands on the start place. (If you restart within 5 minutes, it keeps the old position. If you moved the robot by hand, put it on the start place and **hold View for 0.6 s**.)

- [ ] **55. Hold D-pad up.** Watch the screen and your hands.
  **You should see, in this order:** `Planning` (it may flash by), `Driving to the scoring pose` (skipped if you are already in place), `Aligning`, `Feeding`, `Done: 4 shot(s)`. The gamepad buzzes briefly when the robot arrives, and twice when it is done.
  **If not:** read the line `Waiting: ...` or `Stopped: ...` and use the tables below. If the Vision line shows no tags, the volley stops with `HIVE_NOT_VISIBLE` after about 1 s (`AutoShoot.MAX_UNSEEN_FLIPS` is 0, so it does not drive across the HIVE: see the `HIVE_NOT_VISIBLE` row).

- [ ] **56. Let go mid-way.** Start again and let go of D-pad up while the robot drives.
  **You should see:** the robot stops and gives control back at once.

- [ ] **57. Tip the HIVE and shoot again.** At the start of a match the UP cell holds 3 NECTAR and tips with the 3rd POLLEN. After a tip the new UP cell is empty and needs 8 POLLEN (7 do not). Tip the HIVE by hand or by shooting, then hold D-pad up again.
  **You should see:** the robot drives to the other side and shoots at the other cell. Press D-pad down if it goes to the wrong side.
  **If not:** see the row "wrong side" in the problem table.

- [ ] **58. Repeat for BLUE.** Choose BLUE at INIT with D-pad right. Start in tile D6, with the front against the wall opposite the audience wall.
  **You should see:** the same messages as in step 55.

- [ ] **59. Check drift correction** (it is on by default; it only works if step 43 agreed within about 1 in at several spots on the field).
  Push the robot a few inches off its place while it faces the HIVE, and watch the "Camera pose fix" line.
  **You should see:** `applied`, and the "Pose" settling back to the true spot within a second or two.
  **If not:** if the pose jumps the wrong way, set `Vision.POSE_CORRECTION_ENABLED` to `false` and fix the camera numbers (step 43). "ignored: camera disagrees by N in" means the difference is bigger than `Vision.POSE_CORRECTION_GATE_IN` (12 in; 30 in before the first correction of a run). A big disagreement everywhere often means the heading is wrong: hold View with the front facing away from you.
  If the pose settles too slowly or too jumpily, change `Vision.POSE_CORRECTION_GAIN` (up = faster, down = smoother) or `POSE_CORRECTION_MAX_STEP_IN`.

**Rule while you practise:** shoot only into the UP cell. The robot pauses when the tags disappear, but rule G417 is also the driver's job.

**What the screen says.** `Ready` (waiting for you), `Planning`, `Driving to the scoring pose`, `Aligning`, `Feeding`, `Waiting: <reason>` (the robot will go on when the reason is gone), `Stopped: <fault>` (it gave up; the gamepad buzzes
long and hard; let go of D-pad up and try again), `Done: N shot(s)`. The screen also shows the shots so far, the range and aim error, the flywheel speed, "HIVE up side" (which cell the robot thinks is up, and whether
the camera has seen it), the Vision line and the Pose.

**`Waiting:` reasons**

| Reason | What to try |
|---|---|
| `POSE_UNTRUSTED` | The robot does not know where it is. Put it on the start place and hold View 0.6 s. Check the Pinpoint cable. |
| `HIVE_UNCONFIRMED` | The camera has not seen the UP cell's tags (if the line adds `(camera sees no tags)`, it sees none of our tags at all). Do the Limelight steps. Or press D-pad down until "HIVE up side" names the cell that really is up. While you set up the camera you may set `AutoShoot.REQUIRE_HIVE_CONFIRMATION` to `false`. **Set it back to `true` before a match**: shooting into the DOWN cell is a foul. |
| `TAGS_LOST` | The tags vanished (a tip, or something in the way). Wait. If it pauses too often, raise `AutoShoot.VISION_LOSS_PAUSE_SEC`. |
| `OUT_OF_RANGE` | The range is outside the shot table. Add rows (steps 45 to 48). |
| `ROBOT_MOVING` | Still moving. Raise `AutoShoot.SHOT_MAX_SPEED_IN_S` or `SHOT_MAX_OMEGA_DEG_S` a little, or run the Foresight Tuner again. |
| `HEADING_ERROR` | The shooter does not point at the cell. Check the Pinpoint heading (Robot Check). `AutoShoot.SHOT_HEADING_TOL_DEG`. The camera trim is capped at 3 deg (`AutoShoot.VISION_HEADING_TRIM_MAX_DEG`). If the robot turns but never shoots, set `AutoShoot.VISION_TRIM_ENABLED` to `false`. |
| `FLYWHEEL_NOT_AT_SPEED` | See "flywheel never at speed" in the problem table. |

**`Stopped:` faults**

| Fault | What to try |
|---|---|
| `NO_POSE` | Same as `POSE_UNTRUSTED`. |
| `NO_FEASIBLE_POSE` | There is no legal place to stand. Widen the shot table (steps 45 to 48). Check the robot size numbers (step 13). `AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG`, `KEEPOUT_MARGIN_IN`, `WALL_CLEARANCE_IN`. |
| `APPROACH_TIMEOUT`, `APPROACH_STALLED` | It did not arrive or got stuck. Clear the way. Run the Foresight Tuner again. |
| `ALIGN_TIMEOUT` | It would not settle. A mecanum robot rarely settles under 1 in. `AutoShoot.ALIGN_POS_TOL_IN`, `ALIGN_HEADING_TOL_DEG`, `ALIGN_TIMEOUT_SEC`. |
| `SPINUP_TIMEOUT` | The shot gate never opened in 3.5 s (`AutoShoot.SPINUP_TIMEOUT_SEC`). The screen names the last refusal: `Stopped: SPINUP_TIMEOUT (gate: REASON)`. REASON is one of the `Waiting:` reasons above: use that row. Only `FLYWHEEL_NOT_AT_SPEED` points at the flywheel (see the problem table). |
| `DRIVER_OVERRIDE` | You pushed the left stick hard. If it happens by accident: `AutoShoot.DRIVER_OVERRIDE_STICK`, `DRIVER_OVERRIDE_SEC`. |
| `HIVE_NOT_VISIBLE` | At the spot the camera saw no tags. While it waits the screen says `(camera sees no tags)`. `AutoShoot.MAX_UNSEEN_FLIPS` is **0**: after `AutoShoot.HIVE_UNSEEN_FLIP_SEC` (1 s) of seeing no tags the volley stops with `HIVE_NOT_VISIBLE (camera sees no tags)` and the robot does not drive across the HIVE. Check the camera steps. **Set `AutoShoot.MAX_UNSEEN_FLIPS` to 1 only if you want the robot to drive once to the other side of the HIVE** (it waits 1 s there, then stops); let go of D-pad up to stop that drive at once. |
| `HIVE_UNCONFIRMED` | Same as the `Waiting:` reason. |
| `FEED_TIMEOUT` | No POLLEN seen (only when `Shooter.SHOT_COUNT_MODE` is `DIP`). Use `HYBRID` or `TIMED`. |

## Autonomous

**Autonomous** is the first 30 seconds of a match, when the robot drives itself. The way to run an auto is the OpMode **"Auto Route Picker"** (Driver Station, Autonomous list, group "2 Autonomous").
It has a **list of routes**. You choose one and the alliance (RED or BLUE) before PLAY, and the robot drives it by itself. The **LOADING ZONE** is the taped area beside the red wall where a robot ends and parks.

**What you see on the screen at INIT** (the picker shows it for the route and alliance you chose):

* **who tips the HIVE first**: our robot ("we tip first") or our partner's robot ("the partner tips first": then our robot waits for the partner and needs the camera);
* the **time** the route should take (the auto lasts 30 s) and **our points** (the partner's tip is never counted for us);
* the **route check**: the number of ERRORs and WARNs. An ERROR means the route breaks a rule or cannot work;
* the **Limelight** (the camera): is it working? A partner route cannot run without it;
* the **values still to measure** (the numbers in the constants file that are still guesses);
* **in plain words where to put the robot**, measured from the walls to the robot's **edges** (not to the middle of the robot).

If the first line of the picker screen (the `>>>` line) says **REFUSED**, the robot **will not move** after PLAY. Fix what the screen says (for example the route check, or the camera) or pick another route.

**The routes.** Every route's title starts with a **tier** word: **Safe** (easy to set up, nothing extra: start with these), **Standard** (one extra job or a harder place to start) and **Aggressive** (more points are possible, but there is more that can go wrong and it uses nearly all of the 30 s). A title that starts with **Advanced** is for experts only. Open `docs/autos/index.html` in a browser to see every route drawn for both alliances with its start place, time and points; the table of all routes is in [`docs/AUTOS.md`](AUTOS.md).

**What the robot does by itself.** It runs the route you chose, step by step. It **never fires at a cell the camera has not seen UP**. The first volley, at the cell that is UP from the start of the match, needs no camera. If the camera works but sees no tags, the robot waits 1 s (`AutoShoot.HIVE_UNSEEN_FLIP_SEC`) and then shoots the start cell as it would with no camera (the screen says `camera sees no tags: start cell assumed up`). If the camera shows any of our tags, the normal rules apply. Later volleys still need the camera. AUTO never guesses the other cell: a blind camera later ends the volley with `HIVE_NOT_VISIBLE (camera sees no tags)`. When AUTO ends it **stops everything** (the wheels, the shooter and the intake). It **keeps its position** (and the alliance) for "BioBuzzRobot", so you can start it without resetting. Nobody has run the picker on the real robot yet: stay next to it with the Driver Station, ready to press **STOP**.

- [ ] **60. Start the picker and choose.** Do steps 22 to 29 first: the picker needs Pedro and the Pinpoint. If they failed at INIT, every route is REFUSED and the first line of the screen says `EVERY route is refused because odometry failed (reason)`: in the Robot Configuration the Pinpoint must be named `pinpoint`, and its I2C cable and port must be good (steps 4 and 23b). Restart the robot app, and use the Manual TeleOp meanwhile. Then choose Autonomous, "Auto Route Picker", press INIT, and connect gamepad 1 (**Menu and A** together).
  The screen opens on a route that can run: **route 8 of 23, `self_shoot_only`** (the robot never moves), and its first line says `>>> READY`. **D-pad down** and **D-pad up** move through the list (it goes round at the ends). Routes 1 to 3 (`red_b1`, `red_c1`, `red_leave_park`) are still REFUSED. Routes 6, 7 and 8 are the Safe routes that shoot; route 9, `self_leave_park`, is the Safe route that never shoots. Then press D-pad left (RED) or D-pad right (BLUE).
  **First runs, in this order:** route 8 `self_shoot_only`, then route 7 `self_shoot_step_off`, then route 6 `self_anchor_shoot_park`.
  **If the shooter is broken:** run route 9 `self_leave_park` instead (no shooting, no camera: it leaves the wall and parks, 8 points).
  **You should see:** the route name and `[id]`, and the chosen alliance.
  **If not:** if the D-pad does nothing, the gamepad is not connected: press Menu and A again.

- [ ] **61. Place the robot with a tape measure.** Read the line **where to put the robot** on the screen. Put the side that faces the wall **on** the wall, square to it, and measure from the wall to the robot's **edge**, never to the tape mark.
  **You should see:** the distances on the screen match your tape measure.
  **If not:** move the robot. Never start a route from a different place than the screen says: the robot believes it stands there.

- [ ] **62. Wait for READY, clear the path, stand back, press PLAY.** Check the route check (0 ERROR), the Limelight line and the values still to measure.
  **You should see:** the first line of the screen says `>>> READY`. After PLAY the robot follows the route, the screen says the step, how many POLLEN the robot holds and how much of the 30 s is left, and then the robot stops.
  **If not:** `>>> REFUSED` means the robot will not move: read the reason, fix it or pick another route (a route with an ERROR cannot be fixed on the field). During the run, press STOP and look at the PROBLEM line on the screen and at the start place.
  The things nobody has checked on the real robot yet are listed in the last section of [`docs/AUTOS.md`](AUTOS.md), "Running an auto on the robot".

**The three old OpModes.** "RedAlliance_B1", "RedAlliance_C1" and "RedAlliance_LeavePark" still exist and still work the way they did, for the **RED** alliance only (there is no blue version). **With the current numbers they start the robot 0.57 in through the wall**, and the picker refuses their routes for that reason. So use the routes of the Auto Route Picker; the old OpModes are only for when you want to compare.

| OpMode | Where to place the robot | What it does |
|---|---|---|
| "RedAlliance_B1" | tile B1, front touching the audience wall. Right edge 26.2 in from the red wall | turns, shoots, then drives backward up the left side to the LOADING ZONE |
| "RedAlliance_C1" | tile C1, front touching the audience wall. Right edge 49.2 in from the red wall | shoots, then drives backward to the far end and toward the red wall |
| "RedAlliance_LeavePark" | tile A3, front touching the red wall. Left edge 61.5 in from the audience wall | drives out in two short lines. No shooting |

The edge distances use the file's `Robot.RIGHT_EXTENT_IN` and `Robot.LEFT_EXTENT_IN` of 8.81 in: the program starts with its center of rotation 35.0, 58.0 and 70.3 in from the wall, and the edge is that minus 8.81 in.
Left and right are the robot's own: stand behind the robot and look where it faces.
These three programs start with the center of rotation 9.2 in from the wall (the start line `poseFactory.of(..., 9.2, ...)` in `RedAlliance_B1.java` and `RedAlliance_C1.java`, and 9.2112 in `RedAlliance_LeavePark.java`).
With the front touching the wall, the center of rotation is `Robot.FRONT_EXTENT_IN` away. If you want to use an old OpMode, change that number in its start line to your measured number.

## If something goes wrong

| What you see | What to try |
|---|---|
| A TeleOp refuses to start at INIT, with a message that says BioBuzzConstants ... errors | The message names the constant. Fix that number (for example front + rear distance must equal the robot length: that one stops "BioBuzzRobot" only). The Manual TeleOp refuses to start only for errors in the settings it uses, the manual controls. |
| The Driver Station does not list the OpModes | Run step 2 again. |
| The robot drives the wrong way: stick forward, robot goes back (or slides or turns the wrong way) | In BioBuzzRobot: flip `Controls.MANUAL_FORWARD_SIGN`, `MANUAL_STRAFE_SIGN` or `MANUAL_TURN_SIGN` between `1.0` and `-1.0`, one at a time. In the Manual TeleOp there are no stick-sign settings: ask a mentor. Its wheel directions are in `MecanumDrive.configureMotors`. |
| The robot twists or jerks instead of driving straight, or the Robot Check says a wheel went backward | A wheel direction is wrong. In BioBuzzRobot: redo the Mecanum Tuner (step 23): the four `Direction` lines in `drivetrainConfig` in the Pedro file. In the Manual TeleOp: ask a mentor (its wheel directions are in `MecanumDrive.configureMotors`). Run the Robot Check again. |
| The Pedro tuner page does not open | The laptop must be on the Robot Controller's Wi-Fi, and the Driver Station must stay connected. Try `http://192.168.43.1:10158` again. |
| BioBuzzRobot says "LEGACY drive" | Pedro or the Pinpoint did not start. Check the name `pinpoint`, the cable, and the Robot Check Pinpoint check. (The Manual TeleOp always uses the simple drive and does not use Pedro or the Pinpoint.) |
| The camera is not seen: "NO Limelight", or the status is `NOT_CONNECTED`, `NO_RESULT`, `STALE`, `STALLED` or `WRONG_PIPELINE` | Check the USB cable in the blue port. Wait 20 s after power-on. The configuration name must be exactly `limelight`. Pipeline 0 must be the AprilTag pipeline (upload the team's file, step 37, and check step 36). Open the Limelight page (step 35). |
| The camera sees no tags | Check pitch, exposure (redo it under the field's lights, step 36), marker size 82.55 mm, the ID filter (step 37) and Full 3D (step 36). Is the HIVE in view from this spot? |
| The flywheel never gets to speed (`FLYWHEEL_NOT_AT_SPEED`, `SPINUP_TIMEOUT`) | For `SPINUP_TIMEOUT` read the name after `gate:` first: it is the flywheel only if it says `FLYWHEEL_NOT_AT_SPEED`. Use a fresh battery. The target must be below what the motor can do (about 2800 ticks per second). Check the flywheel cable and encoder (Robot Check, flywheel). `Shooter.FLYWHEEL_PIDF_P` (40) and `FLYWHEEL_PIDF_F` (12.5) are goBILDA's starting numbers. `Shooter.AT_SPEED_BELOW_FRAC`, `AT_SPEED_ABOVE_FRAC`, `AT_SPEED_RISE_SEC` widen the "at speed" window. |
| The robot will not shoot | Read the `Waiting:` or `Stopped:` line and use the tables in "Try auto-shoot". |
| A POLLEN is **jammed** in the indexer or the flywheel | In the Manual TeleOp: **hold the right bumper** (the indexer runs slowly backward) or **hold B** (the flywheel runs slowly backward). They stop when you let go, and the flywheel brakes. In "BioBuzzRobot", let go of D-pad up first (it can start the auto-score again). A POLLEN stuck in the front: hold **A** (roller) or **X** (corner servos). If it will not free, switch the robot off, then free it by hand with a mentor. The jam speeds are `Shooter.FEEDER_REVERSE_POWER` and `Shooter.FLYWHEEL_UNJAM_POWER` (0.15 each). Raise one a little at a time. The TeleOp refuses numbers above 0.5 (`Controls.UNJAM_MAX_POWER`). |
| Every shot at one distance is high or short | In BioBuzzRobot: change that row of `Shooter.SHOT_TABLE` (a lower speed for high, a higher speed for short). In the Manual TeleOp: press D-pad up or down until it scores, write the speed down, and after the match set `Shooter.MANUAL_TARGET_TPS` to it and `Shooter.MANUAL_MIN_TPS` to about 80 percent of it. |
| Shots are wrong only beyond some distance | Add table rows out to that distance. |
| Every shot lands to one side | `Robot.LAUNCH_POINT_LEFT_IN`: is the ball exit really on the center line? |
| The volley ends with 3 or fewer although 4 were fed (for example after only 1 or 2 shots) | Raise `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` (it is 1.8 s). Or `Shooter.SHOT_DIP_FRAC` is too big (shallow dips not seen). |
| It counts shots that did not happen | `Shooter.SHOT_DIP_FRAC` too small, or raise `Shooter.SHOT_REFRACTORY_SEC`. |
| It counts no shots although balls leave | `Shooter.SHOT_DIP_FRAC` is too small (step 49): the flywheel never gets back above the dip line. Raise it a little. |
| It feeds two POLLEN at once, or jams | Change `Shooter.FEEDER_FORWARD_POWER`. Use `Shooter.FEED_MODE` = `GATED_PER_BALL` and check `Shooter.FEED_SECONDS_PER_SHOT`. |
| The feeder runs the wrong way | Set `Shooter.FEEDER_INVERTED` to `true`. |
| The robot creeps when you let go of the sticks | In BioBuzzRobot: raise `Controls.STICK_DEADBAND` a little. The Manual TeleOp has no deadband setting: ask a mentor. |
| One shot, then a long pause | Lower `Shooter.AT_SPEED_RISE_SEC`, or raise `Shooter.AT_SPEED_BELOW_FRAC` a little. |
| It goes to the wrong side after a tip | Press D-pad down. If it happens often, check the camera steps. Settings: `Vision.HIVE_CONFIRM_FRAMES`, `HIVE_CONFIRM_SEC`, `HIVE_LOST_SEC`. |
| It switches sides in the middle of a volley when nothing tipped | Raise `Vision.HIVE_LOST_SEC` (the tags were blocked for a moment). |
| It swings wide near the wall or the HIVE | Lower `AutoShoot.KEEPOUT_MARGIN_IN` or `WALL_CLEARANCE_IN`. Check the robot size numbers. |
| The camera says DOWN for the up cell | Do the three-move test (step 41). The camera is upside down (step 36b): if `tx` **and** `ty` are both backwards, set `Vision.CAMERA_RESULTS_ROLLED_180` the other way (`true` to `false`, or `false` to `true`). Do **not** flip the two single switches instead. (From very close, about 24 in, DOWN is normal: use the start place of step 38.) |
| Tags are detected but no cluster line appears in the Limelight Diagnostic | The Diagnostic only shows the HIVE of the alliance you chose at INIT (D-pad left = RED, D-pad right = BLUE). RED reads tags 30 to 37 (audience side 34 to 37, far side 30 to 33). BLUE reads tags 38 to 45 (audience side 38 to 41, far side 42 to 45). Check that the tag numbers on the tag lines belong to your alliance. Check that the whole cluster of four tags is in view. Check the marker size (82.55 mm) and Full 3D (step 36): without Full 3D there is no `centre` line. |
| In the Pedro tuners or tests the robot drives much farther than 48 in (or the tuner prints offsets of exactly 0) | The Pinpoint is not measuring the real distance. Run "Pinpoint Live" (step 23b): a FAULT status or zero ticks means a pod cable or port. The team's pods are 4-bar pods, so a distance of 32 in for a real 48 in means a pod wheel is not pressed on the floor or does not turn freely (step 23b), not a wrong pod kind. |
| The position slowly drifts | Put the robot on the start place and hold View for 0.6 s. After step 43, try drift correction (step 59). |

## Reference: the robot configuration

The robot configuration was made on the Control Hub on 2026-11-13 and the stable code works with it (step 4). Keep this table for the day a configuration is lost (a new Control Hub, a reset, or only "Rookie Team" in the list). On the Driver Station open the three-dot menu, then Configure Robot, and make one entry for each part in the table. **The names must be exactly as written, capital letters included.** **The port must also match the real wiring:** each part has to be set on the same motor, servo or I2C port it is plugged into on the Control Hub. A part set on the wrong port shows up as a dead part, or, for the Pinpoint, as the error "Error communicating with I2C device(s) 'pinpoint'". The Pinpoint with the odometry pods is on I2C **bus 3**; if its cable moves, change the bus here too.

| Name | Part | Type |
|---|---|---|
| `frontLeft`, `backLeft`, `frontRight`, `backRight` | the four wheel motors | motor |
| `pinpoint` | goBILDA Pinpoint (position computer) | I2C device |
| `flywheel` | the flywheel at the back | motor |
| `feeder` | the feeder at the back | continuous-rotation servo |
| `intakeMotor` | the front roller | motor |
| `servoLeft`, `servoRight` | the two corner intake servos | continuous-rotation servo |
| `limelight` | the Limelight 3A camera | it appears when you scan (it may be listed under Ethernet devices); rename it `limelight` |
| `imu` | the Control Hub's built-in gyro; field-centric drive needs this name (without it the Manual TeleOp still runs, robot-centric only) | built in |

These are `BioBuzzConstants.Hardware`. A **continuous-rotation servo** spins like a motor instead of turning to an angle. Save the configuration and make it the active one.
**You should see:** the configuration name on the Driver Station main screen.
**If not:** a name that is wrong by one letter is the usual reason. Check the capital letters.

## How it works, in ten lines

1. The Pinpoint (two small wheels and a gyro) tracks the robot's pose. Pedro drives to a pose using it.
2. The Limelight finds the four AprilTags of each HIVE cell. Their order and height tell the code which cell is UP.
3. The tags are on the cells, and the cells move, so the camera cannot say where the robot is on the field. The Pinpoint does that. The camera gives alignment, and an optional small correction of drift.
4. In "BioBuzzRobot", hold D-pad up and the controller **plans**: it picks the closest legal spot in front of the UP cell, with the robot's back (the shooter) toward the cell and the range inside the shot table.
5. It **drives** there around the walls, the HIVE frame and the FLOWERS (the POLLEN holders on the walls), checking the whole robot rectangle, not just its center.
6. It **aligns** and holds the spot. The camera trims the heading toward the aim point.
7. It **feeds**: the feeder runs only while every condition is true: the pose is trusted, the UP cell is confirmed, the tags are in view, the range is in the table, the robot is still, the shooter points at the cell, and the flywheel is at speed.
8. It counts shots by the dip in flywheel speed, and stops at 4 (rule G407). If the tags vanish, the cell may be tipping, so the feeder pauses and the robot plans for the other cell.
9. Let go of D-pad up and you have manual control at once. A button held through INIT cannot start a volley.
10. The field is the same after a half turn, so everything is written for RED and BLUE is the same numbers turned half a turn. The rules built in: G407 (4 POLLEN), G417 (only the UP cell), G409 (do not catch what a tipping HIVE drops), and in autonomous G402 (stay on your own half) and G401 (no driver input).

The logic is plain Java that is tested on a laptop with no robot (`./gradlew :TeamCode:testDebugUnitTest`). Auto-shoot has not been tested on the robot yet. The folders are in the README.

## Measure later, for the planned autonomous routes

You do not need these today. They feed the planner that checks routes on a computer (`docs/AUTOS.md`). Do them when you build autonomous routes. All names are in the block `Auto` unless noted.

* **HIVE tip numbers.** FIRST's own field documents say an empty cell tips with the 8th POLLEN (7 do not) and a cell with the 3 staged NECTAR tips with the 3rd POLLEN (2 do not). Check it on your HIVE:
  3 NECTAR placed gently at the back of the UP cell, then 2 POLLEN (no tip), then 3 (tip); an empty cell with 7, then 8. The planner plans one POLLEN more than the minimum (`Auto.TIP_PLANNING_MARGIN_POLLEN`) because a real field drifts.
  Weigh a few POLLEN and NECTAR on a kitchen scale (AndyMark lists 0.055 lb and 0.091 lb): the code counts one NECTAR as 5/3 POLLEN (`Auto.NECTAR_POLLEN_EQUIVALENT_NUMERATOR` and `_DENOMINATOR`).
* **Where tipped balls land.** Tip a HIVE and mark where the first balls touch the floor, measured out from the HIVE's middle line, and how many seconds until everything stops rolling: `Auto.TIP_SPILL_REACH_IN` (40 in),
  `Auto.TIP_SPILL_MARGIN_IN` (6 in), `Auto.TIP_SPILL_CLEAR_SEC` (3 s). A robot may not catch what a tipped HIVE releases (rule G409).
* **Does the 4th POLLEN go?** Film a volley of 4 at a HIVE that the 3rd POLLEN tips. Count the frames: how long a POLLEN is in the air (`Auto.BALL_FLIGHT_SEC`, 0.5 s) and how long from the tipping POLLEN landing until the feeder stops (`Auto.TIP_STOP_LATENCY_SEC`, 0.85 s).
* **The partner team.** Ask whether their autonomous shoots the first tip of the HIVE, and when it is done: `Auto.PARTNER_FIRST_TIP_DONE_SEC` (12 s is a guess).
* **LEAVE and the wall.** Ask a referee whether a robot that touches the wall in the LOADING ZONE at the end of autonomous keeps LEAVE (`Auto.LEAVE_WALL_MARGIN_IN`, 1.5 in).
* **The FLOWER pick-up.** One flat intake wheel turns into the bottom POLLEN of a FLOWER and rolls it out over the ring's lip. Do it by hand with both wheels. The numbers: `Auto.FLOWER_WHEEL_START_OFFSET_IN`,
  `Auto.FLOWER_WHEEL_PRESS_OFFSET_IN`, `Auto.FLOWER_WHEEL_BALL_INBOARD`, `Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC`, `Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC`, `Auto.FLOWER_WIGGLE_TURN_SEC`, `Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN`,
  `Auto.FLOWER_CHASSIS_CLEARANCE_IN` and `Robot.INTAKE_REACH_IN`. The spinning wheel must pull the ball toward the robot. Print or watch the robot's pose during one wiggle: the pose point must not slide more than about 0.3 in. Also measure the real FLOWER: the distance from the wall to the middle of the POLLEN stack (the drawing says 2.634 in), the hole the bottom POLLEN sits in (3.04 in; the rule book says 2.79 in), the height of the ring's lip (0.35 in; the rule book says 0.43 in), and which parts of your robot are taller than 11.44 in (the FLOWER's wall bracket sticks out 1.67 in from the wall at 11.44 to 11.84 in above the floor). Details: "Taking POLLEN from a FLOWER" in [`docs/AUTOS.md`](AUTOS.md).
* **FLOWER pick-ups:** the model says the flat wheels fall about 0.8 in short of the POLLEN with the chassis kept outside the FLOWER base; check with a tape and by trying it at the real FLOWER whether the robot body can drive over the 0.35 in bottom ring of the FLOWER (ground clearance is about 0.94 in); if it can, tell the lead so the keep-out can be relaxed.
* **The real top of the Limelight** (`Robot.HEIGHT_IN`): the team says the robot is about 15 in tall with the camera on top, but that is a rounded number. Measure from the floor to the very top of the Limelight with a tape. The planner uses it (with a 1 in margin, `Auto.HIVE_SOLID_HEIGHT_IN`, 16 in) to decide which parts of the HIVE the robot can pass under.
* **The lane under the HIVE** (only if a route uses it): the distance between the inner faces of the two foot bars (about 45.5 in) and between the leg stubs at your tallest part's height. Push the robot through by hand with the camera on: nothing may touch.
