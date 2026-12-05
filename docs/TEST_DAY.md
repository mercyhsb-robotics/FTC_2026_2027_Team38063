# Test day checklist

Only two things are left to test on the robot:

* **the autonomous routes** (section 3): every route is new or reworked, and none has run yet;
* **the Kinetic laptop app** (section 2): our Kinetic code changes with each new Kinetic release.

Everything else has passed on the robot (Robot Check, driving, heading, camera, shot table, auto-aim, park assist).
If you change one of those, the "redo" list in [`START_HERE.md`](START_HERE.md#redo-only-if-you-change-something) says what to run again.

One action per box. Do the boxes in order. Read **You should see** after each one. If you do not, read **If not**. Buttons: [`CONTROLS.md`](CONTROLS.md).

> **STOP** boxes: if the check fails, do **not** do the later boxes that the STOP names. Ask a mentor.

One person always holds the Driver Station, ready to press **STOP**. Hands, hair and sleeves away from the wheels, roller and flywheel.

**With the Kinetic laptop app:** open its **Test Day** page; it loads this list, gives every box Pass / Fail / Skip, notes and INIT / START / STOP buttons for the OpMode the box names, and writes a report to `docs/test-results/`. The Driver Station is still the emergency stop.
How our robot uses Kinetic: [`KINETIC.md`](KINETIC.md). Before an event: [`START_HERE.md`](START_HERE.md#before-an-event).

## 1. Before you go

- [ ] **1.1** Get the code to test: open the project in Android Studio and pull the latest version (**Git**, **Pull**). Ask a mentor which version to test.
  You should see: no red errors after Android Studio finishes loading. If not: ask a mentor.
- [ ] **1.2** Build and deploy it ([`START_HERE.md`](START_HERE.md#build-and-deploy)).
  You should see: `BUILD SUCCESSFUL`, then `Success` (Kinetic: every step ✓ and "the robot runs your current commit"). If not: ask a mentor. Do not edit code to "fix" it.
- [ ] **1.3** Pack: charged batteries (3 or more for the autos), gamepad, USB cables, tape measure, painter's tape, 20 POLLEN and 3 NECTAR (section 3 refills the GARDEN and FLOWERs), a printout of this list.
- [ ] **1.4** Kinetic **Tunables** page, filter **Saved on robot**.
  You should see: the list is empty. If not: do E1 of [`START_HERE.md`](START_HERE.md#before-an-event) (**Write to code…**, then **Revert all**).
- [ ] **1.5** At the field: do "Before every match" of [`START_HERE.md`](START_HERE.md#before-every-match) once, with "BioBuzzRobot".
  You should see: every step as written there. If not: fix it first ([If something goes wrong](START_HERE.md#if-something-goes-wrong)).

## 2. Kinetic dashboard (only with the laptop app; robot on blocks, no POLLEN; [`KINETIC.md`](KINETIC.md))

- [ ] **2.1** Laptop on the robot's Wi-Fi. Open Kinetic. Open the default tabs: Setup, Autonomous, TeleOp, Testing, Tuning.
  Older tabs? Take the note **New default tabs**, **See them…**, **Open as a new layout** (or **File**, **Open the default tabs as a new layout**).
  You should see: the robot connected (`192.168.43.1:5810`, or `:5812` if 5810 was busy), live telemetry, on **Code & Deploy** "the robot runs your current commit", the 5 tabs, and **Settings**, **About** shows Kinetic 1.6.0 or newer.
  If not: Wi-Fi again; update Kinetic (**Help**, **Check for updates**). No laptop app is fine: skip section 2 (the robot behaves the same).
- [ ] **2.2** **"Manual TeleOp"**: INIT, PLAY, move the left stick a little. Click the **Setup** tab (a click pauses the automatic tab switching).
  You should see: **Loop time** about ____ ms, new once a second (the mean; hardware monitor off, no **Hub health** widget on the tab: they slow the loop). **TeleOp** tab: the **Drive** wheels follow the stick; **Heading** follows the robot when you turn it by hand. If not: [`KINETIC.md`](KINETIC.md#what-the-robot-sends).
- [ ] **2.3** STOP. **"Shooter Tuner"**: INIT, PLAY, press **A** (flywheel on). Open the **Tuning** tab.
  You should see: the **Flywheel tuner** (Mechanism **Automatic (Shooter)**) with the target and measured speed and the 4 `FLYWHEEL_PIDF` gains, and **At speed** on. If not: [`KINETIC.md`](KINETIC.md#tune-the-flywheel-pidf).
- [ ] **2.4** **Shot table** card, settings (⚙): turn on **Robot record button** (`Shooter/Record row`). Click **Record row**.
  You should see: "Added row {39.0, 1125}" or "Replaced row ..." (the tuner's range and speed) and the same row under "Recorded rows" on the Driver Station. Then click **Revert** in the card to throw the test row away (do not **Send live**). If not: the flywheel must be on.
- [ ] **2.5** STOP. **"Auto Route Picker"**: INIT (do not PLAY).
  You should see: on the **Setup** tab, **Auto choices** shows the route and the alliance, and **Robot status** shows the route and READY or REFUSED. STOP.
- [ ] **2.6** **Setup** tab, **Robot status** card. Dashboard data ____ of ____ found. Click **What's missing?**
  You should see: only **Game piece** missing (no POLLEN sensor: expected). If not: the robot was switched off since 2.2 (do 2.2 to 2.5 again), or write down what is missing ([`KINETIC.md`](KINETIC.md#cards-that-stay-missing-and-why)).
- [ ] **2.7** INIT **"BioBuzzRobot"**. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**.
  You should see: the labels with the badge **From robot**, the same as [`CONTROLS.md`](CONTROLS.md). If not: write down the wrong ones. STOP.
- [ ] **2.8** No OpMode running. **Hardware** page, **Hubs** card: turn on **Live hub readings**. Battery on the Driver Station ____ V.
  You should see: a row for the Control Hub and the Expansion Hub, each **Input** within about 0.5 V of the Driver Station battery, **Firmware** with no **!** mark (not **Older than 1.8.2**, no **Differs from**: the same on both hubs), no **Hub warnings**, no fault chip in the status bar.
  If not: write down the warning or fault and the hub; for a firmware **!** mark, write down both hub versions ([`KINETIC.md`](KINETIC.md#hardware-page-robot-health)). Either way, leave the **Hardware** page at the end (it reads the hubs only while the card is on screen, and that slows the loop).
- [ ] **2.9** STOP. **"Shooter Tuner"**: INIT, PLAY, press **A** (flywheel on). Wait for at speed, then feed 3 POLLEN, one at a time (robot on blocks, nobody in front).
  You should see: `Shooter/Shots` (Kinetic **Telemetry**) goes 1, 2, 3, the same as "Shots counted by dip" on the Driver Station; a new INIT starts it at 0. If not: write down both numbers ([`KINETIC.md`](KINETIC.md#launch-count-and-practice-match)). STOP.

Drive Tuning ("Kinetic Drive Tuning") and Mechanism Tuning ("Kinetic Mechanism Tuning") are not test-day steps: see [`KINETIC.md`](KINETIC.md#kinetic-drive-tuning) and [`KINETIC.md`](KINETIC.md#mechanisms-page-and-kinetic-mechanism-tuning).

## 3. Autonomous test order (Autonomous, group "2 Autonomous", **"Auto Route Picker"**)

Safest first. One box = one route. Run it **RED** first, then **BLUE** if there is time (BLUE needs the blue HIVE, tags 38 to 45, with its far-side cell UP).
The numbers come from the route checker of the current code ([`autos/index.html`](autos/index.html)). Times use speeds nobody has measured yet: compare, do not trust them to the second.

* **Picker N** = the number on the INIT screen (`Route N/36: <short name>`). D-pad up / down to get there.
* **Place:** the `Start <tile>:` line on the INIT screen says the same thing in fewer words. Line the robot up with the floor tiles: "centered on C1" = the middle of the robot over the middle of tile C1; "left edge on the A6/B6 seam" = that edge over the seam.
  Left and right are the robot's own: stand behind it, looking where it faces.
* **POLLEN:** every route starts holding 4. "Takes" = picked up, "shoots" = fired at the HIVE.
  The first tip: the UP cell holds 3 NECTAR, so 3 POLLEN can tip it and 4 make it sure. A cell that comes up after a tip is empty and needs 8.
* At a volley the robot stands on the route's own shooting spot and the camera may **turn** it onto the cell (at most 15 degrees). It never drives it.
  Only routes 29, 30 and 36 let the planner pick the spot: they wait 30.1 in from the cell, too close, so their volley first steps out to a spot the planner picks
  (up to 30 degrees off the cell's center line, 31.5 to 41.5 in from it).
* **Latest tip** (TIP 2 and PARTNER TEAMS boxes): the gallery's latest partner tip that still works (the real limit). Tip at least 0.3 s before it: a tip right at the limit can miss the give-up time (camera frame timing). Every "Tip it by" and "tell Team M" time already takes off that 0.3 s, and so does the Driver Station line `partner must tip by`.
* **End spot:** where the robot should stop (RED). BLUE ends in the same place turned half a turn (its own LOADING ZONE, on the blue wall).

### 3.0 Before any auto (every run)

- [ ] **3.0.1** Battery: freshly charged, 12.4 V or more on the Driver Station. Change it when it drops below that.
- [ ] **3.0.2** Robot: the active configuration is `robot-config/Competition.xml` (with `imu` and `limelight`). The code is from box 1.2.
- [ ] **3.0.3** Field reset. RED: the audience-side cell is UP with the 3 NECTAR in it. BLUE: the blue HIVE's far-side (rear) cell is UP with the 3 NECTAR. The GARDEN has 4 POLLEN. Each FLOWER has 4 POLLEN. The robot holds exactly 4 POLLEN (never more, G407).
- [ ] **3.0.4** INIT "Auto Route Picker". Press **Menu + A**. The screen opens on route 1 of 36, `self_shoot_only` (`Route 1/36: TIP 1: shoot 4, do not move`). D-pad up / down to the box's picker number. **D-pad left** = RED, **D-pad right** = BLUE.
  You should see: `>>> READY`, the right `RED alliance` / `BLUE alliance` and `Route N/36: <short name>`. If not: `>>> REFUSED` = read the reason, do not run. Every route refused = the Pinpoint did not start ([`AUTOS.md`](AUTOS.md#run-it-on-the-robot)).
- [ ] **3.0.5** Camera: there is no `Camera ...` line (it shows on every route whenever the Limelight is not OK). Once per start place, check that the camera sees the HIVE tags from there ("Limelight Diagnostic", `tags` above 0 on the Frame line).
  If not: routes that shoot only at the start cell still run (with no tags in view they wait 1 s, then shoot). The second volley of 3.4.5 and 3.8.5 is skipped without it, and the TIP 2 and PARTNER TEAMS routes (3.5, 3.7, 3.8.6 to 3.8.14, 3.9) are refused.
- [ ] **3.0.6** Place the robot on the tiles, square to the wall (the box's **Place** words).
- [ ] **3.0.7** One person holds the Driver Station, ready to press **STOP**. Everyone else off the field, except the person who plays the partner in 3.5, 3.7, 3.9 and the TIP 2 boxes of 3.8:
  they stand beside the HIVE on the side of the cell that is UP at the start, out of the path in the picture, and step off the field once the HIVE has tipped. The path in the picture is clear. Film the run if you can (times).
- [ ] **3.0.8** After every run, write down: the last `Doing` line, every `PROBLEM` line, the time it stopped, and how far (tape) the robot stopped from the box's **End spot**.
- [ ] **3.0.9** During every volley, read the **`Shooter`** line: `measured / target tps, at speed yes/no, gate ...`.
  `gate open` = the feeder may run. Any other word is why it may not (`OUT_OF_RANGE`, `HEADING_ERROR`, `ROBOT_MOVING`, `FLYWHEEL_NOT_AT_SPEED`, ...); `- (ALIGN)` = still aiming; `- (starting)` = FEED just began, gate not checked yet.
  `at speed no` for a long time with measured well under target = a flywheel problem ([If something goes wrong](START_HERE.md#if-something-goes-wrong)). A volley that ends with no shot leaves a `PROBLEM` line: the last gate word, or "hopper empty, or the shot counter missed the balls" if the gate was open.
  A `CHECK: camera range X in vs odometry range Y in at the same spot` line = the camera measures the range more than 3 in off (the volley still uses the route's range).
  If you saw a CHECK line, after the run: put the robot on the anchor start (as 3.2.1) and compare the camera's "range to aim point" (Limelight Diagnostic) with 39.0 in.
  Off by more than 3 in: check the Limelight marker size (82.55 mm), `Vision.CAMERA_PITCH_UP_DEG` and `Vision.CAMERA_FORWARD_IN` with a tape.
- [ ] **3.0.10** After the first route that drives (once): when AUTO ends, the Driver Station has picked "BioBuzzRobot". Do not move the robot. Press INIT.
  You should see: `START POSE: AUTO`. If an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen (the order is NONE, AUTO, START PLACE). After PLAY the `Position` line is `KNOWN` near where the route ended.
  If not: write down the START POSE and `Position` lines. If the robot was moved after the autonomous, always choose NONE.

### 3.1 NO SHOT: drive and park

- [ ] **3.1.1** Picker **33** `self_leave_park`, tile C1 (BLUE D6). Picture: [RED](autos/33_self_leave_park_red.svg), [BLUE](autos/33_self_leave_park_blue.svg)
  Place RED: Front on the audience wall. Centered on tile C1. Facing the audience wall. BLUE: Front on the rear wall. Centered on tile D6. Facing the rear wall.
  Route: slides along the audience wall to the left corridor (5.7 in off the wall), then one diagonal leg up the corridor into the LOADING ZONE, turning on the way. About 3.9 s.
  POLLEN: takes 0, shoots 0 (keeps its 4). Tips: 0. End spot: LEAVE + PARK at the audience end of the LOADING ZONE (6.5 in into it, 16 in of the zone left free behind it), back edge 3.3 in from the red wall, facing the blue wall.
  Watch: each leg ends where the picture shows; the robot keeps clear of the HIVE in the corridor.
  You should see: `the route is over: holding the last pose`, no `PROBLEM` line, the robot within about 2 in of the end spot, not touching a wall. If not: STOP; write down the `PROBLEM` line and where it stopped.
- [ ] **3.1.2** Picker **31** `red_leave_park`, tile A4 (BLUE F3). Picture: [RED](autos/31_red_leave_park_red.svg), [BLUE](autos/31_red_leave_park_blue.svg)
  Place RED: Front on the red wall. Centered on tile A4. Facing the red wall. BLUE: Front on the blue wall. Centered on tile F3. Facing the blue wall.
  Route: slides along the red wall (3.4 in off it) into the LOADING ZONE, still facing the wall. About 1 s.
  POLLEN: takes 0, shoots 0. Tips: 0. End spot: LEAVE + PARK at the audience end of the zone (6.5 in into it), front edge 3.4 in from the red wall.
  Watch: the robot really ends inside the zone; no wall touched at the end.
  You should see: the same as 3.1.1. If not: STOP; write down how deep the robot is in the zone.
  > **STOP: either drive route fails.** Do not run routes that drive. 3.2.1 (`self_shoot_only`) may still run.

### 3.2 TIP 1: shoot in place

- [ ] **3.2.1** Picker **1** `self_shoot_only`, tile C1 (BLUE D6). Picture: [RED](autos/01_self_shoot_only_red.svg), [BLUE](autos/01_self_shoot_only_blue.svg)
  Place RED: Front on the audience wall. Centered on tile C1. Facing the audience wall. BLUE: Front on the rear wall. Centered on tile D6. Facing the rear wall.
  Route: spins up and fires the 4 pre-loads at the UP cell from where it stands, then stops. About 6 s.
  POLLEN: takes 0, shoots 4. Tips: 1 (the first tip). End spot: where it started (no LEAVE: it still touches the wall; no PARK).
  Watch: the feeder stops only about 0.85 s after the tipping POLLEN lands, so the 4th POLLEN is probably fired too (that is the WARN, and it is fine).
  You should see: 4 POLLEN fired, 3 or 4 land, the HIVE tips, the robot does not drive. If not: shots high or short = redo the shot table (START_HERE, "Redo only if you change something"); fewer than 4 fired = `Shooter.EMPTY_AFTER_LAST_SHOT_SEC`.
- [ ] **3.2.2** Picker **2** `self_shoot_slide_off`, tile C1 (BLUE D6). Picture: [RED](autos/02_self_shoot_slide_off_red.svg), [BLUE](autos/02_self_shoot_slide_off_blue.svg)
  Place: as 3.2.1.
  Route: fires the 4 pre-loads from the start, then slides along the audience wall toward the red wall and stops. About 7.5 s.
  POLLEN: takes 0, shoots 4. Tips: 1. End spot: LEAVE only: front edge 5.7 in from the audience wall, right edge 21.1 in from the red wall.
  Watch: the slide starts only after the volley; the robot ends off every wall.
  You should see: as 3.2.1, then the robot at the end spot, not touching the wall. If not: STOP; write down the `PROBLEM` line.
  > **STOP: no shot scores.** Fix the shot before the routes that shoot. 3.1 routes still work.

### 3.3 TIP 1: shoot and park

- [ ] **3.3.1** Picker **3** `self_anchor_shoot_park` (the basic route), tile C1 (BLUE D6). Picture: [RED](autos/03_self_anchor_shoot_park_red.svg), [BLUE](autos/03_self_anchor_shoot_park_blue.svg)
  Place: as 3.2.1.
  Route: fires the 4 pre-loads from the start, slides along the audience wall to the left corridor, then one diagonal leg up the corridor into the LOADING ZONE, turning on the way. About 9.9 s.
  POLLEN: takes 0, shoots 4. Tips: 1. End spot: as 3.1.1 (LEAVE + PARK at the audience end of the zone, back edge 3.3 in from the red wall).
  Watch: the left edge (toward the HIVE) stays about 4 in clear of the HIVE in the corridor.
  You should see: the tip, then the park; no `PROBLEM` line. If not: STOP; write down the `PROBLEM` line.

### 3.4 TIP 1: GARDEN pick-ups

- [ ] **3.4.1** Picker **6** `self_garden_carry_park`, tile C1 (BLUE D6). Picture: [RED](autos/06_self_garden_carry_park_red.svg), [BLUE](autos/06_self_garden_carry_park_blue.svg)
  Place: as 3.2.1.
  Route: fires 4 from the start, drives along the audience wall to a spot in front of the GARDEN (front edge 7.2 in off the wall), drives straight in slowly with the intake on (front edge 0.2 in off the wall), runs the intake (3 s planned), backs straight out, slides to the corridor, one diagonal leg into the zone, parks. About 16.7 s.
  POLLEN: takes 4, shoots 4. Tips: 1. End spot: as 3.1.1, holding 4 POLLEN for TELEOP.
  Watch: the robot stops IN FRONT of the GARDEN and only then drives straight in (it must never slide sideways into the POLLEN); how many GARDEN POLLEN go in and how long it takes; the intake stops at 4 held.
  You should see: 4 POLLEN in the robot at the end (count them), parked. If not: write down how many and the time.
- [ ] **3.4.2** Picker **7** `self_garden_carry_hide`, tile C1 (BLUE D6). Picture: [RED](autos/07_self_garden_carry_hide_red.svg), [BLUE](autos/07_self_garden_carry_hide_blue.svg)
  Place: as 3.2.1.
  Route: as 3.4.1 up to the GARDEN, then instead of parking a short slide into the empty GARDEN corner, still facing the audience wall. About 13.6 s.
  POLLEN: takes 4, shoots 4. Tips: 1. End spot: LEAVE only (no PARK): 2.5 in from the red wall, front edge 5.0 in from the audience wall, holding 4 POLLEN.
  Watch: the slide into the corner stays above the POLLEN row (it never drives in toward the wall with the intake off).
  You should see: 4 POLLEN in the robot, stopped in the corner, not touching a wall. If not: write down where it stopped.
- [ ] **3.4.3** Picker **8** `self_garden_refill_ready`, tile C1 (BLUE D6). Picture: [RED](autos/08_self_garden_refill_ready_red.svg), [BLUE](autos/08_self_garden_refill_ready_blue.svg)
  Place: as 3.2.1.
  Route: fires 4 from the start, takes the 4 GARDEN POLLEN, drives back to the shooting spot 5.7 in off the wall and waits there. About 14.8 s.
  POLLEN: takes 4, shoots 4. Tips: 1. End spot: LEAVE only: front edge 5.7 in from the audience wall, right edge 50.0 in from the red wall (a shooting spot).
  You should see: 4 POLLEN in the robot, stopped at the end spot. If not: write down how many and where it stopped.
- [ ] **3.4.4** Picker **5** `self_garden3_no_park`, tile C1 (BLUE D6). Picture: [RED](autos/05_self_garden3_no_park_red.svg), [BLUE](autos/05_self_garden3_no_park_blue.svg)
  Place: as 3.2.1.
  Route: fires 4 from the start (the tip), drives to a spot in front of the GARDEN, drives straight in and takes 3 POLLEN, backs straight out, drives off the wall. About 14.0 s.
  POLLEN: takes 3, shoots 4. Tips: 1. End spot: LEAVE only (no PARK): front edge 14.9 in from the audience wall, right edge 11.1 in from the red wall.
  Watch: in front of and in the GARDEN the robot's side is only 0.1 in from the red wall; a heading error of half a degree presses a corner into it.
  You should see: 3 POLLEN in the robot, no wall scraped. If not: STOP; write down what touched.
- [ ] **3.4.5** Picker **11** `self_rear_bank_park`, tile C1 (BLUE D6). Needs the camera. Picture: [RED](autos/11_self_rear_bank_park_red.svg), [BLUE](autos/11_self_rear_bank_park_blue.svg)
  Place: as 3.2.1.
  Route: fires 4 from the start (the tip), takes the 4 GARDEN POLLEN, backs up the left corridor past the HIVE, drives across above it to the rear cell's shooting spot, waits until the camera has seen the rear cell UP and steady, fires 4 into it, then drives down into the LOADING ZONE and parks. About 25.7 s, the longest TIP 1 PARK route (its HIDE twin, 3.8.5, is 0.6 s longer).
  POLLEN: takes 4, shoots 8 (4 at each cell). Tips: 1; the 4 in the rear cell are banked for the second tip (it needs 8). End spot: as 3.1.1 (LEAVE + PARK).
  Watch: the second volley works only if the first volley tipped the HIVE; if not, the robot skips it and still parks holding 4 (that is correct). Write down the time it parks.
  You should see: the second volley only after `HIVE up side` shows the rear cell `(seen)`, then the park before 30 s. If not: write down the `HIVE up side` line and the time.
  > **STOP: a GARDEN route scrapes a wall or loses its way.** Fix it before the longer routes below.

### 3.5 TIP 2: the partner tips first (a person plays the partner)

The partner shoots our UP cell until it tips. In a test a person does it: drop POLLEN by hand into the cell that is UP at the start (RED: audience side; BLUE: far side) about **10 s** after PLAY, so the tip is done by about 12 s.
The robot must **not** shoot until its camera has seen the other cell come up. These routes need the camera: at INIT they are REFUSED without it.
Common to all: takes 0, shoots 4 into the empty cell that came up (no tip: they are 4 of the 8 the second tip needs), our tips 0; LEAVE + PARK at the audience end of the LOADING ZONE (6.5 in into it, 16 in of the zone left free behind it for the partner).

- [ ] **3.5.1** Picker **13** `partner_b6_shoot_park`, tile B6 (BLUE E1). Picture: [RED](autos/13_partner_b6_shoot_park_red.svg), [BLUE](autos/13_partner_b6_shoot_park_blue.svg)
  Place RED: Front on the rear wall. Left edge on the A6/B6 seam. Facing the rear wall. BLUE: Front on the audience wall. Left edge on the F1/E1 seam. Facing the audience wall.
  Route: backs off the rear wall, slides along the rear wall toward the center line, below the rear FLOWER, moves up beside it to the shooting spot (ready at 3.4 s), waits for the tip, fires 4, backs off the wall, drives into the LOADING ZONE. About 20.6 s.
  Gives up waiting at 19.9 s (a tip as late as 19.4 s still works). End spot: back edge 3.3 in from the red wall, facing the blue wall.
  Watch: the robot stands still while it waits; its left edge passes 0.9 in from the FLOWER. The flywheel spins up on the drive to the shooting spot and while it waits (pre-spin), but no POLLEN leaves before the tip. Write down the time from `the HIVE has tipped` to the first shot (the plan says 1.0 s, `Auto.AIM_AFTER_PRESPIN_SEC`). At the volley the camera turns it about 3 deg: its front corner comes within about 0.1 in of the rear wall (write down if it touches).
  You should see: `waiting for the camera to see the ... cell up and steady`, the volley only after the tip, then the park. If not: STOP; write down the `HIVE up side` line.
- [ ] **3.5.2** The same route (picker **13**) with **nobody tipping** the HIVE.
  You should see: no volley; at 19.9 s a `PROBLEM` line that says it gave up waiting for the HIVE to tip; the robot still leaves and parks (about 23 s). If not: STOP. Do not use TIP 2 routes in a match.
- [ ] **3.5.3** Picker **15** `partner_a6_shoot_park`, tile A6 (BLUE F1). Picture: [RED](autos/15_partner_a6_shoot_park_red.svg), [BLUE](autos/15_partner_a6_shoot_park_blue.svg)
  Place RED: In the A6 corner: left side on the red wall and front on the rear wall. Facing the rear wall. BLUE: In the F1 corner: left side on the blue wall and front on the audience wall. Facing the audience wall.
  Route: drives out of the corner, toward the center line below the rear FLOWER, up into the same shooting spot as 3.5.1 (ready at 3.7 s), waits, fires 4, drives off the wall and into the zone. About 20.5 s.
  Gives up at 19.9 s (latest tip 19.4 s). End spot: front edge 3.4 in from the red wall, facing the red wall.
  You should see: as 3.5.1.
- [ ] **3.5.4** Picker **17** `partner_a4_shoot_park`, tile A4 (BLUE F3). Picture: [RED](autos/17_partner_a4_shoot_park_red.svg), [BLUE](autos/17_partner_a4_shoot_park_blue.svg)
  Place RED: Left side on the red wall. Back edge on the A3/A4 seam. Facing the rear wall. BLUE: Left side on the blue wall. Back edge on the F4/F3 seam. Facing the audience wall.
  Route: front first up the left corridor, toward the center line below the rear FLOWER, up into the shooting spot of 3.5.1 (ready at 4.3 s), waits, fires 4, off the wall, into the zone. About 20.5 s.
  Gives up at 19.9 s (latest tip 19.4 s). End spot: as 3.5.3 (front edge 3.4 in from the red wall).
  You should see: as 3.5.1.
- [ ] **3.5.5** Picker **19** `partner_a2_shoot_park`, tile A2 (BLUE F5). Picture: [RED](autos/19_partner_a2_shoot_park_red.svg), [BLUE](autos/19_partner_a2_shoot_park_blue.svg)
  Place RED: Left side on the red wall. Back edge on the A1/A2 seam. Facing the rear wall. BLUE: Left side on the blue wall. Back edge on the F6/F5 seam. Facing the audience wall.
  Route: slides sideways off the wall first (clear of the red-wall FLOWER), up the corridor, toward the center line along the rear side, up into the shooting spot of 3.5.1 (ready at 6.4 s), waits, fires 4, off the wall, into the zone. About 20.6 s.
  Gives up at 19.9 s (latest tip 19.4 s). End spot: as 3.5.1 (back edge 3.3 in from the red wall).
  You should see: as 3.5.1.
- [ ] **3.5.6** Picker **23** `partner_c1_shoot_park`, tile C1 (BLUE D6). Picture: [RED](autos/23_partner_c1_shoot_park_red.svg), [BLUE](autos/23_partner_c1_shoot_park_blue.svg)
  Place RED: Back on the audience wall. Centered on tile C1. Facing the rear wall. BLUE: Back on the rear wall. Centered on tile D6. Facing the audience wall.
  Route: slides left off the wall to the corridor, up it (no turn), toward the center line, into the spot in line with the cell (ready at 6.6 s), waits, fires 4, off the wall, into the zone. About 20.3 s.
  Gives up at 20.2 s (latest tip 19.7 s). End spot: as 3.5.3.
  You should see: as 3.5.1.
- [ ] **3.5.7** Picker **21** `partner_b1_shoot_park`, tile B1 (BLUE E6). Picture: [RED](autos/21_partner_b1_shoot_park_red.svg), [BLUE](autos/21_partner_b1_shoot_park_blue.svg)
  Place RED: Back on the audience wall. Centered on tile B1. Facing the rear wall. BLUE: Back on the rear wall. Centered on tile E6. Facing the audience wall.
  Careful: the BACK (shooter end) is on the wall, the other way round from the usual front-on-wall placement.
  Route: forward up the left corridor (no turn anywhere), toward the center line along the rear side, up into the shooting spot of 3.5.1 (ready at 5.6 s), waits, fires 4, off the wall, into the zone. About 20.5 s.
  Gives up at 19.9 s (latest tip 19.4 s). End spot: as 3.5.3.
  You should see: as 3.5.1.
- [ ] **3.5.8** Picker **25** `partner_b6_turn_shot_park`, tile B6 (BLUE E1). Picture: [RED](autos/25_partner_b6_turn_shot_park_red.svg), [BLUE](autos/25_partner_b6_turn_shot_park_blue.svg)
  Place: as 3.5.1 (the same start).
  Route: steps about 7 in toward the cell, turning 35 degrees on the way, to the anchor range (39 in from the cell; ready at 0.9 s), waits, fires 4, one straight drive into the zone. About 19.2 s.
  Gives up at 21.2 s (latest tip 20.7 s). End spot: as 3.5.3.
  You should see: as 3.5.1.
- [ ] **3.5.9** Picker **27** `partner_b6_side_shot_park`, tile B6 (BLUE E1). Picture: [RED](autos/27_partner_b6_side_shot_park_red.svg), [BLUE](autos/27_partner_b6_side_shot_park_blue.svg)
  Place: as 3.5.1 (the same start).
  Route: backs off the wall, drives to a spot 10 degrees left of the cell's line while turning 10 degrees (ready at 2.3 s), waits, fires 4, drives straight into the zone. About 19.4 s.
  Gives up at 21.1 s (latest tip 20.6 s). End spot: as 3.5.3.
  Watch: everything is tight: the shooting spot is 2.2 in from the FLOWER plate and 32.3 in from the cell.
  You should see: as 3.5.1, with no touch of the FLOWER. If not: STOP; write down what touched.
  > **STOP: a TIP 2 route shoots before the tip, or never after it.** Do not use TIP 2 routes in a match. Write down the `HIVE up side` line.

### 3.6 FLOWER release (TIP 1 route)

- [ ] **3.6.1** Picker **9** `self_flower_release_park`, tile C1 (BLUE D6). Picture: [RED](autos/09_self_flower_release_park_red.svg), [BLUE](autos/09_self_flower_release_park_blue.svg)
  Place: as 3.2.1.
  Route: fires 4 from the start, slides along the audience wall to the left corridor, then at the red-wall FLOWER: lines up facing the red wall on the audience side of the FLOWER, drives straight in slowly, slides its **right** wheel 3.6 in sideways (toward the LOADING ZONE) into the bottom POLLEN and back, 4 times (it never turns), backs straight out, then drives up wide of the released POLLEN and into the zone. About 19.3 s (the release about 7.5 s).
  POLLEN: takes 0, shoots 4, releases 4 onto the field. Tips: 1. End spot: LEAVE + PARK at the audience end of the zone, front edge 3.4 in from the red wall, facing it, holding 0 POLLEN.
  Watch: each slide knocks one POLLEN out of the FLOWER onto the field, toward the LOADING ZONE; the wheel touches the ball every slide; the robot does not drive over the released POLLEN; the chassis never touches the FLOWER plate; the heading does not drift. Time each slide.
  You should see: 4 POLLEN on the field, the robot parked. If not: STOP; write down how many came out, how far the wheel got, and the `PROBLEM` line.
  The wheel misses the ball: lower `Auto.FLOWER_WHEEL_PRESS_OFFSET_IN` a little (1.8 in now, not under 1.64 in) for a deeper press. A bigger start offset does not help (it only adds slide before the wheel touches the ball).
  A slide that stops with the wheel on the ball counts as pressed (no `PROBLEM`). `a push of the wiggle never reached its pose` = a slide did not even reach the ball (the drive did not move, or something blocked it): check the drive, or try a little more `Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC` (1.5 s).

### 3.7 Partner tip, then the rear FLOWER (TIP 2 route)

- [ ] **3.7.1** Picker **29** `partner_shoot_flower_park`, tile B6 (BLUE E1). Needs the camera and an EARLY tip. Picture: [RED](autos/29_partner_shoot_flower_park_red.svg), [BLUE](autos/29_partner_shoot_flower_park_blue.svg)
  Place: as 3.5.1 (RED: Front on the rear wall. Left edge on the A6/B6 seam. Facing the rear wall. BLUE: Front on the audience wall. Left edge on the F1/E1 seam. Facing the audience wall.)
  Tip: drop POLLEN into the UP cell right after PLAY. Tip it by **12.6 s** (latest tip 12.9 s): the camera needs 0.5 s more to see it steady, and the robot gives up at 13.4 s.
  Route: backs off the wall, slides along the rear wall toward the center line, below the rear FLOWER, to where its left wheel lines up with it (30.1 in from the cell), waits for the tip, steps to the planner's shooting spot and fires 4, releases the 4 FLOWER POLLEN (left-wheel slide, 4 times) from the line-up spot, then drives into the zone. About 20.0 s.
  POLLEN: takes 0, shoots 4 into the empty cell (no tip: 4 of the 8 the second tip needs), releases 4 onto the field. Tips: 0. End spot: as 3.5.1.
  Watch: the time of each part; how many of the 4 land; each slide knocks a POLLEN out; the robot keeps clear of the falling balls after the tip.
  You should see: one volley, the FLOWER release, the park before 30 s. If the tip is late: `PROBLEM` lines for the wait (gave up) and the skipped volley, none for the FLOWER; the robot still releases the FLOWER POLLEN holding its 4 and parks (correct).
  Write down every time.

### 3.8 HIDE twins (each after its PARK twin passed)

A HIDE twin is its PARK twin up to the end; then it drives out of the way instead of parking, so the partner gets the whole LOADING ZONE.
Place the robot as for the PARK twin. Common to all: LEAVE only, no PARK. The End spot is in the corner above the LOADING ZONE (RED: tile A6), 2.5 in off the red wall and the rear wall and 3.8 in above the zone.
Watch: the robot never drives into the LOADING ZONE, and it stops off both walls. (Route 7, the GARDEN-corner twin, is box 3.4.2.)
You should see (every box): `the route is over: holding the last pose`, the robot within about 2 in of the end spot, not touching a wall. If not: STOP; write down the `PROBLEM` line and where it stopped.

- [ ] **3.8.1** Picker **34** `self_leave_hide`, tile C1 (BLUE D6). Picture: [RED](autos/34_self_leave_hide_red.svg), [BLUE](autos/34_self_leave_hide_blue.svg)
  Place: as 3.1.1. Route: as 3.1.1 to the left corridor, then backs straight up the left side (no turn) and slides into the corner, facing the audience wall. About 5.9 s.
  POLLEN: takes 0, shoots 0 (keeps its 4). Tips: 0.
- [ ] **3.8.2** Picker **32** `red_leave_hide`, tile A4 (BLUE F3). Picture: [RED](autos/32_red_leave_hide_red.svg), [BLUE](autos/32_red_leave_hide_blue.svg)
  Place: as 3.1.2. Route: backs straight off the red wall until it is past the zone's edge, straight up beside the zone, then toward the red wall into the corner, still facing it. About 4 s.
  POLLEN: takes 0, shoots 0. Tips: 0.
- [ ] **3.8.3** Picker **4** `self_anchor_shoot_hide`, tile C1 (BLUE D6). Picture: [RED](autos/04_self_anchor_shoot_hide_red.svg), [BLUE](autos/04_self_anchor_shoot_hide_blue.svg)
  Place: as 3.2.1. Route: fires the 4 pre-loads from the start, then as 3.8.1. About 11.9 s.
  POLLEN: takes 0, shoots 4. Tips: 1.
- [ ] **3.8.4** Picker **10** `self_flower_release_hide`, tile C1 (BLUE D6). Picture: [RED](autos/10_self_flower_release_hide_red.svg), [BLUE](autos/10_self_flower_release_hide_blue.svg)
  Place: as 3.2.1. Route: as 3.6.1 to the end of the FLOWER release, then backs straight off the red wall until it is past the zone's edge, up wide of the released POLLEN, beside the zone and into the corner, facing the red wall. About 21 s.
  POLLEN: takes 0, shoots 4, releases 4 onto the field. Tips: 1.
- [ ] **3.8.5** Picker **12** `self_rear_bank_hide`, tile C1 (BLUE D6). Needs the camera. Picture: [RED](autos/12_self_rear_bank_hide_red.svg), [BLUE](autos/12_self_rear_bank_hide_blue.svg)
  Place: as 3.2.1. Route: as 3.4.5 to the second volley, then straight down off the rear wall and one straight leg toward the red wall into the corner, facing the rear wall. About 26.3 s, the longest TIP 1 route.
  POLLEN: takes 4, shoots 8. Tips: 1. If the tip is not seen, the robot skips the second volley and hides after about 21.3 s, holding 4.
- [ ] **3.8.6** Picker **14** `partner_b6_shoot_hide`, tile B6 (BLUE E1). Picture: [RED](autos/14_partner_b6_shoot_hide_red.svg), [BLUE](autos/14_partner_b6_shoot_hide_blue.svg)
  Place: as 3.5.1. Tip: as 3.5. Route: as 3.5.1 to the volley, then off the rear wall and one straight leg toward the red wall into the corner, facing the rear wall. About 20.4 s.
  Gives up at 20.0 s (latest tip 19.5 s). POLLEN: takes 0, shoots 4. Tips: 0.
- [ ] **3.8.7** Picker **16** `partner_a6_shoot_hide`, tile A6 (BLUE F1). Picture: [RED](autos/16_partner_a6_shoot_hide_red.svg), [BLUE](autos/16_partner_a6_shoot_hide_blue.svg)
  Place: as 3.5.3. Route: as 3.5.3 to the volley, then as 3.8.6. About 20.4 s. Gives up at 20.0 s (latest tip 19.5 s).
- [ ] **3.8.8** Picker **18** `partner_a4_shoot_hide`, tile A4 (BLUE F3). Picture: [RED](autos/18_partner_a4_shoot_hide_red.svg), [BLUE](autos/18_partner_a4_shoot_hide_blue.svg)
  Place: as 3.5.4. Route: as 3.5.4 to the volley, then as 3.8.6. About 20.4 s. Gives up at 20.0 s (latest tip 19.5 s).
- [ ] **3.8.9** Picker **20** `partner_a2_shoot_hide`, tile A2 (BLUE F5). Picture: [RED](autos/20_partner_a2_shoot_hide_red.svg), [BLUE](autos/20_partner_a2_shoot_hide_blue.svg)
  Place: as 3.5.5. Route: as 3.5.5 to the volley, then as 3.8.6. About 20.4 s. Gives up at 20.0 s (latest tip 19.5 s).
- [ ] **3.8.10** Picker **22** `partner_b1_shoot_hide`, tile B1 (BLUE E6). Picture: [RED](autos/22_partner_b1_shoot_hide_red.svg), [BLUE](autos/22_partner_b1_shoot_hide_blue.svg)
  Place: as 3.5.7. Route: as 3.5.7 to the volley, then as 3.8.6. About 20.4 s. Gives up at 20.0 s (latest tip 19.5 s).
- [ ] **3.8.11** Picker **24** `partner_c1_shoot_hide`, tile C1 (BLUE D6). Picture: [RED](autos/24_partner_c1_shoot_hide_red.svg), [BLUE](autos/24_partner_c1_shoot_hide_blue.svg)
  Place: as 3.5.6. Route: as 3.5.6 to the volley, then as 3.8.6. About 20.2 s. Gives up at 20.3 s (latest tip 19.8 s).
- [ ] **3.8.12** Picker **26** `partner_b6_turn_shot_hide`, tile B6 (BLUE E1). Picture: [RED](autos/26_partner_b6_turn_shot_hide_red.svg), [BLUE](autos/26_partner_b6_turn_shot_hide_blue.svg)
  Place: as 3.5.1. Route: as 3.5.8 to the volley, then one straight leg toward the red wall into the corner, turning to face the rear wall. About 18.9 s. Gives up at 21.6 s (latest tip 21.1 s).
- [ ] **3.8.13** Picker **28** `partner_b6_side_shot_hide`, tile B6 (BLUE E1). Picture: [RED](autos/28_partner_b6_side_shot_hide_red.svg), [BLUE](autos/28_partner_b6_side_shot_hide_blue.svg)
  Place: as 3.5.1. Route: as 3.5.9 to the volley, then as 3.8.6. About 20.0 s. Gives up at 20.4 s (latest tip 19.9 s).
- [ ] **3.8.14** Picker **30** `partner_shoot_flower_hide`, tile B6 (BLUE E1). Needs the camera and an EARLY tip. Picture: [RED](autos/30_partner_shoot_flower_hide_red.svg), [BLUE](autos/30_partner_shoot_flower_hide_blue.svg)
  Place: as 3.5.1. Tip it by **12.1 s** (latest tip 12.4 s; the robot gives up at 12.9 s). Route: as 3.7.1 to the end of the FLOWER release, then as 3.8.6. About 20.6 s.
  POLLEN: takes 0, shoots 4, releases 4 onto the field. Tips: 0.

### 3.9 PARTNER TEAMS routes (a person plays the partner, who tips first)

Route 35 (M^2) is for TEAM M, route 36 (WATER BEARS) is for COASTSIDE CIRCUITS. Both need the camera. Drop POLLEN into the UP cell after PLAY to play the partner's tip (as 3.5): both assume the tip is done at **8.0 s**. Neither has a HIDE twin.
The partner timelines (what the partner robot does each second) are in [AUTOS.md](AUTOS.md#partner-teams-routes-35-and-36).

- [ ] **3.9.1** Picker **35** `team_m2` (M^2, for TEAM M), tile C6 (BLUE D1). Picture: [RED](autos/35_team_m2_red.svg), [BLUE](autos/35_team_m2_blue.svg)
  Place RED: Front on the rear wall. Right edge on the D6/C6 seam. Facing the rear wall. BLUE: Front on the audience wall. Right edge on the C1/D1 seam. Facing the audience wall.
  The seam is the center line: keep the right edge ON it, never past it. Set it down exactly: the robot fits between the FLOWER bracket and the center line with only 2.3 in to spare.
  Tip: tip it by **8.0 s** (latest tip 8.9 s, so tell Team M **8.6 s** at the latest; the robot gives up at 9.4 s).
  The person playing Team M: drop 4 POLLEN into the rear cell from about 14 s (with our 3 that makes 7: no tip), but no 8th before about 14.6 s (the robot is under the HIVE until then). If you did not tip by 8.6 s, do not tip until about 15.5 s (the robot has given up and drives under the HIVE and past the audience cell until then).
  Route: one short move off the wall to the top of the HIVE lane (turning so the back points at the rear cell), waits, fires **3** into the cell that came up (8.5-12.5 s), drives straight back down the lane under the HIVE (12.5-15.2 s), curves round to the red-wall FLOWER, releases it with the LEFT wheel (POLLEN go toward the GARDEN), slides up the red wall into the HIVE end of the LOADING ZONE (RED: the audience end). About 26.3 s.
  POLLEN: takes 0, shoots 3, releases 4 onto the field, ends holding 1. Tips: 0. End spot: LEAVE + PARK, a small overlap at the HIVE end of the zone, facing the red wall, so most of the zone stays free.
  You should see: the robot clear of the spot in front of the rear FLOWER (Team M's) from about 1 s, the volley before the robot moves away (it stops at 13.4 s at the latest, even with POLLEN left), never more than 3 POLLEN fired, out from under the HIVE by about 14.6 s, the 4 FLOWER POLLEN out toward the GARDEN, the park before 30 s. A quick volley still waits at the top of the lane until 11.7 s. With no tip: `gave up waiting` at 9.4 s, no volley, it holds at the top of the lane until 11.7 s, then under the HIVE about 12.6-13.8 s, the FLOWER release and the park still happen.
  Write down every time: the end of the volley and when the robot is out from under the HIVE matter most (it must be before 15.5 s). Time the drive down the lane: in the robot simulation it takes about 0.8 s longer than the plan.
- [ ] **3.9.2** Picker **36** `team_water_bears` (WATER BEARS, for COASTSIDE CIRCUITS), tile A3 (BLUE F4). Picture: [RED](autos/36_team_water_bears_red.svg), [BLUE](autos/36_team_water_bears_blue.svg)
  Place RED: Front on the red wall. Right edge on the A4/A3 seam. Facing the red wall. BLUE: Front on the blue wall. Right edge on the F3/F4 seam. Facing the blue wall. (RED: just above the red-wall FLOWER.)
  Tip: be done tipping by **8.0 s** (latest tip 15.2 s; the robot gives up at 15.7 s, counted to the end of AUTO). The latest tip only covers the camera: Coastside must still be parked by 11.0 s.
  If a second robot plays Coastside: drive up the HIVE lane about 5-9 s, turn toward the red wall at the top, cross into the LOADING ZONE about 9-11 s and be **parked by 11.0 s** (firm: our robot is in that crossing from 11.3 s) at its audience end (RED), against the red wall, its HIVE-side edge on the zone's line, reaching no more than 18.4 in into the zone.
  Route: releases the red-wall FLOWER first (LEFT wheel, POLLEN toward the GARDEN, until 8.5 s), turns a quarter turn while it drives up the side corridor outside the HIVE, holds with its front 3 in below the HIVE frame until **11.0 s** (a clock time), drives past the parked Coastside to the rear FLOWER, waits, fires **all 4** (13.6-18.6 s), releases the rear FLOWER (POLLEN toward the LOADING ZONE, no turn), slides into the corner end of the zone. About 27.9 s.
  POLLEN: takes 0, shoots 4, releases 8 onto the field. Tips: 0. End spot: LEAVE + PARK at the corner end of the zone, facing the rear wall, 1.2 in above the parked Coastside.
  You should see: the robot never under the HIVE, it leaves the hold at 11.0 s and not sooner, about 5 in to spare past the parked Coastside, both FLOWERs empty, one volley of 4, the park before 30 s. With no tip: `gave up waiting`, no volley, both releases and the park still happen.
  Write down every time, the gap to the parked Coastside at the end, and how far the volley first stepped to another spot (it starts 30.1 in from the aim point, 1.4 in short of the planner's band, so it always steps first). If the robot is late at the rear FLOWER it still shoots all 4 and cuts the second release short: note how much was cut.

## 4. At the end

**Write down (paper, with the date):**

- [ ] Section 2: every Kinetic box, pass or fail, with the numbers it asks for (loop time, dashboard data found, hub volts and firmware, shot counts).
- [ ] Section 3: for every route, pass or fail, the end spot error (in) and the time it stopped (the notes of box 3.0.8). Battery volts at the end ____ .
- [ ] Every `PROBLEM` and `CHECK` line, word for word.
- [ ] For each FLOWER release: how many POLLEN came out, and whether the wheel touched the ball every slide.

**If something fails:** the problem table in [`START_HERE.md`](START_HERE.md#if-something-goes-wrong); a route that is REFUSED or stops: [`AUTOS.md`](AUTOS.md#run-it-on-the-robot). Anything unsafe: press **STOP**, switch the robot off, tell a mentor.
