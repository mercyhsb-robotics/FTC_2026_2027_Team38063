# Autonomous routes

The robot has **12 auto routes**. Pick one on the Driver Station with **"Auto Route Picker"** (Autonomous, group "2 Autonomous").

* Pictures, start tiles, times and points: [`autos/index.html`](autos/index.html) (open it in a browser). The code makes it: never edit it.
* Times are estimates. Compare routes with them, but do not trust them to the second.
* **Test a route with the [checklist](#new-auto-test-checklist) before you use it in a match.**
* **Partner times are tip COMPLETE times:** the partner's tip is done and the cell is up.

**Contents:** [How to pick a route](#how-to-pick-a-route) · [Place the robot](#place-the-robot) · [On the Driver Station](#on-the-driver-station) · [Park side](#park-side) · [The 12 routes](#the-12-routes) · [TEAM ROUTES](#team-routes-routes-7-to-9-and-12) · [Test checklist](#new-auto-test-checklist) · [For programmers](#for-programmers)

## How to pick a route

The set name says **who tips the HIVE first**. In the picker, **LB / RB** change the set and the D-pad picks the route.

| Set | When to pick it | Needs the camera? |
|---|---|---|
| **SELF TIP** (routes 1, 2 and 10) | The partner does not shoot into our HIVE, or you are not sure. Our 4 pre-loads tip it. | Not for the first volley. |
| **PARTNER TIP** (routes 3 to 5 and 11) | The partner tips first. We wait until our camera **sees** the other cell come up. | **Yes** |
| **NO TIP** (route 6) | The shooter is broken. Leave the wall and park. | No |
| **TEAM ROUTES** (routes 7 to 9 and 12) | Only with that team ([TEAM ROUTES](#team-routes-routes-7-to-9-and-12)). | **Yes** (route 12: no) |

Ask these in order:

1. **What does the partner's auto do?** Does it shoot into our HIVE, and when is the tip COMPLETE? That picks the set.
2. **Does the Limelight work?** If not, use route 1, 2, 10, 6 or 12.
3. **Is the partner's tip early enough?** It must be COMPLETE by the route's **tip by** time (table below). A later tip can mean fewer points.
4. **Where does the partner park?** Take the other end ([Park side](#park-side)).
5. **Has the route passed its test box?** Prefer one that has.
6. **Look at both pictures.** BLUE is RED turned half a turn, not a mirror image.

## Place the robot

The `Start <tile>:` line says where the robot goes. Columns A to F count from the red wall, rows 1 to 6 from the audience wall. BLUE turns the tile half a turn (C1 becomes D6, B6 becomes E1).

1. Put the side the screen names **on** the wall, square to it.
2. "Centered on C1" = the middle of the robot over the middle of tile C1. "Left edge on the A6/B6 seam" = that edge over the seam.
3. Left and right are the robot's own: stand behind it and look where it faces.

The robot believes it stands exactly where the screen says. Never start from another place.

## On the Driver Station

Buttons: [`CONTROLS.md`](CONTROLS.md#auto-route-picker). Match steps: [`README.md`](../README.md#choosing-the-auto).

The INIT screen shows alerts first (camera, gyro, Pinpoint, shovel servo, settings), then:

* `>>> READY: place robot, press PLAY`, or `>>> REFUSED:` and a short reason. Under it, `Gyro: OK` once the gyro is zeroed.
* The alliance, the set (for example `Set 1/4: SELF TIP (routes 1-2, 10)`) and the route.
* Where to put the robot, for example `Start C1: Front on audience wall,` then `centered on C1`.
* The time and points. On a route that waits, also `Partner tip COMPLETE by ... s`: **tell the partner this time**.
* The park side, for example `Park: RIGHT (HIVE end); X: LEFT`.

It opens on set 1, route 1, parking RIGHT, or on your last INIT's choice until the robot app restarts.

**Why a route is REFUSED** (the robot stays still after PLAY):

* The route check found an ERROR: pick another route.
* The route waits for a tip and the Limelight is not working (`camera down, route needs it`).
* `>>> REFUSED: NO ODOMETRY, every route`: check the `pinpoint` name and cables, restart the robot app, or use "Manual TeleOp".

**During the run:**

* The screen shows the step, the time left, the POLLEN held, the HIVE state and the pose.
* A step that fails shows a `PROBLEM` line. The route skips it and goes on.
* A route that waits for a tip **never shoots because time passed**. With no tip seen, it skips that volley and still parks.
* Everything stops when AUTO ends (30 s).

Details are in the match log (tag `ActionLog`). "BioBuzzRobot" knows where the robot ended up ([After the auto](../README.md#after-the-auto)).

## Park side

Every route parks at one end of our LOADING ZONE and leaves the other end free. **LEFT** and **RIGHT** are as you see them from behind our alliance wall, on RED and BLUE.

* **RIGHT = the HIVE end** (nearer the HIVE). The picker opens on it.
* **LEFT = the corner end** (in the field corner). Press **X** to switch.
* `LEFT not offered` = that end fails the route check. X does nothing.
* `LEFT: checking` = wait a few seconds after the app starts.
* `Park: ... fixed (partner plan)` = a TEAM ROUTE. X does nothing.

## The 12 routes

Start tiles are RED / BLUE. Times are for the planned park side. **Tip by** = the latest partner tip for the full plan; numbers in brackets are for LEFT park. Points are ours only: LEAVE 3, PARK 5, and 20 for a tip **our** volley makes.

| # | Set | What it does | Start | Use it when | Tip by | Time, points |
|---|---|---|---|---|---|---|
| 1 `self_flower_collect_park` | SELF TIP | Shoot 4 (our tip), collect the side-wall FLOWER, shoot its 4, park. | C1 / D6 | The partner does not touch our HIVE. | none | 22 s, 28 |
| 2 `self_garden_bank_park` | SELF TIP | Shoot 4 (our tip), take the GARDEN, shoot them, park. | C1 / D6 | As 1, but the partner wants our side-wall FLOWER. | none | 21 s, 28 |
| 3 `partner_shoot_flower_park` | PARTNER TIP | Wait, shoot 4, rear FLOWER, shoot its 4 (our tip), park. | B6 / E1 | The partner leaves the rear FLOWER to us. | 9.5 s (9.6) | 27 s, 28 |
| 4 `partner_b6_red_flower_tip_park` | PARTNER TIP | Wait, shoot 4, side-wall FLOWER, shoot its 4 (our tip), park. | B6 / E1 | The partner takes the rear FLOWER and tips very early. | 7.6 s (7.8) | 27 s, 28 |
| 5 `partner_b6_garden_tip_park` | PARTNER TIP | Wait, shoot 4, GARDEN, shoot them (our tip), park. | B6 / E1 | The partner takes both FLOWERs and tips very early. | 7.1 s (7.4) | 27 s, 28 |
| 6 `red_leave_park` | NO TIP | Drive into the LOADING ZONE. Never shoots. | A4 / F3 | The shooter is broken. | none | 1 s, 8 |
| 7 `team_water_bears` | TEAM ROUTES | [WATER BEARS](#route-7-water-bears-with-coastside-circuits) | A3 / F4 | With COASTSIDE CIRCUITS. | 10.6 s | 27 s, 28 |
| 8 `team_m_and_ms` | TEAM ROUTES | [M&Ms](#route-8-mms-with-mercy-mechs): they tip first. | B6 / E1 | With MERCY MECHS. | 9.1 s | 27 s, 28 |
| 9 `team_m2` | TEAM ROUTES | [M^2](#route-9-m2-with-team-m): wait, shoot 2, park. | C6 / D1 | With TEAM M. | 8.8 s | 17 s, 8 |
| 10 `self_garden_side_bank_park` | SELF TIP | Route 2, sweeping the GARDEN row from the side. **Unproven.** | C1 / D6 | Practice field only, to compare with route 2. | none | 22 s, 28 |
| 11 `partner_b6_garden_side_tip_park` | PARTNER TIP | Route 5 with the sweep of route 10. **Unproven.** | B6 / E1 | Practice field only, to compare with route 5. | 6.2 s (6.5) | 27 s, 28 |
| 12 `team_m_and_ms_first` | TEAM ROUTES | [M&Ms FIRST](#route-12-mms-first-with-mercy-mechs): we tip first. | C1 / D6 | With MERCY MECHS. | none | 15 s, 28 |

* **The partner tips late:** routes 3, 4 and 8 decide at the FLOWER collect: the second volley if it still fits, else park holding 4 (8 points). Routes 5 and 11 skip the second volley (8 points).
* **The partner never tips:** no volley at the rear cell. Routes 3, 4, 7, 8 and 9 just park. Routes 5 and 11 shoot their 4 into the cell that was UP at the start, only if the camera sees it still UP.
* **Head referee:** on plan, routes 4, 5, 7 and 11 finish our tip just after 30 s. Ask whether it counts.
* **FLOWER collect:** the robot stops in front of the FLOWER, puts the shovel out, drives in, wiggles, backs out and stows. It comes empty (G407: hold at most 4). If it still holds POLLEN, or time is short, it skips the collect or cuts it short.

## TEAM ROUTES: routes 7 to 9 and 12

One route per partner plan. The park end is **fixed**. Times below are AUTO seconds: AUTO second = 150 - match clock in seconds (2:22 = 8 s). Agree the rules with the partner before the match.

### Route 7 WATER BEARS with COASTSIDE CIRCUITS

Place (RED): front on the red wall, right edge on the A4/A3 seam. BLUE: front on the blue wall, right edge on the F3/F4 seam.

| AUTO s | COASTSIDE | Our robot |
|---|---|---|
| 0 to 4 | shoots its pre-loads | drives up outside the HIVE to beside the rear FLOWER |
| 4 to 8.5 | HIVE tipped by 8 s, drives up the HIVE lane | waits for the rear cell |
| 8.5 to 12.3 | crosses into the zone, **parked by 11 s** | shoots 4 |
| 12.3 to 20.4 | parked | collects the rear FLOWER |
| 20.4 to 25.4 | parked | drives back and shoots 4 (our tip) |
| 25.4 to 27.1 | parked | parks at the corner end |

Coastside must:

* Tip, COMPLETE by 8.0 s (10.6 s at the latest).
* Be **parked by 11.0 s** at the HIVE end, against our alliance wall. Our robot drives past after that.
* Reach no more than **16.4 in** into the zone.

### Route 8 M&Ms with MERCY MECHS

Place (RED): front on the rear wall, left edge on the A6/B6 seam. BLUE: front on the audience wall, left edge on the F1/E1 seam. **Needs MERCY MECHS' OK.**

| AUTO s | MERCY MECHS | Our robot |
|---|---|---|
| 0 to 6.9 | tips from the audience end | drives beside the rear FLOWER and waits (planned tip 6.4 s) |
| 6.9 to 10.5 | | shoots 4 |
| 10.5 to 18.7 | | collects the rear FLOWER |
| 18.7 to 23.7 | parked by 20 s | drives back and shoots 4 (our tip) |
| 23.7 to 26.9 | parked | down the side, parks at the HIVE end |

MERCY MECHS must:

* Tip, COMPLETE by 9.1 s at the latest.
* Keep out of the rear part of our half, more than 18 in out from our alliance wall. Leave the rear cell and rear FLOWER to us.
* **Park by 20.0 s** at the **corner end**: against our alliance wall, no more than 18 in out, its audience-side edge 10.5 in or more above the zone's HIVE-end line.

### Route 9 M^2 with TEAM M

Place (RED): front on the rear wall, right edge **ON** the D6/C6 seam (the center line), **never over it** (G304.A). BLUE: front on the audience wall, right edge on the C1/D1 seam.

| AUTO s | TEAM M | Our robot |
|---|---|---|
| 0 to 8.5 | tips the HIVE by 8 s | settles just off the wall and line, waits |
| 8.5 to 10.7 | drives up our side | shoots **2** |
| 10.7 to 14.5 | in its spot by 14 s | creeps to a hold above the HIVE |
| 14.5 to 17 | shoots into the rear cell | one curve to the HIVE end of the zone, parks holding 2 |

Team M must:

* Tip, COMPLETE by 8.0 s (8.8 s at the latest).
* Be fully in its spot in front of the rear FLOWER by 14.0 s, coming from the side wall's side.
* Not put an 8th POLLEN into the rear cell before about **15.4 s**.

The hold is near the opponent's spill zone: a late opponent tip could drop POLLEN on us.

### Route 12 M&Ms FIRST with MERCY MECHS

Route 8 with the tips flipped. Start as route 1 (C1 / D6). No camera needed.

| AUTO s | MERCY MECHS | Our robot |
|---|---|---|
| 0 to 3.9 | does not fire | shoots 4 (our tip) |
| 3.9 to 13.8 | may fire **from 9.7 s** | drives to the side-wall FLOWER and collects it (tip COMPLETE at 8.7 s) |
| 13.8 to 15.2 | shoots, then parks | parks at the HIVE end, holding 4 |

MERCY MECHS must:

* **Not fire into the rear cell before 9.7 s** (2:20.3). Their timers cannot see our tip.
* Stay in the rear part of our half. **If our first volley does not tip the HIVE**, their drive team stops their auto (G417: never shoot a DOWN cell).
* Park at the zone's corner end: no more than 18 in out from our alliance wall, 10.5 in or more into the zone.

## New-auto test checklist

**VERIFY** = a number from CAD or a guess: measure it. One box per run, safest first, **RED** then BLUE.
In each box: **place**, **run**, **watch**, **write down** the stop time and the distance from the end spot.
Kinetic's **Test Day** page opens this file as a checklist ([`KINETIC.md`](KINETIC.md#checklists-on-the-test-day-page)).

> **STOP** boxes: if the check fails, do **not** do the later boxes it names. Ask a mentor.

### Before every run

- [ ] **A0.1** Battery 12.4 V or more. Active configuration: `robot-config/Competition.xml`.
- [ ] **A0.2** Field reset. RED: audience cell UP with 3 NECTAR. BLUE: rear cell UP with 3 NECTAR. GARDEN and each FLOWER hold 4 POLLEN. The robot holds exactly 4.
- [ ] **A0.3** INIT **"Auto Route Picker"**, gamepad 1 **Menu and A**. Pick the set, route and alliance. `Park` must say `RIGHT (HIVE end)` (LEFT boxes: press **X**). You should see `>>> READY` and no `Camera ...` line.
- [ ] **A0.4** Place the robot as the `Start` line says. One person on **STOP**, everyone else off the field (except the partner player). Film the run.
- [ ] **A0.5** After the run read each volley's **`shooter:`** lines in the match log (`ActionLog`). `gate open` = the feeder may run; any other word says why not. `CHECK camera mount` = do the [camera check](../README.md#camera-check) afterwards.
- [ ] **A0.6** Write down: the last step line, every `PROBLEM` line, the stop time, and the tape distance from the end spot.
- [ ] **A0.7** Once: when AUTO ends the Driver Station has picked "BioBuzzRobot". Do not move the robot; press INIT. You should see `Start: AUTO end pose; RT: next`. If an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen (the order is NONE, AUTO, START PLACE). After PLAY, `Position` is `KNOWN` near where the route ended.

**Playing the partner:** a person drops POLLEN by hand into the cell that is UP at the start (RED: audience side) so the tip is COMPLETE at the box's time, then steps off. Stay out of the robot's path.

### NO TIP

- [ ] **A1** Route **6**, RIGHT. Front on the red wall, centered on A4. Watch: ends inside the LOADING ZONE at its HIVE end, not touching the wall, within about 2 in of the end spot, no `PROBLEM`. About 1 s. Time: ____ s.
- [ ] **A2** Route **6**, **LEFT**, placed as A1. Watch: slides along the wall to the corner end, not touching it. Time: ____ s.
  > **STOP: A1 or A2 fails.** Do not run routes that drive.

### SELF TIP

First: "Shovel Servo Setup" done and "00 Robot Check" step 9 passed.

- [ ] **A3** Route **1**, RIGHT. Front on the audience wall, centered on C1. About 22 s.
  Watch: 4 fired, 3 or 4 land, the HIVE tips (the 4th may fire after the tip: fine). Stops centered facing the red-wall FLOWER; shovel fully out **before** driving in; wedges never over the FLOWER plate or scraping its legs; wiggles, backs out, stows. Second volley only after `HIVE up` shows the rear cell `(seen)`. Parks empty.
  **VERIFY:** shovel angles from "Shovel Servo Setup"; POLLEN in ____ ; how deep it drove ____ in; what ended it (`drive in ended by`) ____ ; closest gap to the plate ____ in. Time: ____ s. Shots high or short: [After a change to the robot](../README.md#after-a-change-to-the-robot).
  > **STOP: no shot scores, or the collect scrapes the FLOWER.** Fix it before other routes that shoot or collect.

### PARTNER TIP: the partner tips first

Drop the POLLEN right after PLAY unless the box says otherwise.

- [ ] **A4** Route **4**, RIGHT. Front on the rear wall, left edge on the A6/B6 seam. Tip COMPLETE by **7.6 s** (switch 8.4 s, gives up 15.1 s).
  Watch: turns toward the cell, waits still, flywheel spins, no POLLEN before the tip. Shoots 4, side-wall FLOWER, back, shoots 4 (it tips), parks before 30 s. About 27 s. `the HIVE has tipped` to first shot ____ s. Time: ____ s.
- [ ] **A5** Route **4**, **nobody tips**. You should see: no volley, at 15.1 s a `PROBLEM` that it gave up, straight to the zone, parks (about 17 s).
  > **STOP: A4 shoots before the tip, or A5 shoots at all.** Do not use PARTNER TIP or TEAM routes.
- [ ] **A6** Route **3**, RIGHT, placed as A4. Tip COMPLETE by **9.5 s** (planned 6.8 s). Watch: no move between the wait and the first shot; 4, rear FLOWER, back, 4 (it tips), park. About 27 s. Time: ____ s.
- [ ] **A7** Route **3**, **late tip** at about **13.5 s**. Watch: first volley; `the late branch (the full plan no longer fits)` at the collect; no second volley; parks holding 4. Time: ____ s.
- [ ] **A7b** Route **3**, tip at about **10.5 s** (just after the switch at 10.3 s). Watch: `the late decision is deferred to the FLOWER collect`. Write down which plan ran (full, short collect or late) ____ . Parks before 30 s. Time: ____ s.
- [ ] **A8** Route **3**, **nobody tips**. You should see: `gave up waiting` at 15.6 s, no volley, the collect skipped, parks (about 20 s).
- [ ] **A8b** Route **5**, RIGHT, placed as A4. Tip COMPLETE by **7.1 s** (switch 7.9 s, gives up 13.8 s).
  Watch: 4, down to the GARDEN, slides onto the side wall, drives in, wiggles, backs off, returns, shoots 4 (it tips), parks. About 27 s. POLLEN in ____ . Which branch ran ____ . Time: ____ s.
- [ ] **A8c** Route **5**, **nobody tips**, placed as A4. Note which cell is UP (audience).
  You should see: gives up at 13.8 s, no GARDEN, drives to C1 without pushing on the audience wall, fires only after the camera sees the start cell still UP, tips it, parks about 25.8 s. Wall gap at C1 ____ in. Time: ____ s.
  Again with the **camera covered** or unplugged: no POLLEN leave, a `PROBLEM` for the shot, parks holding 4. Time: ____ s.
  > **STOP: A8c fires with the camera covered, fires at a DOWN cell, or pushes on the wall.**
- [ ] **A8d** Route **10** (UNPROVEN), RIGHT, after route 2 passed, placed as A3. Watch: left side stays on the audience wall during the sweep, the wedge tips touch the alliance wall both times; then as route 2, but it faces the alliance wall until it is past the HIVE. About 22 s. The log line `GARDEN: against the wall ahead: odometry x reset by` says how far off it was: ____ in. POLLEN in ____ (route 2 the same day ____). POLLEN knocked away ____ . Time: ____ s.
- [ ] **A8e** Route **11** (UNPROVEN), RIGHT, after route 5 and A8d passed, placed as A4. Tip COMPLETE by **6.2 s** (switch 7.0 s, gives up 13.7 s). About 27 s. POLLEN in ____ . Time: ____ s.

### LEFT park (each after its RIGHT box passed)

Press **X** in the picker. Watch: ends at the corner end of the zone, off the wall.

- [ ] **A9** Route **1** LEFT, placed as A3. Time: ____ s.
- [ ] **A10** Route **4** LEFT, early tip: COMPLETE by 7.8 s (switch 8.6 s, gives up 14.6 s). Time: ____ s.
- [ ] **A11** Route **3** LEFT, early tip: COMPLETE by 9.6 s (switch 10.4 s, gives up 15.8 s). Time: ____ s.

### TEAM ROUTES

- [ ] **A12** Route **7**. Front on the red wall, right edge on the A4/A3 seam. Tip COMPLETE at **8.0 s**. A second robot playing Coastside (if you have one) parks by 11.0 s, no more than 16.4 in into the zone.
  Watch: never under the HIVE; turns onto the rear cell, then shoots 4; rear FLOWER; shoots 4 (it tips); parks at the corner end above Coastside. Front gap to the rear wall ____ in, gap to Coastside ____ in, POLLEN in ____ . Time: ____ s (plan 27).
  Once with no tip: gives up at 11.4 s, no volley, straight to the zone, parks (about 14 s).
- [ ] **A13** Route **8**, placed as A4. Tip at about **6 s** (at the latest 9.1 s). MERCY MECHS player parked at the corner end by 20.0 s.
  Watch: waits until the tip is seen; 4, rear FLOWER, 4 (it tips), down the side corridor, parks at the HIVE end. Gap to the parked partner ____ in (plan 3.5 or more). Time: ____ s (plan 27).
  Once with no tip: gives up at 14.3 s, no volley, no collect, parks (about 22 s).
- [ ] **A14** Route **9**. Front on the rear wall, right edge ON the D6/C6 seam, never over it. Tip COMPLETE at **8.0 s**. Team M player in its spot by 14 s.
  Watch: settle move before the volley, no corner touches the wall; only 2 fired, done by 12.1 s; slow creep to the hold, 3 in clear of Team M's spot by 13.5 s; holds until 14.5 s; never under the HIVE or over the center line; parks holding 2.
  Front gap to the rear wall ____ in, volley end ____ s, at the hold ____ s, hold to center line ____ in. Time: ____ s (plan 17).
  Once with no tip: gives up at 9.6 s, no volley, holds until 14.5 s, then parks.
- [ ] **A15** Route **12**, placed as A3. MERCY MECHS player fires nothing into the rear cell before **9.7 s** and parks at the corner end.
  Watch: tips from C1; side-wall FLOWER as in A3; intake off after it; up along the red wall to the HIVE end; parks holding 4. Rear cell up and steady at ____ s (must be before 9.7). Gap to the partner ____ in (plan 4.0). Time: ____ s (plan 15).

**At the end:** write down (with the date) every box's pass or fail, times, end-spot errors, battery volts, every `PROBLEM` and `CHECK` line word for word, POLLEN in per FLOWER, and every VERIFY number.

## For programmers

Code is under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`: routes in `logic/routes/`, the runner and picker in `logic/run/`, pictures in `logic/render/`, the OpMode in `opmodes/auto/AutoRoutePicker.java`.

**Add a route:**

1. Build it with `AutoRoute.builder("my_route")` in `logic/routes/` (copy a similar route). Write it for **RED** only: BLUE is turned half a turn. Poses are the robot's center of rotation, in inches from the audience / red-wall corner (+x toward blue, +y away from the audience), heading in degrees.
2. Add the id to `RouteCatalog.MENU_ORDER` (keep each set together) and a menu name (at most 40 characters) to `RouteMenuNames`.
3. Plan the park for the HIVE end with `ParkPoses`; `RouteCatalog.withParkSide` builds the other end.
4. Run `tools/render-autos.sh --debug` to see validator findings. Every route must pass with 0 ERROR.

The validator (`RouteValidator`) checks the start, walls, HIVE, spill zone, FLOWERs, center line, POLLEN held, the 30 s limit, PARK and LEAVE. ERROR = the picker refuses the route. Timing speeds are in `BioBuzzConstants.Auto`.

**Redraw the pictures** after any route or timing change: `tools/render-autos.sh` (or `tools\render-autos.bat`; needs a JDK). Commit `docs/autos` in the same change (`RouteGalleryTest` fails otherwise). After renaming a route, delete its two old SVGs by hand.
