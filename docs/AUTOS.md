# Autonomous routes as data

An **auto route** is a short list of steps: where the robot starts, where it drives, what it picks up, what it
shoots, where it parks. This framework lets the team write that list as **one data entry**, and then gives back,
without a robot:

* a **picture** of the route on the whole field, for the red alliance and for the blue one;
* an **estimate** of how long it takes (the AUTO period is 30 s), how many POLLEN it handles and how many points it
  can claim;
* a **check** against the game rules (start placement, field walls, the HIVE, FLOWERS, the center line, the
  4 POLLEN limit, the LOADING ZONE) that lists every problem with the step it belongs to.

> **It also drives the robot.** The **Auto Route Picker** (an OpMode in the Driver Station group "2 Autonomous") lists the routes of this
> catalog, lets the drivers pick one and the alliance at INIT, says what is wrong with it, and then the **route runner** drives it with Pedro
> (see "The runner and the picker" below and "Running an auto on the robot" at the end). The three hand-written OpModes (`RedAlliance_B1`,
> `RedAlliance_C1`, `RedAlliance_LeavePark`) still exist, untouched; the first three routes of the catalog describe them faithfully, so
> the picture and the rule check show what each OpMode really does, including its mistakes.
>
> **Not sure which route to use?** Read "The routes, the two families and how to choose one" below. The routes of the picker have a **tier** in their
> title: **Safe**, **Standard** or **Aggressive**; a title that starts with **Advanced** is for experts.

The pictures are in [`docs/autos/index.html`](autos/index.html) (open the file in any browser; it follows your light
or dark setting). They are generated, so never edit them by hand.

## The routes, the two families and how to choose one

A **family** of routes answers one question: **who shoots the first tip of the HIVE?** The HIVE belongs to the whole alliance, so our
partner robot can tip it too. A HIVE cell *tips* when it has taken 8 POLLEN-equivalents, and the first tip brings the other cell up
(the details are in "Who shoots the first tip" and "How a HIVE tips" further down). Every route belongs to exactly one family, and says so
in its data and on its picture (`first tip: SELF` or `PARTNER`).

| Family | What the route assumes | Where it is written | Needs the camera? |
|---|---|---|---|
| **We tip first** (`FirstTip.SELF`) | Our own 4 pre-loads, together with the 3 NECTAR already in the UP cell, tip the HIVE. The route works whatever the partner's auto does, as long as the partner does not shoot into our HIVE first. | Five routes are written in `RouteCatalog.java` itself (the three copies of the old OpModes, `wall_shoot_park` and `garden_cycle`). `SelfTipRoutes.java` holds **9 routes** and is the file where new routes of this family go. | Not for a volley at the cell that is UP from the start (a camera that works but sees no tags only makes the robot wait 1 s, then it shoots as with no camera). Only `self_rear_bank` (a volley at the cell that comes up) needs it. A second volley of a top-up route (`self_garden_topup_*`) fires only if the camera sees the cell still UP; without a camera the robot skips it. |
| **The partner tips first** (`FirstTip.PARTNER`) | The partner's volley tips the HIVE (we agree a time with the partner team; today's guess is 12 s) and the OTHER cell comes up. Our robot waits until its camera has SEEN that cell up and steady, then shoots. | `PartnerTipRoutes.java` holds **9 routes** | **Yes.** Without a working Limelight the route is useless, so the Auto Route Picker is to refuse it at INIT. |

The routes of the catalog today: **23 routes**, 14 in the we-tip-first family and 9 in the partner family (`RouteCatalog.all()`). The numbers are the gallery's at the time of writing, made with the **placeholder timing** of "About the numbers"; open
[`docs/autos/index.html`](autos/index.html) for the current ones. The **tier** is the word the title of a route starts with: **Safe** (easy to set up, no extras), **Standard** (one extra job or a harder start), **Aggressive** (more risk or more time used); **Advanced** is for experts. The five first routes have no tier.

| Route (`id`) | Tier | Family | Starts in | What it does | Time | Our points (ceiling) | Expected points (estimate) | Validator |
|---|---|---|---|---|---|---|---|---|
| `red_b1` | - | we tip first | B1 | A copy of the OpMode `RedAlliance_B1`: turns, shoots the 4 pre-loads, drives up the left side to the LOADING ZONE. | 13.9 s | 28 | 17.5 | 5 ERROR, 2 WARN |
| `red_c1` | - | we tip first | C1 | A copy of `RedAlliance_C1`: shoots, then drives past the HIVE to the LOADING ZONE. | 15.4 s | 28 | 17.5 | 3 ERROR, 2 WARN |
| `red_leave_park` | - | we tip first (it shoots nothing, so it does not care) | A3 | A copy of `RedAlliance_LeavePark`: leaves the wall and parks. | 2.3 s | 8 | 8.0 | 2 ERROR |
| `wall_shoot_park` | - | we tip first | C1 | Shoots the 4 pre-loads (this tips the HIVE), leaves through the left corridor and parks deep in the LOADING ZONE. | 11.6 s | 28 | 17.5 | 1 WARN |
| `garden_cycle` | - | we tip first | B1 | Shoots the 4 pre-loads, sweeps up 3 GARDEN POLLEN and steps off the wall. It does not park. | 13.8 s | 23 | 12.5 | 1 WARN |
| `self_anchor_shoot_park` | Safe | we tip first | C1 | Shoot 4 from the start, drive up the side corridor and park in the LOADING ZONE. | 10.5 s | 28 | 17.5 | 1 WARN |
| `self_shoot_step_off` | Safe | we tip first | C1 | Shoot 4 from the start and step off the wall (stay out of the LOADING ZONE). | 6.9 s | 23 | 12.5 | 1 WARN |
| `self_shoot_only` | Safe | we tip first | C1 | Shoot 4 from the start and do not move (use when you do not trust the drive path; the Pinpoint must still start at INIT, otherwise use the Manual TeleOp). | 5.5 s | 20 | 9.5 | 1 WARN |
| `self_leave_park` | Safe | we tip first (it shoots nothing, so it does not care) | C1 | The shooter-is-broken fallback: no shooting, no camera. Slide along the wall, drive up the side corridor and park in the LOADING ZONE: LEAVE and PARK only. | 5.0 s | 8 | 8.0 | no findings |
| `self_garden_carry_park` | Standard | we tip first | C1 | Shoot 4, take the 4 GARDEN POLLEN and park in the LOADING ZONE with them. | 15.1 s | 28 | 17.5 | 1 WARN |
| `self_garden_refill_ready` | Standard | we tip first | C1 | Shoot 4, take the 4 GARDEN POLLEN and wait 5 in off the wall at the shooting spot. | 12.2 s | 23 | 12.5 | 1 WARN |
| `self_garden_topup_step_off` | Aggressive | we tip first | C1 | Shoot 4, refill at the GARDEN, shoot again only if the HIVE did not tip, step off (no park). | 19.1 s | 23 | 12.5 | 2 WARN |
| `self_garden_topup_park` | Aggressive | we tip first | B1 | Shoot 4, refill at the GARDEN, shoot again only if the HIVE did not tip, then park. | 21.8 s | 28 | 17.5 | 2 WARN |
| `self_rear_bank` | Advanced | we tip first | C1 | Shoot 4, take the GARDEN, drive round the HIVE and shoot 4 into the cell that came up. | 21.5 s | 23 | 12.5 | 1 WARN |
| `partner_rear_shoot_park` | Standard | partner tips first | B6 | Start turned in a corner, wait beside the cell that comes up, shoot 4 into it, park. | 20.5 s | 8 | 8.0 | no findings |
| `partner_safe_rear_wall_b6` | Safe | partner tips first | B6 | Start straight on the wall behind the cell, beside the FLOWER, roll to the cell, wait, shoot 4, park. | 21.1 s | 8 | 8.0 | no findings |
| `partner_safe_red_corner_a6` | Safe | partner tips first | A6 | Start in the corner behind the cell, roll to the cell, wait, shoot 4, park. | 20.9 s | 8 | 8.0 | no findings |
| `partner_standard_red_wall_a4` | Standard | partner tips first | A4 | Start on the side wall just below the LOADING ZONE, go up the corridor, wait, shoot 4, park. | 21.1 s | 8 | 8.0 | no findings |
| `partner_standard_red_wall_a2` | Standard | partner tips first | A2 | Start on the side wall below its FLOWER, go up the corridor, wait, shoot 4, park. | 20.9 s | 8 | 8.0 | no findings |
| `partner_standard_b1_corridor` | Standard | partner tips first | B1 | Start where RedAlliance_B1 does, go up the side corridor, wait, shoot 4, park. | 21.1 s | 8 | 8.0 | no findings |
| `partner_standard_c1_corridor` | Standard | partner tips first | C1 | Start where RedAlliance_C1 does, slide over, go up the side corridor, wait, shoot 4, park. | 20.9 s | 8 | 8.0 | no findings |
| `partner_standard_b1_back_first` | Standard | partner tips first | B1 | Start where RedAlliance_B1 does but turned round, drive straight up the side corridor, wait, shoot 4, park. | 21.1 s | 8 | 8.0 | no findings |
| `partner_aggressive_rear_edge` | Aggressive | partner tips first | B6 | Start as near the cell as the placement margin allows, shoot from beside its axis, park by the shortest way. | 19.7 s | 8 | 8.0 | no findings |

**Our points** counts only what our robot earns: LEAVE 3, PARK 5, and 20 for a tip that **our** volley makes. It is a ceiling: every POLLEN lands. **Expected points** weigh each tip by the chance that enough POLLEN land (0.6 per shot, see "About the numbers"): 8 + 20 x 0.4752 = 17.5 for a route with LEAVE, PARK and the first tip. A tip the partner makes belongs to
the alliance and is never counted here. **ERROR** and **WARN** are explained in "What the validator checks". The first three routes are faithful
copies of the old OpModes and keep their old mistakes on purpose (see "What the validator says about today's autos").

### The runner and the picker

A **route runner** is the program on the robot that reads a checked route and drives it step by step with Pedro. The **Auto Route Picker** is the
screen at INIT where the drivers choose a route and an alliance and are told, before the match, what is wrong (for example "the camera is not
working"). **Both exist now.** The picker is the OpMode `AutoRoutePicker` (Driver Station, group "2 Autonomous"); it lists this same catalog, so a
route you add as data shows up in the picker with no other change. The runner is `autoshoot/run/RouteExecutor` (plain Java, tested against a
simulated robot, HIVE and camera) and `autoshoot/hardware/RouteRunnerHardware` (the part that touches the motors). The last section of this
file, "Running an auto on the robot", says how to use it and what to check first on the robot. **Nobody has run it on the real robot yet.**

What the runner uses, all of it tested without a robot:

* the **checks and the time estimate** (`RouteValidator`, `RouteAnalysis`, `TimingModel`);
* the **FLOWER pick-up script** (`FlowerWiggleSequence`, tested in a closed loop against a simulated heading controller);
* the robot's **camera-only decision** that a tip is real (`TipConfirmation` and `TipWait` in `autoshoot/core`), and the give-up time of every
  wait (`RouteAnalysis.effectiveGiveUpSec`);
* what the picker **says at INIT** when the camera is not working (`TipCameraPolicy`: a partner route is refused, a route with later volleys
  that depend on its own tip gets a warning, a route that needs no tip is fine).

A route that has an ERROR from the checker is **refused**: the robot will not move. So a change to a route changes the picture, the estimate, the check
**and** what the robot does.

### How to choose a route

Go through these questions in order. Each one removes some routes from the list.

1. **What does our partner's auto do?** Ask the partner team before the match.
   * It shoots into our HIVE and can tell you when it will be done: choose from the **partner family**. The picture of a partner route prints the
     *latest* partner tip it still works with, and the **slack** over the time you agreed; a small slack means "only works with a partner that is
     as fast as agreed".
   * It does not touch our HIVE, or you are not sure: choose from the **we-tip-first family**. Those routes do not wait for anybody.
2. **Is the Limelight camera working?** A partner route needs it: with no camera the robot can never see the tip, so it would skip the volley
   and only leave and park. Pick a we-tip-first route instead. Most we-tip-first routes need no camera (the first volley is at the cell that is UP from the start), and a camera that works but sees no tags only delays that volley by 1 s (`AutoShoot.HIVE_UNSEEN_FLIP_SEC`): then the robot shoots the start cell as with no camera; the top-up routes (`self_garden_topup_*`) fire their second volley only if the camera sees the cell still UP, and `self_rear_bank` needs the camera for its second volley.
3. **Can you set the robot up where the route starts?** Each route starts in one tile (see the table) and rule G304 decides which poses are
   legal. "Where to set the robot up (rule G304)" below tells you, with a tape measure, how to place the robot.
4. **Does the validator say 0 ERROR?** An ERROR means the route breaks a rule or cannot work: do not choose it as it stands. A WARN means
   "probably fine, check it on the field". Today `red_b1`, `red_c1` and `red_leave_park` have ERRORs (their start is 0.57 in through the wall,
   for example): fix the numbers in the OpMode first, or take one of the routes with no ERROR (the other 20 of the 23 have none).
5. **Is the time safely under 30 s?** AUTO lasts 30 s. The times are estimates from numbers nobody has measured yet ("About the numbers"), so do
   not trust a route that finishes within a few seconds of the limit.
6. **Which of the routes that are left earns the most of OUR points?** Compare "Our points" in the table or in the footer of the picture. LEAVE and
   PARK are 8 points for any route that gets there; a route that tips the HIVE with our own volley earns 20 more. Never add the partner's tip.
7. **Look at both pictures.** The blue route is the red one turned half a turn about the field center, not a mirror image ("Red and blue"), so
   give the blue picture one look before the match.

With today's catalog that gives, as a suggestion from the data (the team decides):

* the partner does not touch our HIVE, and we want a safe auto with the most points: **`self_anchor_shoot_park`** (Safe, 28 points in about 10.5 s;
  it starts with the front edge on the audience wall in line with the HIVE, the one shot the team has seen work (its range is computed, not taped: START_HERE step 19); its one WARN says the 4th POLLEN
  is probably launched before the feeder can stop, and it is only the spare);
* the same, but the robot must not drive far (or the partner will use the LOADING ZONE): **`self_shoot_step_off`** (Safe, 23 points in about 7 s);
  and **`self_shoot_only`** (Safe, 20 points, the robot never moves) only if you do not trust the drive path (the Pinpoint must still start at INIT; if it does not, every route is refused, so use the Manual TeleOp);
* the shooter is broken (or the flywheel cannot be trusted): **`self_leave_park`** (Safe, 8 points in about 5 s, 0 ERROR and no WARN for both alliances). It never shoots and needs no camera:
  it only leaves and parks (LEAVE 3 + PARK 5), with the same start and drive as `self_anchor_shoot_park`; the drive base and the Pinpoint must still work;
* we also want 4 GARDEN POLLEN in the robot for TELEOP: **`self_garden_carry_park`** (Standard, 28 points in about 15 s);
* we want a second chance at the tip, because only about half of the first volleys tip the HIVE: **`self_garden_topup_step_off`** or
  **`self_garden_topup_park`** (Aggressive, 22 s or less; the second volley fires only if the camera still sees the cell UP);
* the partner tips first, at about the agreed time, and the camera works: choose from the **partner family**, for example
  **`partner_safe_rear_wall_b6`** (Safe) or **`partner_standard_red_wall_a4`** (Standard); the points shown (8) are only LEAVE and PARK, the
  partner's tip is never counted, and each of these routes puts 4 of the 8 POLLEN the second tip needs into the HIVE for TELEOP.

## Add an auto in five steps

1. **Pick a start.** The robot must start touching a field wall, completely inside its own half, not in the LOADING
   ZONE, not touching a FLOWER or the HIVE frame (rule G304). A pose is the robot's **center of rotation**, and that is not
   the middle of its 17.80 x 17.62 in outline: the front edge is 9.77 in ahead of it, the back edge 8.03 in behind it. So a
   robot facing the audience wall at tile B1 or C1 with its **front edge on the wall** has its center 9.77 in from the
   wall: `start(35.0, 9.77, -90)`. (Facing away from the wall, back edge on it: 8.03 in; sideways: 8.81 in.) Tile B1 or C1 is only the
   usual choice: rule G304 has no start lines and no required heading, and a better place (a start in a shooting pose, or turned in a corner)
   can save a second or two. Run `tools/start-shortcuts.sh` to see which, and read "Where to set the robot up" below; the validator also
   tells you if your start would fail by an inch or three degrees (`StartRobustness`).
2. **Add one entry** to the file of its family (see "Who shoots the first tip" below):
   `SelfTipRoutes.java` if your own 4 pre-loads tip the HIVE, `PartnerTipRoutes.java` if the alliance partner tips it.
   Both are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autoshoot/routes/`, and each has a `routes()`
   method with a list to add to. (`RouteCatalog.java` only gathers the lists; the three conversions of the old
   OpModes and the two demonstration routes are written in it.) Write the route for the **RED** alliance only (see
   "Red and blue" below). Copy this and change it:

   ```java
   routes.add(AutoRoute.builder("my_route")                 // id: letters, digits, _ and - only; never changes
           .title("C1: shoot 4, then park")                  // what people read
           .description("Fires the 4 pre-loads, then drives up the left corridor into the LOADING ZONE.")
           .startTile("C1")                                  // must match the tile of the start pose
           .start(58.0, 9.77, -90)                           // x, y in inches (front edge on the wall), heading in degrees
           .shootUp(4)                                       // 4 POLLEN at the UP cell, pose chosen by the solver
           .driveReverseTangent(30.0, 45.0).via(30.0, 12.6)  // a curve: shooter first, bends toward (30, 12.6)
           .driveReverseTangent(30.0, 100.0).label("corridor")
           .driveLinear(12.0, 108.0, 0.0)                    // turns evenly to face +x while sliding in
           .park(12.0, 108.0, 0.0)                           // the final pose, partly inside the LOADING ZONE
           .build());
   ```

3. **Draw it.** Run `tools/render-autos.sh` (Git Bash, macOS, Linux) or `tools\render-autos.bat` (Windows). It
   needs only a JDK (8 or newer), takes a few seconds, and prints one line per route:

   ```
   route                 time  points  POLLEN  1st tip  validator
   my_route             12.3s       8      -3  SELF     no findings
   ```

   The `1st tip` column is who the route assumes shoots the first tip (`SELF` or `PARTNER`).
4. **Read the page.** Open `docs/autos/index.html`, find your route, look at both diagrams and read the findings.
   An **ERROR** means the route breaks a rule or cannot work (fix it). A **WARN** means "probably fine, check it on
   the field". Change the entry, run the script again, repeat.
5. **Commit** the catalog entry *and* the regenerated `docs/autos` files together. Then run the unit tests
   (`./gradlew :TeamCode:testDebugUnitTest`): one of them fails if the committed pictures do not show every route
   of the catalog.

## Red and blue

Everything is **written once, for RED**. The BLUE version is the same route turned **half a turn about the field
center**: `(x, y, heading)` becomes `(141.348 - x, 141.348 - y, heading + 180)`. It is *not* a mirror image, because the
field is rotationally symmetric. So a blue robot starts at the top of the picture, and the red HIVE's audience cell
becomes the blue HIVE's rear cell. Use `route.forAlliance(Alliance.BLUE)` to get the blue route; the diagrams and the
validator do it for you.

**Field frame** (the Pedro frame, the **wall-corner frame** of the official field CAD): inches, origin at the **inner**
corner where the audience wall meets the red wall (the face of the walls, which is what a robot touches), **+x toward
blue**, **+y away from the audience**. Heading 0 is +x and angles grow counter-clockwise. The field is **141.348 in**
across between the walls (the manual says "approximately 144 in", but its own CAD is 2.65 in smaller), so the center,
and the point the blue half turn is about, is (70.674, 70.674). The tiles are laid with a **23.5 in** pitch, not 24:
columns A-F run along x, rows 1-6 along y, A1 is the corner, and the seams between tiles are at 23.674, 47.174,
70.674, 94.174 and 117.674 in (the two outer tiles run to the walls and are 23.674 in wide), so B1 is x 23.674-47.174,
y 0-23.674. `core/TileGrid` turns a position into its tile name. A start that is "wall-referenced" (the robot touches a
wall) does not move with this frame; a number measured from the field center, a tile seam or a FLOWER does.

**The robot** has its intake at the **FRONT** and its shooter at the **BACK**, so a robot shooting at the HIVE
stands with its back toward it. The ball leaves 5.38 in behind the robot's center of rotation
(`BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN`, measured 2026-11-13; the rear edge is farther back, 8.03 in).

**Where the outline is.** The pose of a route step (and everything Pedro and the odometry report) is the robot's **center
of rotation**: the point it spins about. The 17.80 x 17.62 in outline (every wheel included) is **not centered on it**,
because the intake sticks out in front of the front axle. The outline reaches **9.77 in in front of** that point, **8.03 in
behind** it and **8.81 in to the left and to the right** (`Robot.FRONT_EXTENT_IN`, `REAR_EXTENT_IN`, `LEFT_EXTENT_IN`,
`RIGHT_EXTENT_IN`: the rear, left and right ones were measured on 2026-11-13; the front one is still VERIFY). Everything that checks a pose uses them, so:

* with its **front edge on a wall** the robot's pose is **9.77 in** from the wall; with its **back** on the wall, **8.03 in**;
  with a **side** on the wall, **8.81 in**;
* the farthest corner is a front corner, **13.16 in** from the pose (`hypot(9.77, 8.81)`), so a robot spinning on the spot
  needs a pose at least 13.16 in from every wall;
* the picture draws the outline at its true place around the pose and marks the pose itself with a small ringed dot.

The intake is **two small wheels that lie flat** (their discs are parallel to the floor, like coins on a table) at the
two front corners, one on each side of the center line. In front of the chassis frame there is nothing else, so the
robot is drawn and checked as **three shapes** (`Footprint`, built from `RobotShape`): the whole **perimeter** (every wheel
included: used for walls, the HIVE, the start rule and the center line), the **chassis** (the body without the part where
only the wheels stick out in front, `Robot.INTAKE_REACH_IN`, so its front edge is 7.07 in ahead of the pose) and the
**two wheel discs** (2.8 in across, 6.1 in either side of the center line, `Robot.INTAKE_WHEEL_OFFSET_IN`). The reason
for the split is the FLOWER (see "Taking POLLEN from a FLOWER").

## The steps you can write

Every step is a method of the builder. The first step must be `start(...)`, and there is only one.

| Step | Builder call | What it means |
|---|---|---|
| **START** | `start(x, y, headingDeg)` | Where the robot is placed. Checked against rule G304. |
| **DRIVE** | `driveTangent(x, y)` | Follow a path to (x, y) with the **front** along the direction of travel. |
| | `driveReverseTangent(x, y)` | Same, but **backwards, shooter first** (heading is ignored, as in Pedro). |
| | `driveLinear(x, y, headingDeg)` | Turn evenly from the heading the leg starts with to the given one. |
| | `driveConstant(x, y, headingDeg)` | Turn first, then keep that heading all the way (strafing if needed). |
| | `driveFacing(x, y, px, py)` / `driveBackFacing(...)` | Keep the front / the back pointed at the point (px, py). |
| **INTAKE** | `intakeFloor(...)`, `intakeGarden(...)` | Take POLLEN: `(targetX, targetY, robotX, robotY, robotHeadingDeg, count)`. |
| | `intakeFlower(targetX, targetY, count)` | Empty a FLOWER by **wiggling one flat wheel into its bottom POLLEN** (see "Taking POLLEN from a FLOWER"). Give only the FLOWER's center and the count: where the robot stands, how far it turns, how many times and **which wheel** do the work are worked out for you (the cheaper wheel for the legs before and after). The robot goes to its line-up pose by a straight, checked move, so put a DRIVE before it if that straight line would hit something. |
| | `intakeFlower(targetX, targetY, IntakeWheel.LEFT, count)` | The same, forcing the wheel: `LEFT` or `RIGHT` (the robot's own sides), or `AUTO` (the default of the form above). |
| **SHOOT** | `shootUp(count)` | Fire at the cell that is UP; the solver picks the pose (the picture shows a nominal one). |
| | `shootUp(x, y, headingDeg, count)` | Same, from an explicit pose. |
| | `shootSide(Side.AUDIENCE, count)` | Fire at a fixed cell (a promise that it is UP at that moment). |
| **WAIT** | `waitSeconds(s)` | Do nothing for a while. |
| **WAIT_FOR_TIP** | `waitForTip(giveUpSec)` | Stand still until the camera has SEEN the HIVE tip; give up at the route time `giveUpSec`. For partner routes only (see "Who shoots the first tip"). |
| **PARK** | `park(x, y, headingDeg)` | The final pose, partly inside the own LOADING ZONE (5 points). |

Modifiers apply to the step added **just before** them:

| Modifier | Applies to | Effect |
|---|---|---|
| `.via(x, y)` | DRIVE | Adds a Bezier control point: the path bends toward it but does **not** pass through it. |
| `.speed(0.5)` | DRIVE | Drive at this fraction of the cruise speed. |
| `.label("corridor")` | DRIVE | Names the leg in the picture. |
| `.wallContact()` | DRIVE | A note that the leg touches the field wall on purpose (sweeping the GARDEN POLLEN). It gives **no** extra room: the robot may touch a wall but never push into it. |
| `.allowUnderHive()` | DRIVE | The leg may drive **under the HIVE**, along the lane between its two foot bars (see "Driving under the HIVE"). Off by default. |
| `.retreat(8.0)` | FLOWER INTAKE | How far the robot backs straight out after the last cycle of the wiggle (default 6 in; shorter is a WARN). |
| `.launchSeconds(5.0)` | SHOOT | The step takes exactly this long (instead of the estimate). |
| `.note("why")` | any | Free text for people; shown on the page. |

One more call sets the **assumption of the whole route** and goes right after `AutoRoute.builder("id")`:
`.partnerTipsFirst()` says "the alliance partner shoots the first tip". Without it the route assumes our own pre-loads
are the first tip: the 3rd of the 4 tips the HIVE (3 staged NECTAR + 3 POLLEN) and the 4th is the spare.

Two rules of thumb that the validator enforces:

* **A move is a DRIVE.** If an INTAKE, SHOOT or PARK has a pose far from where the previous step left the robot,
  the validator warns: add a `drive...` before it so the path is planned and checked.
* **Scoring.** A route claims LEAVE (3 points) when it ends with the whole robot off every wall, PARK (5) when it ends
  partly in the own LOADING ZONE, and a HIVE TIP (20) for every tip its OWN volleys cause. **LEAVE is judged at the end
  of AUTO and is lost by touching ANY wall then, also the wall inside the LOADING ZONE** (FIRST's Q&A QA21): a robot that
  parks there touching the wall keeps its PARK but not its LEAVE, so a route that wants both ends in the zone standing
  `Auto.LEAVE_WALL_MARGIN_IN` (1.5 in) or more off the wall (the zone is 11.573 in deep, a 17.80 in long robot standing 1.5 in off its
  wall still reaches 10.1 in into it). A POLLEN squeezed between the robot and the wall does not count as the robot touching
  it (QA47), so only the robot's outline is looked at. The 3 NECTAR that sit in the UP cell at the start help: **3 POLLEN**
  tip the first HIVE (3 NECTAR + 3 POLLEN tip it, 3 NECTAR + 2 POLLEN do not: FIRST's calibration), so a volley of 4 tips it
  with 1 spare (the camera stops the feeder only about 0.85 s after the tip, so that spare is probably spent, see "How a HIVE tips"). The HIVE flips after a tip and the cell that comes
  up holds no NECTAR, so the next tip at the other cell needs 8 POLLEN (two volleys of 4, plan 9). See "How a HIVE tips"
  below. The partner's assumed tip (20 points for the alliance) is shown next to the route's points but is **never
  counted** in them: it is an assumption, not something our robot does.

## What the validator checks

| Check | Rule | ERROR when | WARN when |
|---|---|---|---|
| Start | G304 | outside the field (a start whose real outline pokes through a wall: the finding says how far the pose is from the wall and where the robot's edge that faces it lies), outside the own half, not touching a wall, in the LOADING ZONE, touching a FLOWER or the HIVE. This is `StartRules`, the one piece of code that also decides which starts the search for a better start may use (see "Where to set the robot up") | standing over the end of a FLOWER's wall bracket (it is 0.36 in longer than the plate) |
| Field walls | 9.2, G412 | any part of the robot overlaps a wall by more than 0.1 in (rounding noise) at any moment: at the start, along every leg, while turning in place (the front corners sweep out to 13.16 in from the center of rotation), at an INTAKE, at the PARK pose and at the end. Touching is fine; no step, `wallContact` or not, may push in | |
| HIVE | G417, G409 | the robot footprint comes within 3 in of the HIVE frame footprint (the two foot bars and the box between them, 49.466 x 38.944 in). By default the gaps under and inside the frame count as solid. A DRIVE that says `allowUnderHive()` is checked against the **exact solid** instead (the foot bars and the leg stubs, with 3 in to spare on both sides): it may drive along the lane, but never across a foot bar or into a leg. A DOWN cell hangs out past the frame by up to 5.66 in, but only 35.5 in up or higher, so it is not an obstacle | a DRIVE under the HIVE while the HIVE could still tip (G409/G417, next section) |
| FLOWERS | G304.D, G415 | any part of the robot comes within 0.5 in of a FLOWER plate (4.871 x 5.95 in, its field-side edge 5.033 in from the wall; the 6.67 in long wall bracket above it counts too, see below). The only exception is the **one flat wheel** of a FLOWER INTAKE, during its wiggle (next row): the chassis, the other wheel and every other step stay out | |
| FLOWER wiggle | 9.7, G415 | at ANY pose of the straight approach, **the turn on the spot** or the retreat: the chassis comes within 0.5 in of the plate; the working wheel goes nearer the wall than the POLLEN's center line (the **press stop line**); the other wheel enters the plate; anything leaves the field. The wheel cannot REACH the POLLEN once the chassis has been stood far enough out to clear the plate through the swing (the finding says how many inches of wheel are missing). With the wheel left to `AUTO`: neither wheel is legal | the retreat is shorter than 6 in |
| Center line | G402 | the robot center crosses into the opponent half | the body ends over the line |
| POLLEN | G407 | more than 4 held (a volley that tips launches its spare before the camera can stop the feeder, so 4 pre-loads at the UP cell leave 0 and a GARDEN intake of 3 fits; with a feeder that stops in time they would leave 1 and it still fits; the intake never takes a 4th), firing more than held, taking from the other alliance's GARDEN or FLOWER | a source that is empty or that does not exist; a floor intake before anything was shot |
| Time | G401 | the estimate is over 30 s | within 2 s of the limit |
| End pose | 10.5.4, QA21 | the route ends inside the HIVE frame | the route ends in the LOADING ZONE touching (or within 1.5 in of) a wall: PARK counts, LEAVE is lost (QA21) |
| SHOOT | G417 | | pose off the 30-39.5 in standoff band, back more than 15 degrees off the cell, wrong side of the HIVE, or the target cell is DOWN at that moment |
| HIVE tips | G417 | in a partner route, a SHOOT at the cell that comes up with the partner's tip that has no WAIT_FOR_TIP before it, or whose wait gives up before the tip is confirmed (the assumed tip plus the 0.5 s settle time) | a volley still firing when the partner tips that cell; a TIMED volley (`launchSeconds`, an old OpMode) that goes on firing after the tip (QA12 allows adding to a moving HIVE, G417 does not like it) |
| Tip spare | QA46 | | a tip that puts in exactly the minimum (3 POLLEN into the staged cell, 8 into an empty one): a field that needs one more would not tip; plan 4 and 9 |
| Spill | G409 | the robot footprint is inside the spill zone of the cell that tipped, from the tip until the camera has confirmed it (0.5 s) plus 3 s | |
| First-tip assumption | design rule | | a WAIT_FOR_TIP in a route that shoots the first tip itself; a wait that gives up before the assumed tip is confirmed, or later than the rest of the route can afford; our own volley tipping before the partner's assumed time; less than 3 s of slack (see below); a route that would lose its LEAVE or PARK if the tip never comes (see "No camera, no shot") |
| PARK | 10.5.4 | the pose is not even partly in the LOADING ZONE | it overlaps by less than 3 in |

Every finding names its step number (the same number as in the picture) and quotes the numbers: how far through the
wall, where the footprint first enters the keep-out, how far the shot is from the cell.

**Nothing can slip between two samples.** A computer cannot test every one of the infinitely many poses of a leg, so
the validator tests the robot every 1 in along the path and every 5 degrees of turning. The farthest corner of the robot is
13.16 in from its center of rotation, so between two samples a corner can still move up to 1 + 13.16 x 5 degrees (in
radians) = 2.15 in, and a thin post could stand in the strip it sweeps. So the validator measures how far the robot is from
each obstacle (a plain distance) and grows every obstacle by half of that 2.15 in: if neither of two neighbouring
samples reaches the grown obstacle, nothing between them can touch the real one. Wherever it cannot prove the gap is
clear it cuts the gap in half and looks again, down to 1/1000 in. The result is the same as sampling infinitely
densely; the proof is the comment at the top of `routes/Sweep.java` and `SweepTest` tries to break it. The first and
the last pose of every leg are always tested, and so is the last pose of a turn in place.

## Where to set the robot up (rule G304)

**The rule in plain words.** Before AUTO a person sets the robot on the field, and rule G304 says where. The parts of it that depend on
*where* the robot is: **A** the whole robot is inside the field (touching a wall is fine, hanging over it is not) and on its own half (red:
columns A, B, C; blue: D, E, F); **B** it is not attached to the HIVE or any other field element; **C** it **touches** a perimeter wall;
**D** it does not touch a FLOWER; **E** it is not in the LOADING ZONE. (**F** the robot fits an 18 in cube, **G** it touches exactly 4 pre-load POLLEN
and **H** it stands still are about the robot, not the place: `ConstantsCheck` checks the 18 in cube once.) There are **no start lines, no required
heading and no required distance from the HIVE**: Figure 11-1 of the manual shows robots turned 30 to 35 degrees in a corner. So **the start is a free
parameter of every route**, and a good choice removes a whole leg of driving.

**One rule, one piece of code.** `StartRules` is rule G304 written once, from the robot's real outline (not centered on its pose point, see
`RobotShape`). The route validator's start check, the search for a better start, the picture of the legal places and the `ConstantsCheck` test of the
TeleOp default start (`Controls.DEFAULT_START_*` must be a legal start) all call it, so they cannot disagree. A robot standing over the end of a
FLOWER's wall bracket (0.36 in longer than the plate) is a WARN for the validator, and the search never proposes it.

**Every legal start.** `StartPoseSearch.legalStarts(alliance)` lists them: along each of the three own walls (the own side wall, the audience wall and the
rear wall) a place every `Auto.START_SEARCH_STEP_IN` (0.25 in), for every heading on a grid of `Auto.START_SEARCH_HEADING_STEP_DEG` (5 degrees), with the
robot **pushed against the wall exactly** (its outline touches the wall and never overlaps it). That is about 37 thousand starts for red. A robot facing the
audience wall front-first has its pose point 9.77 in from the wall, facing away 8.03 in, sideways 8.81 in and turned 45 degrees about 13 in, so the list is
worked out from the real outline, not from "half the robot". The blue list is the half turn of the red one. `legalIntervals(alliance, heading)` says the
same thing as **stretches of wall** (from where to where along each wall the robot may stand, for one heading): the route diagrams tint them (below).

**The placement margin.** A person sets the robot down by hand, so it is never exactly where the route says. `StartRobustness` moves a route's start
by `Auto.START_PLACEMENT_MARGIN_IN` (1 in) along the wall and `START_PLACEMENT_MARGIN_DEG` (3 degrees) of heading, in every combination (up to 26 moves; a start against a wall has 8, because the wall takes away the move toward it), pushes the
robot back against the wall again (a hand cannot push a robot into a wall, and a robot 1 in off the wall is not a legal start), and runs the validator on each.
Every ERROR that appears only because of the move is a finding: **the route is placed too close to the edge of what is legal**. The report also says how
much the time estimate moves (the spread). A turn of 3 degrees swings the robot's front corner sideways by 0.5 in, so the margin is bigger than it sounds.
`StartRobustnessTest` runs it on every route of the catalog and lists what it finds today: only `red_c1` (its start is 0.57 in through the wall, so the
first move clips the wall a little deeper). `partner_rear_shoot_park` used to be on that list: it started straight on the rear wall at x = 61.5, which leaves only
0.27 in between the robot and the center line, so a hand that was 1 in off put the robot into the other half (G304.A) and 5 of the 8 placements failed. It now starts
at the turned corner start of the table below, which passes all 8. The report for `red_c1` is left as it is: that route is a copy of an old OpMode.

**The best start for a route.** `StartPoseSearch.bestStart(template, standardStarts)` takes a route with its start left open (`RouteTemplate`: "this is the
rest of the route, and this is how it changes with the start": a robot that starts where it would shoot from shoots without a move first), tries every legal start
that keeps the margin, orders the routes by the time the `TimingModel` estimates, and returns the first whose route the full validator accepts with no ERROR *and*
that passes the placement check. It also says how many seconds that saves against the **standard start** (tiles B1 and C1, front on the audience wall). Among starts that
are equally fast it prefers the one that is easier to place (a robot straight at a wall before a turned one). The validator, the search and the diagrams share
one rule and one simulation, so a start the search proposes is never one the validator rejects.

**What it found** (`tools/start-shortcuts.sh`, which prints this table for six families of routes; the times are the plan's estimates with placeholder drive
and shooter numbers, so read the order and the sizes, not the decimals):

| Route | Standard start | Best start (with the 1 in + 3 degree margin) | Saves |
|---|---|---|---|
| Shoot 4, left corridor, park | C1 front on the wall: 10.8 s (B1: 12.1 s) | **turned 40 degrees, a front corner on the audience wall 35.8 in from the red wall**: 10.2 s | 0.6 s |
| Shoot 4, take 3 GARDEN POLLEN, step off | C1: 12.5 s (B1: 13.8 s) | a start turned 35 degrees, 36.9 in from the red wall: 12.0 s | 0.5 s |
| Shoot 4, take 3 from the red-wall FLOWER, park (a robot whose wheels reach) | C1: 17.6 s (B1: 18.8 s) | the first start above: 17.0 s | 0.6 s |
| Partner tips first: wait, shoot 4 at the rear cell, park | a straight start on the rear wall (x = 61.5): 21.1 s, **fails the margin** | **turned 35 degrees, a corner on the rear wall 37.9 in from the red wall**: 20.5 s (the catalog's `partner_rear_shoot_park` starts here and steps about 2 in toward the cell to be inside the 30-39.5 in band: 20.5 s) | 0.6 s |
| Partner tips first, then take 3 from the rear FLOWER and leave (wheels that reach) | 27.9 s, fails the margin | the same kind of start: 27.7 s | 0.2 s |
| Leave and park only | B1: 2.9 s (C1's straight line crosses the HIVE) | **a back corner on the red wall above the LOADING ZONE, turned 25 degrees**, 123.7 in from the audience wall: 1.2 s | 1.7 s |

What this says about the shortcuts one might expect:

* **Start in a shooting pose** (front on the audience wall, in line with the HIVE): confirmed, and it is what C1 already is. At x = 58 the ball leaves 39.0 in
  from the aim point (the anchor spot where the team saw the shot work; the range is computed, not taped: see docs/START_HERE.md, step 19), inside the 30 to 39.5 in band, so the 4 pre-loads are fired with no drive: no move
  to a pose is in the plan. The search finds something slightly better: **start turned about 40 degrees with the back toward the cell** and a front corner on the
  wall, standing about 23 in nearer the corridor to the LOADING ZONE. It saves about 0.6 s over C1 for every family that goes down the left side, and the robot is still a
  shooting pose (the back points within about 15 degrees of the aim point). This is the "start rotated" shortcut of Figure 11-1.
* **The rear-wall equivalent** (front on the rear wall, in line with the rear cell, for a route where the partner tips first): the in-line start does exist, but
  **the gap between the rear-wall FLOWER (its plate ends at x = 50.26, its bracket at 50.6) and the center line (x = 70.67) is only 20.4 in wide (20.1 in counting the bracket),
  and a 17.80 in robot needs 3 in of margin on top (1 in either way, plus 0.5 in either way for a 3 degree turn)**. No place there keeps the full margin. With 70% of it (0.7 in and 2.1 degrees) the
  robot can stand at x = 60.75, front on the rear wall: 36.4 in from the aim point, 21.1 s (a straight start at x = 61.5 is only 0.27 in from the center line and fails). The best
  start with the full margin is again the turned one, left of the FLOWER (turned 35 degrees, 37.9 in from the red wall), 0.6 s faster than the straight one, and it is the
  start the catalog's `partner_rear_shoot_park` uses.
* **Start beside the first pick-up**: the first action cannot be a pick-up, because the robot holds 4 pre-loads and may control at most 4 (G407), so a start beside
  the red-wall FLOWER only wins if it is also a shooting pose, and it is not (it is about 60 in from the nearest one). In the search it never beats the audience-wall
  start. On the rear wall the turned start left of the rear FLOWER is both a shooting pose for the rear cell and close to that FLOWER: it saves 0.2 s for the route
  that takes 3 POLLEN there.
* **Start next to the LOADING ZONE**: for a route that only leaves and parks it saves about 1.7 s: the robot starts above the zone and drives 20 in. (The zone itself is
  forbidden for a start, G304.E, and the robot must end 1.5 in off every wall to keep its LEAVE, QA21.)

Only the partner route uses one of these starts so far (the turned one on the rear wall); the others are not authored into the catalog yet: the table is the evidence, and a route author picks the start. Each is a plain `start(x, y, heading)` call.

**The words for a student.** `StartPlacement.placementText(route)` turns a start into instructions to follow with a tape measure to the robot's **edges**, never to
the pose point (an invisible point inside the robot):

```
Front on the audience wall. Right edge 51.4 in from the red wall. Facing the audience wall.
Front-left corner on the audience wall, 35.8 in from the red wall. Turned 40 degrees clockwise (seen from above, as in the diagram) from facing the audience wall.
```

**Left and right are the robot's own**, as you see them standing behind the robot looking where it faces (a robot facing the audience wall has its right side toward the
red wall). A straight robot (within `Auto.PLACEMENT_ALIGNED_TOLERANCE_DEG` of straight at a wall) is placed by the side that is on the wall and the distance of its nearest
edge from the own side wall (from the audience wall for a start on a side wall); a robot in a corner is placed by the two walls alone; a turned robot is placed by the
corner that touches each wall and the angle, clockwise or counter-clockwise as seen from above (as in the diagrams, audience wall at the bottom). A test follows the words
for every straight start of the grid and checks they give the start back. The gallery shows these words for every route and both alliances (the rows "Place the robot, RED" and "Place the robot, BLUE"), and the Auto Route Picker will too.

**The picture.** `RouteSvgRenderer.render(route, alliance, issues, timing, true)` tints the legal stretches of the own walls for the heading the route starts with (a thin
strip along each wall; the gaps are the FLOWERS and their brackets, the LOADING ZONE, the corners the robot does not fit in and the center line) and draws the start
footprint on top. The gallery in `docs/autos` draws them on every diagram (`Auto.RENDER_GALLERY_SHOWS_START_BANDS` is `true`); it is a committed copy of what the code draws, and a test fails when the
two differ, so after changing the flag run `tools/render-autos.sh` and commit `docs/autos` in the same change.

**The numbers** (all in `BioBuzzConstants.Auto`, TUNE): `START_SEARCH_STEP_IN` 0.25 in and `START_SEARCH_HEADING_STEP_DEG` 5 degrees (the grid; the heading step should
divide 90), `START_PLACEMENT_MARGIN_IN` 1 in and `START_PLACEMENT_MARGIN_DEG` 3 degrees, `START_SEARCH_MAX_VALIDATIONS` 3000 (how many starts the search checks with the full
validator before it gives up: a route that can never fit in 30 s has no best start, and the search says why), `START_SEARCH_TIE_SEC`, `PLACEMENT_ALIGNED_TOLERANCE_DEG`, and
`RENDER_START_BAND_*` for the drawing.

## Driving under the HIVE (the lane)

Below the robot's height (about 15 in with the Limelight on top, `Robot.HEIGHT_IN`; the figures in this section were worked out for a 12.13 in tall robot) the HIVE is **only its frame**: two **foot bars** on the floor (1.98 in
wide, 38.9 in long, 2.15 in tall: too tall to drive over, the chassis has 0.94 in of ground clearance) and four **legs**
that lean inward as they climb, so that below the robot's height each leg is only a short slanted **stub** at the end of a bar. The
cells themselves are 30.65 in up or higher, and the crossbar 41 in. So between the feet the floor is **open**: a lane a
robot of about 12 in can drive along, north-south, **under** the cells. In the wall-corner frame, for a 12.13 in tall
robot (the lane is narrower for the 15 in robot, and the default is solid, so no catalog route uses it):

```
  x 45.9   47.9                      50.6        90.7                    93.4   95.4
     | bar |   ------ lane ------    |  stubs     |     lane at the stubs    | bar |
     +-----+   45.5 in wide between the bars                 40.1 in wide where the leg stubs narrow it
```

The official CAD gives these numbers and a second derivation reproduced them to 0.02 in (a 29 in tall robot would have a
30.9 in lane). `core/HiveSolid` builds the exact shape from them (`HiveSolidTest` checks it against the CAD).

**Why it is NOT the default.** It saves a trip of about **20 in** (below), but G409 says a robot may not catch what a tipped
HIVE releases and G417 forbids launching into a cell that is tipping, and a robot under a HIVE that is tipping is exactly
where nobody wants to be: the cells swing through 60 degrees over its head. So by default the whole footprint is solid and
every route goes **around** it.

**How to allow it.** Put `.allowUnderHive()` after the DRIVE that goes through the lane:

```java
.driveConstant(64.0, 38.0, -90).label("to the lane")
.driveConstant(64.0, 105.0, -90).label("the lane").allowUnderHive()   // x = 64: 6.7 in left of the center line
```

* The leg is checked against the foot bars and leg stubs with `Auto.HIVE_LANE_MARGIN_IN` (3.0 in) to spare on **both**
  sides. For a robot facing -90 or +90 (side edges 8.81 in from the center) the center must stay between x = 62.7 and 78.7 in;
  G402 keeps the center of a RED robot on its own half (x up to 70.674), so the lane is **8.0 in wide for the center of a red
  robot**, x 62.7 to 70.7 (blue: the half turn of it). A leg across a foot bar, or too close to a stub, is still a HIVE ERROR,
  and its message says how wide the lane is.
* The flag changes only that leg's HIVE check. Walls, FLOWERS, the center line and the end-pose rule apply as always, and
  a route may never **end** or **start** under the HIVE.
* **The WARN.** The checker WARNs (rule `UNDER_HIVE`, G409/G417) when the robot is over the HIVE frame while the HIVE could
  still tip. The HIVE is known to be at rest only after the camera has confirmed a tip fully (a `waitForTip` ends exactly
  then) and until the next volley of ours goes into it; so put a `waitForTip` before the lane leg with no SHOOT between them.
  A tip assumed during the move is named in the WARN.
* **The TeleOp planner** has the same option, `AutoShoot.ALLOW_UNDER_HIVE` (false by default, TUNE). With it on, the planner
  treats only the exact foot bars and leg stubs as obstacles and falls back to the way around when the lane route cannot be
  driven safely, so the flag can never make a trip impossible. The planner does not know whether the camera has confirmed the
  HIVE at rest, which is the reason it is off.

**The shorter loop, in numbers** (placeholder speeds; both printed by tests):

| Trip | Through the lane | Around the frame | Saved |
|---|---|---|---|
| A route author's legs, from the audience start (58, 9.77) to a pose beyond the HIVE (58, 125) (`HiveLaneTest`) | 116.7 in, 4.9 s | 139.4 in (the left corridor at x = 30), 5.4 s | 22.7 in, 0.5 s |
| The TeleOp planner, from the C1 start to the shooting pose in front of the red REAR cell (`PlannerLaneTest`) | 115.8 in | 148.5 in | 32.7 in |

That is the loop of a partner route (the robot must get from the audience side to the cell that comes up on the rear side
after the partner's tip): about 0.5 s at the placeholder cruise speed of 48 in/s, which is less than a tenth of the 6 s a 3-POLLEN
FLOWER pick-up is estimated to take. Worth having if the HIVE is known to be at rest; not worth a foul. Day one: measure the real
lane with a tape before the first run (`docs/START_HERE.md`, "Measure later").

## Taking POLLEN from a FLOWER (the wiggle)

The bottom POLLEN of a FLOWER sits in the hole of a ring that is about 0.4 in tall (0.354 in in the official CAD, about
0.43 in in the manual). The hole is 3.04 in wide in the CAD and 2.79 in in the manual: nobody has measured a real one, so
every decision about how much room the ball has uses the **smaller** figure (a decision that works with 2.79 in also works
with 3.04 in). To get the ball out, something has to roll it **up and over the edge of that ring** (the "lip"). Our two flat
wheels are 12.2 in apart, so they cannot pinch a 2.8 in ball. **ONE wheel does it, with a small oscillation, a "wiggle"**:
the spinning wheel and the push of the whole robot together roll the ball out, then the robot turns back so the next ball
can drop down into the hole. In order:

1. **Approach.** The robot lines up **facing the wall** and drives **straight in, slowly** (30 % speed, 6 in) standing
   **off center**, so that one flat wheel ends up **beside** the bottom POLLEN, not on it: the middle of the wheel is
   3.8 in from the middle of the ball along the wall (`Auto.FLOWER_WHEEL_START_OFFSET_IN`: the two radii plus 1.0 in of air),
   with the ball between the wheel and the robot's center line (`Auto.FLOWER_WHEEL_BALL_INBOARD`).
2. **Push.** It **turns on the spot** about its pose point (the point it spins about) **toward the ball**. The wheel is about
   10.4 in from that point, so a turn of a few degrees swings it sideways, and a little forward, into the ball, until the
   middle of the wheel is 1.8 in from the middle of the ball (`Auto.FLOWER_WHEEL_PRESS_OFFSET_IN`: it overlaps the ball by
   1.0 in). It holds there for 0.25 s with the wheel spinning (`FLOWER_WIGGLE_PUSH_HOLD_SEC`).
3. **Release.** It turns **back the same angle, never past straight**, and holds for 0.4 s so the next POLLEN can drop
   (`FLOWER_WIGGLE_RELEASE_HOLD_SEC`).
4. **Repeat** once per POLLEN wanted (`FLOWER_WIGGLE_CYCLES_PER_POLLEN`, at most `FLOWER_WIGGLE_MAX_CYCLES`), then **back
   straight out** 6 in.

Top view of what the working wheel does (the wall at the bottom, the robot facing it, wheels that stick out 4 in so that the
wiggle works; distances from the wall in inches). `(L)` is the middle of the LEFT flat wheel, `( o )` the bottom POLLEN, 2.8 in
wide with its middle 2.634 in from the wall. Not to scale:

```
 5.4 in                                  (L)    start of the wiggle: the wheel is 3.8 in to the side of the ball's middle,
                                          :                         the robot faces the wall, the chassis is 0.5 in off the plate
                                          :
                                          : the robot turns about its pose point (10.4 in from the wheel),
                                          :  17 degrees toward the ball: the wheel sweeps sideways and a little forward
 4.0 in                  (L)  . . . . . .'     end of the push: 1.8 in from the ball's middle, 1.0 in into the ball
                       ( o )                   the ball rolls out over the lip toward the robot (toward the top of the page)
 2.6 in
 ======================== wall ==========================================================================
```

You write only `intakeFlower(2.634, 47.281, 4)` (the center of the FLOWER on the red wall and the count). **Everything else is
derived from the constants**, so nobody computes it by hand:

* **The turn angle.** The middle of the wheel is the **lever arm** from the pose point, `hypot(how far ahead of it the wheel
  is, how far to the side)` = hypot(8.37 in, 6.1 in) = **10.36 in**, so while the robot turns in place the wheel travels
  on a circle of that radius. The turn is where that circle first gets within the press offset of the ball: the meeting
  point of two circles, solved exactly (`FlowerWiggle`). It always carries the wheel **toward** the ball: clockwise for the
  left wheel, counter-clockwise for the right one. It never exceeds `Auto.FLOWER_WIGGLE_MAX_TURN_DEG` (20 degrees).
* **The standoff (how far from the wall the robot stands).** A turning rectangle's corner moves toward the wall: when the robot turns,
  the corner of its body nearest the plate **swings toward it**. So the robot has to stand **farther out** than a straight
  press would need. The program finds the smallest distance for which the chassis keeps `Auto.FLOWER_CHASSIS_CLEARANCE_IN`
  (0.5 in) off the plate at **every pose of the swing**, the working wheel never goes nearer the wall than the POLLEN's center
  line (2.634 in, the **press stop line**), and nothing goes through the wall. With wheels that stick out 4 in that is 13.8 in
  from the wall to the pose point; the line-up pose is 6 in farther out (19.8 in). It uses the **same rules the validator uses**
  (`PressRules`), so the validator accepts what it derives.
* **Whether the wheel can still reach the ball.** Standing farther out costs reach. **With the numbers of the goBILDA drawing
  (wheels that stick out 2.7 in) the wheel falls 0.77 in short**: the validator says so as an ERROR, with the missing inches:
  *"the flat wheels would have to stick out 3.5 in in front of the chassis, 0.8 in more than they do"*. What helps is longer wheels,
  or a smaller `Auto.FLOWER_CHASSIS_CLEARANCE_IN`, or a smaller `Auto.FLOWER_WHEEL_START_OFFSET_IN` (a smaller swing): **measure the
  real robot** ("Measure later" in docs/START_HERE.md) before believing this ERROR, it follows from placeholder numbers. (If the wheel would
  have to turn more than 20 degrees, no length of wheel helps and the finding says so.)
* **Which wheel.** `intakeFlower(x, y, count)` leaves the wheel to `IntakeWheel.AUTO`; `LEFT` or `RIGHT` forces it. The program
  plans the whole pick-up for each wheel and **keeps only the legal ones** (the wheel reaches, nothing breaks a rule on the
  move in, the approach, the swing or the retreat, nor the HIVE or the center line). Among those it takes the **cheapest**:
  *the move from where the robot is to the line-up pose + the pick-up itself + the move from the retreat pose to the first
  pose of the next step* (one step ahead is looked at). A tie goes to the wheel with more room, then to the LEFT one. One shared
  function (`WheelChoice.choose`) decides, and the validator, the diagram, the timing and the robot's runner all use its answer.
  The gallery says why: *"chosen automatically: 0.1 s shorter than the LEFT wheel"*.
* **The time.** `approach + cycles x (turn + push hold + turn back + release hold) + retreat`: with the placeholder numbers
  3 POLLEN take about 6.1 s (2 x 1.0 s of slow driving, 3 x 1.35 s of wiggle). The gallery text reads *"FLOWER pick-up: 3 POLLEN
  in about 6.1 s with the RIGHT wheel"*.

What the validator holds you to (the numbers are `BioBuzzConstants`, the ones in the table below are marked **ADD** because
nobody has measured them on the robot yet):

* **The chassis never comes within 0.5 in of a plate**, at any pose of the approach, the swing or the retreat, and **only the one
  working wheel may be over the plate**, never nearer the wall than the POLLEN's center line. Every pose of the turn is swept
  with the real footprint, not only the two ends.
* **The wheels must be long enough** (above): ERROR, with the missing inches. With the wheel left to AUTO the ERROR comes only
  when **neither** wheel is legal.
* **Mind the wall bracket.** The FLOWER is held to the wall by a black bracket that sticks out 1.67 in from the wall at 11.44
  to 11.84 in above the floor. That is inside the robot's 15 in height (`Robot.HEIGHT_IN`), so any part of the robot that is taller than 11.44 in
  and within 1.67 in of the wall can touch it. The bracket is 6.67 in long, 0.36 in longer than the plate at each end: the
  0.5 in keep-out margin around the plate covers that for driving, and a start that stands clear of the plate but over the
  end of the bracket gets a WARN (G304.D).
* **Straight, slow in and out.** The approach is square to the wall and the retreat is straight: they are **derived**, so they
  hold by construction (`Auto.FLOWER_APPROACH_LENGTH_IN`, `Auto.FLOWER_APPROACH_SPEED_FRACTION`, `Auto.FLOWER_RETREAT_LENGTH_IN`; a
  retreat shorter than 6 in is a WARN). The line-up pose is reached by a planned, checked straight move.
* **Walls and the HIVE still count in every one of these moves.** Nothing of the robot goes into a wall, and the
  body keeps out of the HIVE keep-out, during the wiggle as everywhere else.

**On the robot.** `FlowerWiggleSequence` is the script the route runner follows once the robot stands at the start pose: the
follower HOLDS the pose point and only the **target heading** alternates between "straight at the wall" and "turned toward
the ball". A turn ends when the heading is within `Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG`, the holds are timers, the POLLEN
count comes from the cycles done (never above 4, rule G407: the intake stops at 4), and it **fails closed**: if a turn does not get
there within `Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC` it turns back, backs out and skips the rest of that pick-up. It is tested in a
closed loop against a simulated heading controller (`FlowerWiggleSequenceTest`), also with an overshooting one and with a stuck one.

**What that test does not see.** It simulates the heading only: the pose point is held at exactly the start pose, so a follower that lets the
pose point slide while the robot turns (a mecanum robot turning 17 degrees may) is not noticed, and the straight approach and retreat are
not simulated (the validator checks them as straight legs). The margin is thin at the pushed pose: with wheels that reach 3.5 in the chassis is
0.6 in from the bare plate and touches it after 0.66 in of slide toward the wall, or 4.5 degrees more turn; with wheels that reach 4.0 in it
is 1.1 in, 1.2 in and 8 degrees. And with the minimum standoff the wheel stands exactly on the stop line, so any slide toward the wall breaks
it. The script reads only the heading by design (the follower holds the position, the runner only alternates the target heading); a runner
that also reads the pose and gives up when the pose point leaves a small circle would close the gap, but the runner does not do that yet (it is not built). So "Measure later" in docs/START_HERE.md asks to watch the pose during one wiggle, and `Auto.FLOWER_CHASSIS_CLEARANCE_IN` is the knob.

In the diagram a FLOWER INTAKE draws the robot where the wiggle **starts** (the working wheel has a green ring), a faint
second outline where the push **ends**, a **curved arrow** for the sweep of the wheel, a small label such as `wiggle x4`, a short
solid arrow for the straight approach and a dotted arrow for the retreat.

## How a HIVE tips

**FIRST's own calibration, not the manual.** The game manual never says how much it takes to tip a HIVE, but FIRST's field
documents do (the Event Field Setup Guide section 12.3, the Field Acceptance Checklist 2.3 to 2.6 and the Field Mitigation
Guide): every cell of every field is calibrated so that

* an **empty cell tips with the 8th POLLEN** (7 do not), and
* a cell holding the **3 staged NECTAR tips with the 3rd POLLEN** (3 NECTAR + 2 POLLEN do not).

To plan with those two facts the code counts a POLLEN as 1 and a NECTAR as **5/3 POLLEN** (`Auto.NECTAR_POLLEN_EQUIVALENT_NUMERATOR`
and `_DENOMINATOR`, VERIFY), and a cell tips when what it holds adds up to **8 POLLEN-equivalents**
(`Auto.TIP_POLLEN_EQUIVALENT_THRESHOLD`, VERIFY). A fraction like 5/3 is not exact as a decimal, so `TipModel` multiplies by 3 and
works in thirds of a POLLEN with whole numbers only:

```
NECTAR x 5  +  POLLEN x 3  >=  8 x 3 = 24
```

| The cell holds | In thirds | Tips? | FIRST's table |
|---|---|---|---|
| 3 NECTAR + 2 POLLEN | 15 + 6 = 21 | no | 3 NECTAR + 2 POLLEN must not tip |
| 3 NECTAR + 3 POLLEN | 15 + 9 = 24 | **yes** | the 3rd POLLEN must tip it |
| 7 POLLEN | 21 | no | 7 must not tip an empty cell |
| 8 POLLEN | 24 | **yes** | the 8th must tip it |
| 5 NECTAR | 25 | yes | (not official; the team's rule of thumb) |
| 4 NECTAR | 20 | no | (not official) |

Any NECTAR weight from 5/3 up to (not including) 2 POLLEN agrees with the official table; 5/3 is the lightest, and it also
gives the team's "5 NECTAR tip, 4 do not". Weigh your own balls ("Measure later" in docs/START_HERE.md). `ConstantsCheck` refuses constants that do
not reproduce the table, and `TipModelTest` pins all six cases. (The first version of this planner used `NECTAR / 5 + POLLEN / 8 >= 1`, which
said that 3 NECTAR + 3 POLLEN do **not** tip and wanted 4 POLLEN for the first tip: that was wrong.)

* **The first tip needs 3 POLLEN.** The UP cell holds 3 NECTAR when the match starts (Fig 10-2), so the 3rd POLLEN tips it. The
  robot starts with 4 pre-loads, so **a route that fires its 4 pre-loads at the UP cell tips it with 1 spare**. The spare covers a field that
  needs one more POLLEN. It is **probably not a POLLEN you keep**: the volley stops only when the camera has seen the cell's tags change and the
  feeder has paused (G417), which takes about 0.85 s after the tipping POLLEN lands, and the 4th POLLEN is fed 1.0 s after the 3rd (see "The camera
  stops a volley late" below). A volley written for exactly 3 POLLEN has no spare and gets a WARN (below).
* **Every later tip needs 8 POLLEN.** After a tip the OTHER cell is the UP one, and Fig 10-2 shows NECTAR only in the cell that is
  UP at the start, so the new UP cell is **empty**: it needs 8 POLLEN, two volleys of 4, and the robot can hold only 4 POLLEN at a
  time (G407), so it has to fetch more in between. A second volley of 4 at the SAME side as the first does not tip anything: that
  cell has just tipped DOWN.
* **Plan one POLLEN more (the spare).** A real field drifts: FIRST's own Q&A QA46 tells of a HIVE that needed 9 POLLEN instead of 8
  after 8 to 10 matches. So a route plans `Auto.TIP_PLANNING_MARGIN_POLLEN` (1, TUNE) POLLEN more than the minimum, **4 for the first
  tip and 9 for a later one**, and the validator WARNs for a tip that puts in exactly the minimum. The gallery says how many POLLEN a
  route has to spare ("1 POLLEN to spare, so a field that needs 1 more still tips" or "NO spare"), and the analysis reports it
  (`StepInfo.tipNeeded`, `tipSpare`, `RouteAnalysis.minimumTipSpare()`). 4 + 4 into an empty cell is exactly 8: no spare. 4 + 3 + 2 puts in 9.
* **A timed volley cannot stop.** A volley with `launchSeconds(...)` (an old OpMode feeds for a fixed time) cannot stop when the camera
  sees the tip, so the POLLEN still to be fired after the tip go into a cell that is already tipping down. FIRST's Q&A QA12 says elements
  may be added to a HIVE that is moving, but G417 allows launching only into an upward-facing CELL, so the validator WARNs. A volley
  without `launchSeconds` is gated by the camera and stops a moment after the tip (the next bullet).
* **The camera stops a volley late.** The model used to say that a camera-gated volley "stops exactly at the tip" and keeps its spare. Nothing
  supports zero delay. The tipping POLLEN is in the air for about 0.5 s (`Auto.BALL_FLIGHT_SEC`, VERIFY: from the 68.5 degree launch at the 39.0 in anchor
  shot); the tip begins when it LANDS. The camera still reads the cell as UP until the cell has swung about half way down (0.6 s of the 1.2 s
  swing the team's own simulation assumes; nobody has measured it), the feeder pauses only after the tags have been gone for
  `AutoShoot.VISION_LOSS_PAUSE_SEC` (0.15 s), and the camera frame adds about 0.1 s: **`Auto.TIP_STOP_LATENCY_SEC` = 0.85 s (ADD: measure it)**.
  The next POLLEN of a volley leaves `Auto.TIME_PER_SHOT_SEC` = 1.0 s after the last (0.30 s divided by the feeder power 0.3). So the j-th POLLEN after the tipping one is launched into the
  cell, while it swings down, if `j x 1.0 < 0.5 + 0.85`: **the spare is spent** (`TipModel.launchedBeforeTheFeederStops`, `StepInfo.firedAfterTip`
  = 1). The plan counts it as fired (the robot holds 0 after the standard first volley, not 1), the volley lasts one more feed, and the validator WARNs
  (rule G417, QA12: elements added to a moving HIVE still count, but a launch at a rocking HIVE can spoil the tip). The feeder stops in time only if the
  latency is under 1.0 - 0.5 = 0.5 s. Two ways out: fire exactly the POLLEN that tip (no spare), or measure the real swing on day one and set the
  constant. The tip itself is timed from the LANDING, so the spill window and the wait for the camera's confirmation start 0.5 s later than they used to.
  The closed-loop test `AutoShootSequenceTest.theSpareBallIsLaunchedIntoTheSwingingCellUnlessTheHiveSwingsFast` runs the real controller against a
  ball flight and a swing: with the 1.2 s swing the 4th ball goes into the swinging cell, with a swing of 0.2 s it stays.
* **Our tips and the partner's tip.** `RouteAnalysis.tips()` and the points count only the tips OUR volleys cause. Our volleys and
  the partner's assumed tip are tracked separately, so a plan can never claim the partner's 20 points as its own. **A HIVE belongs to
  the alliance and a TIP is defined only by what the HIVE does** (the cells swap and the damper touches the frame; no rule counts
  launches per robot), so the partner's launches count for our HIVE and the partner-tips-first assumption is legal. The planner counts only OUR
  POLLEN toward our own tips: a partner that also launches into the same cell would only make ours easier.
* **AUTO scores only three things:** LEAVE 3, PARK 5 and a HIVE TIP 20 (Table 10-2). Everything else (the POLLEN left in a cell,
  the GARDEN, the FLOWERS) is end-of-match, so our pick-ups from a GARDEN or a FLOWER in AUTO are only for feeding POLLEN into a second tip.
* **Where the spill falls (G409).** When a HIVE tips, the cell that was UP turns down and everything in it (the 3
  NECTAR and the POLLEN launched into it) falls out of its opening onto the floor on that side of the HIVE. For the
  red HIVE the audience cell covers x 47.4 to 68.5 in and y 50.6 to 69.1 in (the CAD hull of the whole cell) and opens toward the audience wall. **The
  balls do not land under the cell.** Its mouth, about 17 in out from the pivot line (y 70.7) and 32 in up, throws them outward, and by the project's
  own kinematics (field report, hive_tags section e) the first floor contact is **31 to 35 in out** from the pivot line (37 in at the fastest
  speed), perhaps farther because the cell is still swinging. G409
  says a robot may not catch or deflect what a tipped HIVE releases, so for `Auto.TIP_SPILL_CLEAR_SEC` (3 s) after
  the camera has confirmed every tip the robot footprint must stay out of that cell's **spill zone**: the cell's width plus
  `Auto.TIP_SPILL_MARGIN_IN` (6 in) on each side, from 4.4 in past the pivot line out to `Auto.TIP_SPILL_REACH_IN` (40 in: the landing
  band plus a ball radius and a margin), for the red audience cell x 41.4 to 74.5 in and y 30.7 to 75.1 in. The other side of the HIVE is
  clear: that is where a robot waiting for the partner stands. On the real robot the rule is "stay out until the camera has confirmed the
  tip, plus those 3 s" (`TipConfirmation.spillClearAtSec()`); the checker's time-based version (the tip, the 0.5 s settle time, the 3 s) is for planning only.
  **The shooter fires out of the robot's BACK**, so its rear edge is what faces the landing band. The standard shooting pose is outside the zone on
  purpose (the rear edge is about 48 in out at the nominal 34 in standoff, 53 in at the anchor shot, 45 in at the closest legal
  standoff, 30 in): a zone that reached 48 in would call every standard shot "standing in the spill". The swing of the cell is not modelled, so
  day one looks (see "Measure later" in docs/START_HERE.md) and `Auto.TIP_SPILL_REACH_IN` is the knob. So after a tip a route must not drive diagonally toward the HIVE: slide
  along the wall at the height of the shooting pose first (the demonstration routes do), or wait the 3.5 s out.
* **G402 (AUTO sides).** The foul is disrupting the other alliance (controlling their elements or touching their robot on
  their side); merely crossing the center line is risky, not itself a foul. The validator keeps the stricter rule (the robot
  center stays on the own side), which is a safe choice.

## Who shoots the first tip

The HIVE belongs to the alliance, so our partner robot can tip it too. A route is written under one of two
assumptions, and the picture and the gallery print it for every route (`first tip: ...`) so the drive team can pick
the auto that matches what the partner's auto does.

| Assumption | Builder | What it means |
|---|---|---|
| **We shoot the first tip** (`FirstTip.SELF`, the default) | nothing | The 3rd of our 4 pre-loads, with the 3 staged NECTAR, is the first tip: ONE volley, and the 4th pre-load is the spare. Written in `SelfTipRoutes.java`. |
| **Partner tips first** (`FirstTip.PARTNER`) | `.partnerTipsFirst()` | The partner's volley is the first tip. The HIVE tips by itself at `Auto.PARTNER_FIRST_TIP_DONE_SEC` (12 s, VERIFY: agree the real time with the partner team) and the OTHER cell comes up, with no NECTAR in it. Our robot goes to that side. Written in `PartnerTipRoutes.java`. |

For the red alliance the UP cell at the start is on the audience side, so a partner tip brings the REAR cell up (for
blue it is the other way round). A partner route is therefore best started in the rear half of the field, close to
that cell. Our own volleys into the new cell need 8 POLLEN for the next tip (plan 9: two volleys of 4 and a spare, with a trip
to a FLOWER in between, because the robot holds only 4). The partner's launches count for our HIVE (it belongs to the alliance),
so this assumption is legal; the 20 points are the alliance's and are never counted in ours.

**The camera decides, never the clock.** Partner teams tip at different times, so the robot never shoots because
"12 seconds have passed". The step that makes it wait is `waitForTip(giveUpSec)`:

* The robot stands still until its camera has **seen** the cell UP and steady (the AprilTags on the bottom of the
  HIVE in view). Only then does it go on to the volley after the wait. "Fully tipped" means all of: the target cell's cluster is
  in view, the analyzer reads it as UP with a full geometry (range and bearing), the tracker believes it **from the camera** (the
  driver's toggle and the "tags never seen, assume the other side" flip do not count in AUTO: `HiveTracker.cameraConfirmed()`),
  and the cluster has been seen without a break for the **settle time** `Vision.HIVE_STABLE_SEEN_SEC` (0.5 s), so a HIVE that is
  still rocking is not shot at (a TIP is complete only when the damper touches the frame). That is `core/TipConfirmation`, and
  `core/TipWait` adds the deadline below. The plan includes the settle time: a wait ends 0.5 s AFTER the tip.
* `giveUpSec` is a **time on the route clock** (seconds since AUTO started), not a length of time and not a guess of
  the tip time. When the clock reaches it and the tip has not been confirmed, the robot skips the volleys that need the
  tip and carries on with the safe steps (LEAVE, PARK). So `waitForTip(22.0)` means "stop waiting at 22 s". The robot's real
  deadline is the smaller of that and the latest time the rest of the route allows (`RouteAnalysis.effectiveGiveUpSec`); a time can
  only END the wait, never allow a shot, and a tip confirmed after the deadline does not count.
* **No camera, no shot:** if the camera is missing, does not deliver frames, is stale or runs the wrong pipeline, nothing can be
  confirmed and the robot does not shoot any volley that depends on a tip: it waits until the deadline, skips it and carries on. At
  INIT the Auto Route Picker says so (`TipCameraPolicy`): a partner route is **refused** when the Limelight is not working, with the
  reason in plain words; a route whose later volleys depend on its own tip gets a warning.
* The checker insists on it: a SHOOT at the cell that comes up with the partner's tip **must** have a
  `waitForTip` before it, even if the SHOOT would start after the assumed 12 s, and the wait must last until the tip is confirmed.
* The same camera rule covers OUR OWN tips: the volley at the cell that came up with our own earlier tip waits at its pose until the
  camera has seen that cell steady (`StepInfo.confirmWaitSec`), and is skipped with no camera.

**How late may the partner be? (slack).** The route estimate still has to guess when the partner tips (12 s), to
count time and points. For every partner route the analysis also computes the **latest partner tip that still
works**: the latest time T so that the camera can have confirmed the tip (T plus the 0.5 s settle time) before the robot gives
up waiting, and the whole route, LEAVE and PARK after the volleys included, is still over by the AUTO limit minus the 2 s safety
margin (28 s). The gallery shows it next to the assumption, and the **slack** is T minus the assumed time. A big slack means a slow
partner is fine. Below `Auto.PARTNER_TIP_MIN_SLACK_SEC` (3 s, TUNE) the checker warns: "this route only works with a partner that
is about as fast as agreed"; with a negative slack the route does not work even at the assumed time. The same page shows, on the
WAIT_FOR_TIP step, the latest give-up time that the rest of the route allows: write that number, or a little less, into
`waitForTip(...)`.

**No camera, no shot: what the route does then.** For every route that has a volley which needs a confirmed tip,
`RouteAnalysis.giveUpPlan()` plays the route as the robot does it when the tip never comes (the partner is late or never tips, or the
camera is dead): the wait lasts until its deadline, the tip-dependent volleys are left out, an intake takes only what fits in the
robot (G407), and the rest goes on. The gallery shows it ("If the tip is never confirmed": where it ends, LEAVE and PARK, points) and the
checker WARNs when that plan loses a LEAVE or PARK the normal plan earns: **put the safe steps (the drive off the wall and the
PARK) after the volley**, so they are done whether or not the tip comes.

## Reading a diagram

* **Top view**, the audience wall at the **bottom**, the red alliance on the **left**. Tiles are labelled A-F and 1-6.
* The route is drawn in the alliance's **ink**: red ink for the red alliance, blue ink for the blue one.
* The **robot is drawn to scale**, in two tones: the **body** is tinted in the alliance ink and the **two flat intake
  wheels** are the dark discs at the front. Its **FRONT edge (the wheel tips) is green** and its **BACK edge (shooter)
  is orange**. The small **ringed dot** is the robot's **center of rotation**, the point the route's poses refer to; it is
  9.77 in behind the front edge and 8.03 in in front of the back edge, so it is not in the middle of the outline. The START footprint has an arrow along its heading. A robot drawn with an **amber outline** breaks a
  rule (an ERROR) at that step.
* **DRIVE legs** are solid lines or curves with arrowheads. **Dotted arrows** are the moves to a pose that a step makes
  by itself (a SHOOT pose, an INTAKE pose, a PARK pose).
* Every step has a **numbered circle**, in route order. A red triangle on it is an ERROR, a yellow one a WARN.
* **INTAKE** is a dashed circle around the target, labelled like `INTAKE GARDEN +4`. A FLOWER INTAKE shows the robot where
  the wiggle starts (the working wheel ringed in green), a faint second outline where the push ends, a curved arrow for the
  sweep of the wheel, a label like `wiggle x4`, a short solid arrow for the straight approach and a dotted retreat arrow.
  The step list on the page says `FLOWER pick-up: 4 POLLEN in about 6.1 s with the LEFT wheel` and why that wheel.
* **SHOOT** is the robot at the shooting pose and a dashed arrow from the **ball exit** to the **aim point** in the
  cell opening, labelled `SHOOT 4`. A dashed footprint means the pose is the solver's *nominal* pose. `HIVE TIP +20`
  marks the volley that tips the HIVE.
* **WAIT** is a small clock with its seconds; **WAIT FOR TIP** is the same clock with "give up at ..." (the route time
  at which the robot stops waiting). **PARK** is a bold dashed outline of the final footprint. A route that
  ends on a DRIVE gets an `END` outline instead.
* The line under the title names the route, its start tile and **who shoots the first tip**; for a partner route it
  also gives the latest partner tip that still works.
* The **UP cell** of each HIVE at the start of the match is solid and filled, the **DOWN cell** dashed; both show their
  AprilTag IDs. The hatched half is the opponent's: the robot center must not go there in AUTO (G402).
* The footer shows the estimated time, the POLLEN balance, **our** AUTO points (LEAVE, PARK and our own tips), the
  partner's assumed tip "(not ours)" when the route has one, and the first findings. The gallery page has all of
  them with their full text, and works out the tip arithmetic of every volley (for example `3 NECTAR x 5/3 + 3 POLLEN = 8
  POLLEN-equivalents, the 8 that tip a cell, so the HIVE tips on POLLEN 3 of the 4 and the camera stops the volley, but only about 0.85 s after
  the tip, so the next 1 POLLEN is probably launched into the cell while it swings down and is spent; none stays in the robot as a spare`).

## About the numbers

* **Times are placeholders, but researched ones.** Nobody has measured the robot's cruise speed, acceleration, turn rate or shooting
  times yet. They live in `BioBuzzConstants.Auto` marked **ADD** (and are listed among the placeholders both TeleOps
  print at INIT). The starting values come from the benchmark research (what real teams and the goBILDA drive specifications say); each
  comment in `BioBuzzConstants` gives its range, in plain words:

  | Constant | Starting value | Range | Replace it by |
  |---|---|---|---|
  | `CRUISE_SPEED_IN_PER_SEC` | 48 in/s | 40 to 56 | 0.8 x the number the Pedro velocity tuner measures |
  | `ACCEL_IN_PER_SEC2` | 110 in/s per s | 70 to 160 | 0.8 x what the Pedro tuner measures, or time a 100 in path five times |
  | `TURN_RATE_DEG_PER_SEC` | 150 deg/s | 100 to 200 | the time of a 90 degree turn |
  | `SETTLE_SEC` | 0.4 s | 0.2 to 0.6 | the time from "path over" to "robot still" |
  | `INTAKE_DWELL_GARDEN_SEC` | 3.0 s | 2.0 to 5.0 | a timed GARDEN sweep (the floor dwell stays 2.0 s) |
  | `AIM_SPINUP_SEC` | 1.5 s | 0.9 to 2.2 | 20 timed spin-ups plus the aiming |
  | `TIME_PER_SHOT_SEC` | **worked out**: 0.30 s / feeder power, never under 0.35 s: 1.0 s at power 0.3 | 0.35 to 1.0 | ten timed volleys at your feeder power, divided by 4 |

  `TIME_PER_SHOT_SEC` is not a separate guess any more: change `Shooter.FEEDER_FORWARD_POWER` and it follows (0.5 s at 0.6, 0.35 s at 1.0).
  Compare routes with these numbers, but do not trust a route that is within a few seconds of the limit. When you measure one, replace it,
  change its marker to VERIFY or TUNE and delete its name from `BioBuzzConstants.PLACEHOLDERS`, then regenerate the pictures.
* **Expected points are an estimate.** "Our points" is the ceiling: every POLLEN lands. Real teams land about 6 of 10 shots (2 of 5 and 4 of 6 in
  real matches, none from a StarterBot), so every route also shows **expected points**, built from `Auto.PLAN_SHOT_SUCCESS` = 0.6 (TUNE): LEAVE and PARK
  are counted in full if the route reaches them, and each HIVE TIP counts 20 x the exact binomial chance that enough POLLEN land. The first tip needs
  3 of the 4 pre-loads: 3 of 4 at 0.6 is 0.4752, so the tip is worth 20 x 0.4752 = 9.5 expected points (a route with LEAVE, PARK and that tip expects
  17.5 of its 28). A later tip needs 8 POLLEN into an empty cell: 8 of 8 at 0.6 is 0.0168, and it cannot happen unless the first tip did, so a second
  tip from one volley is worth well under half a point. Real teams show the same picture: only 1 alliance-match in 4 has even one tip in AUTO. The
  gallery prints the sum for every route (`RouteAnalysis.expectedPointsText()`); change `Auto.PLAN_SHOT_SUCCESS` after shooting 20 POLLEN from the
  anchor spot and counting how many land.
* **When a tip is complete.** A tip counts as AUTO if it is complete before TELEOP starts, 8 s after the buzzer (manual 10.5, Table 9-1). Filmed
  tips settle a median 3.9 s after their POLLEN leaves the shooter (3.4 to 6.5 s), so `Auto.TIP_SETTLE_PLAN_SEC` = 5.5 (TUNE) is the planning time. The
  gallery shows "When the tip is complete (plan)": a volley whose last tipping POLLEN leaves at 27 s settles at about 32.5 s, after the 30 s buzzer and inside the 8 s
  transition, so it still counts as AUTO; FIRST does not write down how a scorer treats a tip that is still swinging at the buzzer, so keep the tip earlier
  if you can. (`Auto.TRANSITION_SEC` = 8 is FIXED.)
* **The FLOWER wiggle numbers are placeholders too** (marked **ADD**): how far the wheel tips stick out in front
  of the chassis (`Robot.INTAKE_REACH_IN`, 2.7 in from the drawing), how far each wheel is from the center line
  (`Robot.INTAKE_WHEEL_OFFSET_IN`, 6.1 in), how far beside the ball the wheel starts (`Auto.FLOWER_WHEEL_START_OFFSET_IN`) and how
  close it gets (`Auto.FLOWER_WHEEL_PRESS_OFFSET_IN`), which side of the wheel the ball is on (`Auto.FLOWER_WHEEL_BALL_INBOARD`), the holds
  and the cycles (`Auto.FLOWER_WIGGLE_*`), and how far the chassis stays off the plate (`Auto.FLOWER_CHASSIS_CLEARANCE_IN`). **With the
  numbers of the drawing the validator reports that the wheel falls 0.77 in short of the ball** (see "Taking POLLEN from a
  FLOWER"): that is the finding to check first with the real robot. They are in "Measure later" in docs/START_HERE.md; measure
  them with the real robot at a real FLOWER, both wheels.
* **The tip figures** (`Auto.NECTAR_POLLEN_EQUIVALENT_NUMERATOR` / `_DENOMINATOR` = 5/3 and `Auto.TIP_POLLEN_EQUIVALENT_THRESHOLD` = 8,
  VERIFY) come from FIRST's calibration (see "How a HIVE tips"), not from the manual. `Auto.TIP_PLANNING_MARGIN_POLLEN` = 1 (TUNE) is
  the spare a route plans. `Auto.NECTAR_STAGED_IN_UP_CELL` = 3 is FIXED (Fig 10-2).
* **The partner numbers** are guesses to be replaced: `Auto.PARTNER_FIRST_TIP_DONE_SEC` = 12 s (VERIFY: agree it with
  the partner team), `Auto.TIP_SPILL_CLEAR_SEC` = 3 s, `Auto.TIP_SPILL_REACH_IN` = 40 in and `Auto.TIP_SPILL_MARGIN_IN` = 6 in (VERIFY: watch a real tip),
  `Auto.PARTNER_TIP_MIN_SLACK_SEC` = 3 s (TUNE). The settle time before the robot believes a tip is complete is
  `Vision.HIVE_STABLE_SEEN_SEC` = 0.5 s (TUNE), the same constant the tracker uses for "tags seen steadily".
* **Rule limits** (30 s, 4 POLLEN, the 3/5/20 points) are FIXED from the manual. The safety margins (3 in around the
  HIVE, 2 s before the end, the standoff band) are TUNE or VERIFY.
* The look of the diagrams (scale, inks, tile colours, label sizes) is in `BioBuzzConstants.Auto` with the
  `RENDER_` prefix.

## What the validator says about today's autos

(For the current list open `docs/autos/index.html`; this is the situation with the robot's outline reaching 9.77 in in
front of its center of rotation, 8.03 in behind it and 8.81 in to each side.)

**All three old OpModes start with the robot's center 9.2 in from the wall** (`RedAlliance_B1` and `RedAlliance_C1` at
y = 9.2, `RedAlliance_LeavePark` at x = 9.21). That number is from before the center of rotation was known. The real front
edge is 9.77 in from the center of rotation, so a robot placed there would reach **0.57 in through the wall**: every
conversion therefore has a start ERROR (G304.A), and the first leg that leaves the wall has a wall ERROR too. The note on the
START step of each route says it: **place the real robot with its FRONT edge ON the wall** (center 9.77 in out) and change
the OpMode's start y (or x) to match once the real center of rotation is measured. (The OpMode comments say the front was
"about 0.3 in from the wall", which would mean a front extent of about 9.5 in: the measurement decides.)

* **`red_leave_park`** has only that start finding (the start and its first leg 0.6 in through the red wall). It still
  earns LEAVE and PARK.
* **`red_c1`** and **`red_b1`** feed for a fixed 5 s (`launchSeconds(5.0)`, as the old OpModes do): the HIVE tips on the 3rd of
  their 4 POLLEN and the 4th goes into a cell that is already tipping down, so each has a WARN for it. A camera-gated volley
  (without `launchSeconds`) stops only a moment after the tip, so its 4th POLLEN is probably launched too (see "The camera stops a
  volley late"): better than a timed volley, not free.
* **`red_c1`** drives its first leg, straight from (58, 9.2) to (62, 118.1), **through the HIVE frame**. The route cannot
  work as written. Its shot is only just off: at y = 9.2 the launch point is 39.6 in from the aim point, just past the 39.5 in end of the
  30-39.5 in band, so the validator gives a WARN.
* **`red_b1`** turns to -115 degrees right against the audience wall (a corner pokes **3.4 in through the wall**: with its
  center 9.2 in out the robot needs 12.6 in to turn that far), shoots from 45.1 in (the good band is 30-39.5 in), drives so close
  to the HIVE that the robot is inside the 3 in keep-out (the numbers were written for a narrower robot), and parks only
  **4.2 in** into the LOADING ZONE (the robot reaches only to y 98.8 and the zone starts at y 94.58).
* **`wall_shoot_park`** and **`garden_cycle`** are new demonstration routes with no ERROR (one WARN each, see below): both start with the **front edge on the
  audience wall** (`start(x, 9.77, -90)`, written with `Robot.FRONT_EXTENT_IN`). The first shoots the pre-loads (the first
  tip: 3 POLLEN; the 4th is the spare and is probably launched before the feeder can stop, which is the one WARN), slides along the wall and leaves through the left corridor and parks deep in the zone, standing about
4 in off the red wall so that it keeps its LEAVE (28 points); the second shoots the pre-loads (the first tip, same spare), sweeps up
3 of the 4 GARDEN POLLEN (the robot holds 0, or 1 if the feeder stops in time; standing 0.8 in off the wall) and steps off the wall (23 points). It does not
shoot the GARDEN POLLEN: the UP cell is on the far side of the HIVE after the tip and needs 8 POLLEN (plan 9).
* **`partner_rear_shoot_park`** is one of the 9 routes of the **partner family** (`PartnerTipRoutes`): it assumes the alliance partner shoots the first
  tip (assumed at 12 s). It starts turned in the rear corner in tile B6 (front-right corner on the wall, back toward the REAR cell: no drive before the volley), WAITS until its camera has seen the REAR cell come up
  and stay steady, steps about 2 in toward the cell and shoots 4 into it (4 of the 8 the second tip needs, for TELEOP), drives off the wall and parks in the red LOADING ZONE
  (LEAVE 3 + PARK 5 are ours; the partner's 20 is shown separately, never counted). If the tip never comes it gives up at 20.0 s (the latest the rest of the route allows) and still leaves and parks.
  **Why it does not also make the second tip.** Partner tips (12 s) + the camera's settle (0.5 s) + a volley of 4 (1.5 + 4 x 1.0 = 5.5 s) + a
  FLOWER pick-up of 4 (about 7.3 s) + a second volley of 4 (5.5 s) = 30.8 s with NO driving at all, over the 30 s of AUTO: the route as the team
  asked for it cannot fit with the shipped numbers (written out as a test in `RouteCatalogTest`). It needs a partner that tips by about 6 s, and
  wheels that really reach the POLLEN (the validator says the shipped wheels fall 0.8 in short). 12 s is the team's own "about 12 s" guess and
  is NOT changed here: agree the real time with the partner team ("Measure later" in docs/START_HERE.md) and measure the wheels first. Two things the timing model does
  not know yet could win a few seconds: it charges the aim and spin-up (1.5 s) after every WAIT_FOR_TIP and after every volley, never in parallel with
  the wait or a drive, and it does not know the partner could be faster. Even with both spin-ups free the total is about 28 s with no driving at all,
  which leaves no room for the drives.

One thing to know about a start with the front exactly on the wall: the robot cannot turn toward that wall at all, not even
a degree, because the corner that leads would poke through (0.1 in is forgiven as measurement noise). A route that begins
with a reverse-tangent leg, which turns the robot a degree or two while it leaves, should start a few tenths of an inch off
the wall (the start check allows 0.75 in), or begin with a SHOOT that the solver plans.

These are findings about the **route data**. Whether the old OpModes should be corrected is the team's call; the
catalog deliberately does not "improve" them.

## How the pieces fit

| Package | What is in it |
|---|---|
| `autoshoot.routes` | The data model (`AutoRoute`, `Step`, `DrivePath`, `HeadingMode`, `IntakeSource`, `ShootTarget`, `FirstTip`), the simulation (`RouteAnalysis`, `TimingModel`, and `TipModel` for the tip arithmetic), the checks (`RouteValidator`, `TipRules`, `Sweep`, `LegSweeps`, `PressRules`, `Issue`), what the Auto Route Picker says about the camera at INIT (`TipCameraPolicy`), the field geometry (`AllianceField`, `ShotGeometry`), the FLOWER wiggle (`FlowerWiggle`: the derived turn, standoff and reach; `FlowerPress`: one planned pick-up; `WheelChoice`: the one function that picks the wheel; `FlowerWiggleSequence`: the robot-side script, simulated in closed loop) and the lists of routes: **`SelfTipRoutes`** (we shoot the first tip) and **`PartnerTipRoutes`** (the partner does), gathered by `RouteCatalog`. The robot's own shape (`RobotShape`: the four distances from the center of rotation to its edges; `Footprint`: perimeter, chassis, flat wheel discs; `IntakeWheel`) lives in `autoshoot.core`, together with the robot's camera-only decision that a HIVE has fully tipped (`TipConfirmation`, `TipWait`, `HiveTracker.cameraConfirmed()`). |
| `autoshoot.routes` (where to start) | `StartRules` (rule G304 as one piece of code), `Wall`, `StartPoseSearch` (every legal start, the legal stretches of wall, the best start for a route), `RouteTemplate` (a route with the start left open), `StartRobustness` (the placement margin), `StartPlacement` (the placement in words) and `StartShortcuts` (the families of routes the table of shortcuts tries; route data). |
| `autoshoot.render` | `RouteSvgRenderer` (one route to one SVG), `RouteGallery` (the page), `RenderRoutesMain` (the command line), `SvgWriter` (escaping and number formatting). |
| `tools/` | `render-autos.sh` and `render-autos.bat`; `start-shortcuts.sh` and `start-shortcuts.bat` (the table of start-pose shortcuts). |
| `docs/autos/` | The generated page and the SVG files. |

The runner and the picker have their own place: `autoshoot.run` (`RouteExecutor` drives a checked route step by step, `RoutePicker` is the INIT menu logic,
`RunSettingsCheck` lists the values nobody has measured, `DriveCommand` is what the runner asks the drive for), `autoshoot.hardware.RouteRunnerHardware`
(the motors, the servos and Pedro) and the OpMode `autonomous.AutoRoutePicker`. `autoshoot.run` is plain Java too. See "The runner and the picker" near the top.

`BioBuzzConstants` and the packages `autoshoot.core`, `autoshoot.routes` and `autoshoot.render` are **plain Java**: they
must not import the FTC SDK, Android or Pedro, and must use only the Java 8 library. That is what lets the scripts
compile them with a bare `javac`, and a unit test (`PureJavaBuildTest`) compiles them exactly that way, so a stray import
fails the build instead of the script.

The validator, the timing estimate, the points and the pictures all read **one** simulation (`RouteAnalysis`), so
they can never disagree with each other.

## If something goes wrong

| Symptom | Cause and fix |
|---|---|
| `javac was not found` | Install a JDK (8 or newer) or set `JAVA_HOME` to one. Android Studio's bundled JDK works. |
| `route id '...' cannot be a file name` | Ids become file names: use only letters, digits, `_` and `-`, and no two routes with the same id. |
| `IllegalStateException: via() applies to a DRIVE, but the last step is ...` | A modifier (`.via`, `.speed`, `.label`, `.wallContact`) must come right after a `drive...` step; `.launchSeconds` right after a `shoot...`. |
| A unit test says `docs/autos/... is missing` or `... differs from what the code draws now` | You added or renamed a route, or changed a rule, a constant or a text that the page shows, without regenerating: run `tools/render-autos.sh` (or `.bat`) and commit `docs/autos` in the SAME change. The test `RouteGalleryTest.theCommittedGalleryIsExactlyWhatTheCurrentCodeDraws` compares every committed file with a fresh drawing, so a stale page cannot sit next to new code. |
| A diagram label overlaps something | Labels avoid each other and the step circles, not every line of the field. Open the SVG in a browser and zoom; the step list on the page says what each number is. |
| The script printed a `Note: ... belongs to no route` | You removed a route. Delete its two old SVG files by hand (the tool never deletes files). |

## Park assist (TeleOp: hold a button, the robot parks in its own LOADING ZONE)

At the end of TeleOp a robot that is at least partly inside its own LOADING ZONE scores PARK (5 points), and touching the wall there is fine in TeleOp (the "off the wall" rule is only for the end of AUTO). `core/ParkAssist` is a small cousin of the hold-to-shoot state machine: while the driver HOLDS `Controls.PARK_BUTTON` (default Menu, which the Driver Station also calls Start; BioBuzzRobot only) it plans a road from the robot's pose to a park spot, drives it, then holds the spot (the Driver Station says "Parking: driving to the LOADING ZONE", then "Parked: release the button"); letting go, or a hard push of the left stick, gives the sticks back at once. The spot is the nearest legal one: the whole robot outline inside the field with the wall clearance, clear of the HIVE frame and the FLOWER plates, and reaching at least `Park.MIN_OVERLAP_IN` (8 in) into the zone (the same overlap measure as the route validator), judged by driving distance plus the cost of turning; it is worked out in the RED frame and turned half a turn for BLUE. It has no collision checker of its own: the road comes from `ScoringPlanner.routeTo`, the same road finder and `RouteSweep` wall check that hold-to-shoot uses, and it is driven by the same `PedroDrive.follow` and Pedro speed settings, so it never moves faster than hold-to-shoot. It fails closed with a plain message: no trusted pose ("the robot does not know where it is"), no safe road ("no safe route to the LOADING ZONE from here"), stuck or too slow. The shoot button, the jam-clearing buttons and a running auto-shoot all take priority (holding any of them cancels the park, and it needs a fresh press afterwards), and `ConstantsCheck` refuses a park button that another control already uses. `ParkAssistSimTest` drives the real assist against a simulated robot from many starts for both alliances and checks the real outline against the walls, the HIVE frame and the FLOWERS at every 20 ms tick, plus release, refusal and stick-cancel; `ParkPoseChoiceTest` checks the choice of spot.

**Where the position comes from (BioBuzzRobot).** The camera: any HIVE tag in view, either alliance, UP or DOWN cell (`FieldPoseEstimator`). The Pinpoint carries the position between sightings, and the camera never writes the odometry. A start pose chosen at INIT (D-pad up) is only a first guess that the camera replaces. Until the screen says `Position: KNOWN`, park assist refuses ("the robot does not know where it is on the field yet"). The road is planned on the field and turned into the odometry's own frame for the drive; if a camera correction moves it more than `Positioning.ROUTE_REBUILD_SHIFT_IN` (3 in) or `ROUTE_REBUILD_SHIFT_DEG` (3 degrees) while the robot drives, the road is planned again from the corrected position.

## Running an auto on the robot

**Aim in autonomous is camera-first.** At a volley the robot first stands on the route's planned shooting pose (odometry). Then, while the Limelight sees the UP cell, the camera turns the robot until its own aim error is small, and the shot gate reads the camera. The camera only turns the robot; it never drives it, because routes shoot from checked poses (some against a wall). If the camera would turn the robot more than `CameraServo.LEASH_TURN_DEG` (15 degrees) or it ends up more than `CameraServo.LEASH_MOVE_IN` (6 in) from the planned pose, the camera is ignored for that volley and the robot goes back to the planned pose. With no tags in view the aim is the odometry one, as before.

The robot can now drive a route from the catalog. It is the OpMode **Auto Route Picker** (Driver Station, Autonomous list, group "2 Autonomous"). The three old hand-written OpModes (`RedAlliance_B1`, `_C1`, `_LeavePark`) are untouched and still work. This section is how to use the picker and what the robot does.

**At INIT** (with gamepad 1; the buttons are in `BioBuzzConstants.Run`):

| Button | What it does |
|---|---|
| D-pad up / down | the previous / the next route of the list (the list wraps round). The picker **opens on a route that can run**: `self_shoot_only` first, then `self_shoot_step_off`, then `self_anchor_shoot_park`; if none of them can run, a Safe route or any other route without a camera wait, and route 1 only when every route is refused. |
| D-pad left / right | choose the RED / the BLUE alliance (the gamepad light shows it) |

The screen then shows, for the route and alliance you chose: the route and **who tips the HIVE first** (`first tip: ...`), how long it should take and **how many points are ours** (the partner's tip is shown apart and never counted), the **words that say where to put the robot** (measured from the field walls to the robot's EDGES, see "Where to set the robot up"), what the **Limelight** says, how many ERRORs and WARNs the route checker found (the first few are listed), and the values still marked ADD that nobody has measured. Put the robot where it says and press PLAY.

**When the robot refuses to start.** The **first line** of the screen says `>>> REFUSED, WILL NOT START` and why (a runnable route says `>>> READY` there), and after PLAY the robot stays still and shows the reason:

* the route has an **ERROR** from the route checker (it breaks a rule or cannot work),
* the route **waits for the HIVE to tip** (a `waitForTip`) and the Limelight is not working: the robot could never see the tip. The message says what is wrong with the camera (cable, power, the name in the robot configuration, the pipeline). A route with only later volleys that depend on its own tip gets a WARNING instead, or
* **odometry failed** (Pedro or the Pinpoint did not start at INIT). Then **every** route is refused, and the first line says `EVERY route is refused because odometry failed (reason)`, with the fix: the Pinpoint must be named `pinpoint` in the Robot Configuration and its I2C cable and port must be good; restart the robot app and use the Manual TeleOp meanwhile. The lines below it only show the route you picked; it cannot run.

At the moment `red_b1`, `red_c1` and `red_leave_park` are refused (their start is through the wall, see "What the validator says about today's autos"), and so is any route whose FLOWER pick-up has an ERROR. The other 20 routes of the catalog can run.

**What the robot does on PLAY** (the code is `autoshoot/run/RouteExecutor`, plain Java; `RouteExecutorSimTest` drives every catalog route that has no ERROR, for both alliances, against a simulated robot, HIVE and camera):

| Step | What the robot does |
|---|---|
| START | sets its odometry to the start pose (the robot must really stand there) |
| DRIVE | turns on the spot to the heading the leg starts with (when that turn is more than `Run.PRE_TURN_MIN_DEG`: that is the turn the checker swept against the walls), then follows the leg: the same line or curve and the same heading rule the checker used, as one Pedro path |
| SHOOT | moves to the step's pose (if it has one), then fires exactly as when a driver holds the shoot button in TeleOp (`AutoShootController`: pose, camera-confirmed cell, range, aim, flywheel speed). The **first volley** of a route (the start cell is UP) needs no camera proof: if the camera works but sees no tags at all, the robot waits 1 s (`AutoShoot.HIVE_UNSEEN_FLIP_SEC`), then shoots the start cell as it would with no camera (the screen says `camera sees no tags: start cell assumed up`). If the camera shows any of our tags, the normal rules apply. Later volleys still need the camera. AUTO **never guesses the other cell**: any other blind case ends the volley with the problem line `the shooting sequence stopped: HIVE_NOT_VISIBLE (camera sees no tags)`, and the belief saved for TeleOp is not flipped. A volley that stops on a spin-up timeout says which gate refusal kept the feeder off: `SPINUP_TIMEOUT (gate: REASON)`. The route log says `the camera saw the HIVE tip` only for a tip the camera confirmed; otherwise it says the robot changed its mind about which cell is up (the camera did not confirm it). |
| INTAKE GARDEN / FLOOR | drives to the pose and runs the intake and the corner servos for the dwell; stops when it holds 4 |
| INTAKE FLOWER | lines up, drives straight in slowly, **wiggles** (the position is held, only the target heading alternates between "straight at the wall" and "turned toward the ball", one cycle per POLLEN) with the wheel the shared choice made, then backs straight out |
| WAIT | stands still |
| WAIT_FOR_TIP | stands still until the **camera** has seen the cell UP and steady (`TipWait`), or gives up at its deadline |
| PARK | drives to the pose and holds it |

**The rules the runner keeps.**

* **The camera decides, never the clock.** A volley at a cell that is UP only because the HIVE has tipped (the partner's tip or ours) starts only after the camera has seen that cell UP for the settle time (`Vision.HIVE_STABLE_SEEN_SEC`). `waitForTip(giveUpSec)` is a deadline on the route clock; the runner uses the earlier of it and the latest time the rest of the route allows (`RouteAnalysis.effectiveGiveUpSec`). When it passes, every volley that needs the tip is skipped and the route goes on with the safe steps (LEAVE, PARK). No camera, no shot, also if the camera dies in the middle of such a volley. The same holds for a **top-up** volley (the plan says our own tip already dropped that cell, and the volley is only for the day the tip did not happen): it fires only with a working camera that has seen the cell UP, otherwise it is skipped.
* **At most 4 POLLEN (G407).** The runner counts what it holds: a FLOWER pick-up stops at 4, a GARDEN or floor pick-up switches the intake off when 4 are in, a volley never fires more than is held.
* **Fail closed.** A move that does not arrive in time, a turn that never gets there, a volley that faults: the reason is recorded and shown on the screen (`PROBLEM: ...`), that step is given up and the route goes on. A FLOWER turn that never gets there makes the robot turn back, back out and skip the rest of that pick-up.
* **A clock stops everything** at the end of AUTO (`Run.CLOCK_STOP_SEC`): the drive holds where it is, the flywheel goes to 0, the feeder and the intake switch off.
* **The pose is saved** when the route is over and when the OpMode stops (`PoseStore`): for `Positioning.START_CARRYOVER_MAX_AGE_SEC` (30 s) BioBuzzRobot offers it as its AUTO start pose (the default then, same alliance only), with the belief about which HIVE cell is up. Only the first BioBuzzRobot run after the autonomous gets it: a restarted TeleOp does not (the robot has moved). The camera checks it and replaces it.

The screen during the run says which step, what the robot is doing in words, how many POLLEN it holds and how much AUTO is left. Most numbers the runner uses (tolerances, time-outs, the servo powers, the menu buttons) are in `BioBuzzConstants.Run`. The shooting hand-over and the extra seconds on a move time-out are the `AutoShoot.APPROACH_*` values. The slow FLOWER speed is `Auto.FLOWER_APPROACH_SPEED_FRACTION`.

**What nobody has run on the robot yet** (this belongs to step 62 of docs/START_HERE.md: run the first Safe-tier route first, then check these in this order):

1. a plain DRIVE route (`wall_shoot_park`, no tier; `self_anchor_shoot_park` also works): does each leg end where the picture says, and does the turn on the spot at the start of a leg look right? If a leg stops short of its end the runner counts it as arrived after `Run.ARRIVE_LOOSE_STILL_SEC`;
2. the speed of a slow leg (the straight approach to a FLOWER, `.speed(0.5)`): it is set with Pedro's `maxPathSpeed` for that one path, in inches per second (`Auto.CRUISE_SPEED_IN_PER_SEC` times the fraction). If the robot does not slow down, that setting does not mean what we think;
3. the corner servo powers (`Run.INTAKE_LEFT_SERVO_POWER`, `Run.INTAKE_RIGHT_SERVO_POWER`): they are the powers the left trigger gives the two corner servos in the TeleOps, check that the wheels pull POLLEN in;
4. the partner route with the partner: watch the first time the camera confirms the tip, and read the numbers on the screen.
