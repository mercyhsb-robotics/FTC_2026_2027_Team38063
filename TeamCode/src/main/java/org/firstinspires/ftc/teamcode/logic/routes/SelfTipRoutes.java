package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;

/**
 * Routes where OUR robot shoots the first tip of the HIVE ({@link FirstTip#SELF}); partner-first routes are in {@link PartnerTipRoutes}.
 * To add one: write an entry in {@link #routes()} and run {@code tools/render-autos.sh}. Route ids must be unique.
 */
public final class SelfTipRoutes {
    public static final String ANCHOR_SHOOT_PARK = "self_anchor_shoot_park";
    public static final String SHOOT_STEP_OFF = "self_shoot_step_off";
    public static final String SHOOT_ONLY = "self_shoot_only";
    public static final String LEAVE_PARK = "self_leave_park";
    public static final String GARDEN_CARRY_PARK = "self_garden_carry_park";
    public static final String GARDEN_TOPUP_PARK = "self_garden_topup_park";
    public static final String GARDEN_TOPUP_STEP_OFF = "self_garden_topup_step_off";
    public static final String GARDEN_REFILL_READY = "self_garden_refill_ready";
    public static final String REAR_BANK = "self_rear_bank";

    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    // ---- starts and poses the routes share ----
    // Anchor start: front on the audience wall, in line with the HIVE. Turned start: a front corner on the wall, turned 20 degrees.
    // Keep every volley within 30 degrees of the cell direction: the validator does not check AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG.

    /** Front edge on the audience wall, in line with the HIVE. A shooting pose (39.0 in from the aim point): no drive before the volley. */
    static final Pose2 ANCHOR_START = Pose2.ofDegrees(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90.0);
    /** Front corner on the audience wall, turned 20 degrees. A shooting pose (38.6 in from the aim point, 17 degrees off the cell). */
    static final Pose2 TURNED_START = StartPoseSearch.seatedAt(Wall.AUDIENCE, 44.5, -110.0);
    /** Park in the lower half of the LOADING ZONE: 6.5 in overlap (PARK needs 3), 3.3 in off the red wall (LEAVE needs 1.5). */
    static final Pose2 PARK_LOW = Pose2.ofDegrees(12.0, FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN + 6.5, 0.0);
    /**
     * Shooting pose at the rear cell: back toward it, 35.0 in from the aim point, 6 degrees off its axis, clear of the rear FLOWER.
     * No route shoots at the rear cell from the LOADING ZONE: its opening is seen edge-on there.
     */
    static final Pose2 REAR_SHOT = Pose2.ofDegrees(61.5, 128.0, 90.0);

    /** Robot x (in) at the GARDEN, front 0.8 in off the audience wall. Leaves 0.6 in to the red wall for a small overshoot. */
    private static final double GARDEN_ROBOT_X = 9.5;
    private static final double GARDEN_ROBOT_Y = FRONT + 0.8;
    /** Y (in) of the line-up pose in front of the GARDEN: the pick-up pose backed off Auto.INTAKE_LINEUP_STANDOFF_IN. */
    private static final double GARDEN_LINEUP_Y = GARDEN_ROBOT_Y + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
    /** The middle of the 4 GARDEN POLLEN (they lie along the audience wall). */
    private static final double GARDEN_TARGET_X = (FieldGeometry.RED_GARDEN_POLLEN_X_IN[0]
            + FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]) / 2.0;
    /** Left corridor: robot center x (in); facing the audience, its left edge is 4 in clear of the HIVE keep-out (x 42.94). */
    static final double CORRIDOR_X = 30.0;
    /** Y (in) at which the robot slides along the audience wall: front edge 5.7 in off the wall, so a turn there stays inside the field. */
    static final double SLIDE_Y = 14.8;
    /** Y (in) up the corridor where the robot turns into the LOADING ZONE. */
    private static final double CORRIDOR_END_Y = 84.0;

    private SelfTipRoutes() {
    }

    // ---- numbers the texts quote, computed from the constants ----

    /** Distance in inches (one decimal) from the ball exit of a RED robot at this pose to the aim point of the AUDIENCE cell. */
    private static String audienceStandoff(double x, double y, double headingDeg) {
        return standoffText(Pose2.ofDegrees(x, y, headingDeg), Side.AUDIENCE);
    }

    /** Distance in inches (one decimal) from the ball exit of the robot at this pose to the aim point of the REAR cell. */
    private static String rearStandoff(Pose2 p) {
        return standoffText(p, Side.REAR);
    }

    private static String standoffText(Pose2 p, Side side) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(side);
        return String.format(Locale.ROOT, "%.1f", RouteShotGeometry.standoff(p, cell));
    }

    /** The validator's standoff band in words, e.g. "30 to 43.0 in". */
    private static String bandText() {
        return String.format(Locale.ROOT, "%.0f to %.1f in", AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN, AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
    }

    /** Gap in inches (one decimal) between the front edge of the robot at {@link #REAR_SHOT} and the rear wall. */
    private static String rearWallGapText() {
        return oneDecimal(FieldGeometry.SIZE_IN - (REAR_SHOT.y + FRONT));
    }

    /** Gap (in) between the HIVE keep-out and the robot's left edge in the left corridor ({@link #CORRIDOR_X}), facing the audience. */
    private static double corridorGap() {
        return new AllianceField(new FieldModel(), Alliance.RED).hiveKeepOut().minX - (CORRIDOR_X + BioBuzzConstants.Robot.LEFT_EXTENT_IN);
    }

    /** A distance in inches with one decimal. */
    private static String oneDecimal(double inches) {
        return String.format(Locale.ROOT, "%.1f", inches);
    }

    /** Gap in inches (one decimal) between the left edge of the robot at {@link #REAR_SHOT} and the rear-wall FLOWER plate. */
    static String rearPlateGapText() {
        double plateRight = FieldGeometry.FLOWER_CENTERS_IN[1][0] + FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        return String.format(Locale.ROOT, "%.1f", (REAR_SHOT.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - plateRight);
    }

    /**
     * Every route of this family, for RED (BLUE is the half turn). {@link #LEAVE_PARK} never shoots (broken-shooter fallback).
     * No route takes FLOWER POLLEN (see {@link TestRoutes}), and a second tip of our own (8 more POLLEN) does not fit in 30 s.
     */
    public static List<AutoRoute> routes() {
        // Title tiers: Safe (no camera, no pick-up), Standard (plus the GARDEN),
        // Aggressive (second volley only if the camera still sees the cell UP), Advanced (shoots the cell that came up after our tip).
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(anchorShootPark());
        routes.add(shootStepOff());
        routes.add(shootOnly());
        routes.add(leavePark());
        routes.add(gardenCarryPark());
        routes.add(gardenRefillReady());
        routes.add(gardenTopUpStepOff());
        routes.add(gardenTopUpPark());
        routes.add(rearBank());
        return routes;
    }

    // ---- the pieces of a route ----

    static AutoRoute.Builder opening(String id, Pose2 s, String title, String description, String startNote) {
        return AutoRoute.builder(id).title(title).description(description).startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees()).note(startNote);
    }

    /** The first volley, fired from the start itself (no drive first). */
    static AutoRoute.Builder firstVolley(AutoRoute.Builder b, Pose2 s) {
        return b.shootUp(s.x, s.y, s.headingDegrees(), 4)
                .note("The first tip. The UP cell holds 3 NECTAR, so 3 POLLEN can tip the HIVE (+20) and 4 make it reliable (3 tip only if the NECTAR sit right). "
                        + "If the 3rd already tips it, the camera stops the feeder only about 0.85 s later, so the 4th is probably launched too and spent: that is the WARN "
                        + "on this step, and it is fine. The robot fires from where it was put, with no drive first. Real teams land only about 6 shots in 10, so "
                        + "plan on this volley tipping the HIVE less than half of the time (the top-up routes are for that).");
    }

    /** Slides along the audience wall, drives backwards up the corridor to the LOADING ZONE and parks in its lower half. */
    private static AutoRoute.Builder toTheZoneAndPark(AutoRoute.Builder b) {
        return b.driveConstant(CORRIDOR_X, SLIDE_Y, -90.0).label("along the wall")
                .note("Slides sideways along the audience wall with the front still toward it, " + oneDecimal(SLIDE_Y - FRONT)
                        + " in off the wall, until it is beside the left corridor.")
                .driveReverseTangent(CORRIDOR_X, CORRIDOR_END_Y).label("corridor")
                .note("Backwards (the shooter end first) up the left corridor, the robot's left edge " + oneDecimal(corridorGap()) + " in clear of the HIVE keep-out "
                        + "and of the spill zone of the cell that tipped.")
                .driveLinear(PARK_LOW.x, PARK_LOW.y, PARK_LOW.headingDegrees()).label("to the zone")
                .note("Turns to face +x while it slides into the LOADING ZONE.")
                .park(PARK_LOW.x, PARK_LOW.y, PARK_LOW.headingDegrees())
                .note("Parks in the LOWER half of the LOADING ZONE, overlapping it by 6.5 in (PARK needs 3), the whole robot " + oneDecimal(PARK_LOW.x - BioBuzzConstants.Robot.REAR_EXTENT_IN) + " in off the red wall so the LEAVE is kept too "
                        + "(touching ANY wall at the end of AUTO loses it, QA21). The upper half of the zone stays free for the partner.");
    }

    /** Lines up in front of the GARDEN, drives straight in and takes its 4 POLLEN (the robot holds 0 after the first volley, so 4 fit). */
    private static AutoRoute.Builder takeTheGarden(AutoRoute.Builder b) {
        return b.driveConstant(GARDEN_ROBOT_X, GARDEN_LINEUP_Y, -90.0).label("line up in front of the GARDEN")
                .note("Drives to the spot IN FRONT of the GARDEN, facing the wall with the intake toward it: the front edge stops " + oneDecimal(GARDEN_LINEUP_Y - FRONT)
                        + " in off the wall, well above the 2.8 in POLLEN, so nothing touches them yet.")
                .intakeGarden(GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, GARDEN_ROBOT_X, GARDEN_ROBOT_Y, -90.0, 4)
                .note("The 4 GARDEN POLLEN lie in a row along the wall. The robot drives STRAIGHT in, slowly, with the intake already on, until the front edge is 0.8 in off "
                        + "the wall, takes the POLLEN, then backs straight out to the spot in front (never sideways across the row: that knocks the POLLEN away). After the first "
                        + "volley the robot holds 0 (the spare was probably spent), so it can take all 4 (G407: never more than 4). If the feeder did stop in time the robot holds 1 "
                        + "and the intake must stop at 3: the runner counts the intake time from when it turns on and stops it in time.");
    }

    /** Back to the shooting pose and a second volley at the SAME cell; it fires only if the camera still shows that cell UP. */
    private static AutoRoute.Builder topUp(AutoRoute.Builder b, Pose2 s) {
        return b.driveLinear(s.x, s.y, s.headingDegrees()).label("back to the shot")
                .note("Back to the pose of the first volley, turning evenly while it slides away from the wall.")
                .shootSide(Side.AUDIENCE, s.x, s.y, s.headingDegrees(), 4)
                .note("THE TOP-UP. The plan says the first volley tipped the HIVE, so on paper the audience cell is already DOWN: that is the WARN on this step. On the field the "
                        + "robot fires only if its camera still shows the audience cell UP (tags in view, steady), which means the first volley did not tip it; the cell then "
                        + "still holds the 3 NECTAR and whatever landed, so 1 to 3 more POLLEN tip it. If the camera shows the cell DOWN (the HIVE tipped), or sees nothing, "
                        + "the volley is skipped and the robot goes on. The plan counts the volley's time (5.5 s) as if it fired, so the finish time is the worst case.");
    }

    // ---- 1. Safe: anchor start, shoot 4, park ----

    private static AutoRoute anchorShootPark() {
        return toTheZoneAndPark(firstVolley(opening(ANCHOR_SHOOT_PARK, ANCHOR_START,
                "Safe: shoot 4 from the start, drive up the side corridor and park in the LOADING ZONE",
                "THE BASIC ROUTE. Put the robot with its front edge on the audience wall, in line with the HIVE (the placement words above). It already stands where it shoots "
                        + "from, so it fires the 4 pre-loads at once with no drive first, and this is the spot where the team saw the shot work; that start saves about 0.7 s against tile C1 and "
                        + "1.5 s against tile B1, which must drive to a shooting pose first. Then it slides along the wall, goes up the left corridor and parks in the LOWER half of the "
                        + "LOADING ZONE. POINTS: LEAVE 3 + PARK 5 + the HIVE tip 20 if the 4 shots land (3 can be enough) = 28 (8 if the tip does not happen). SPARE POLLEN: 1 in the volley "
                        + "(it makes the tip reliable and is probably spent, see the WARN). It needs no camera and no pick-up and is over in about 11 s. WHAT CAN GO WRONG: a shot misses (real teams land about "
                        + "6 in 10, so the tip fails about half of the time or more): the tip is missed and nothing tries again; use a top-up route if you want a second chance. THE PARTNER: "
                        + "it may park in the upper half of the zone; it must not shoot into our audience cell first.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, the middle of the robot over the HIVE's line (x "
                        + FieldGeometry.RED_HIVE_AXIS_X_IN + " in). Chosen because it is a shooting pose already (the ball leaves " + audienceStandoff(ANCHOR_START.x, ANCHOR_START.y, ANCHOR_START.headingDegrees()) + " in from the aim point, inside the "
                        + bandText() + " band, straight at the cell) and the only start where the anchor shot applies."), ANCHOR_START)).build();
    }

    // ---- 2. Safe: anchor start, shoot 4, step off ----

    private static AutoRoute shootStepOff() {
        return firstVolley(opening(SHOOT_STEP_OFF, ANCHOR_START,
                "Safe: shoot 4 from the start and step off the wall (stay out of the LOADING ZONE)",
                "THE SHORTEST ROUTE. The same start and the same first volley as the basic route (front on the audience wall in line with the HIVE, 4 pre-loads fired at once), then "
                        + "it slides 5 in off the wall and stops: LEAVE only. Use it when the partner is going to park in the LOADING ZONE and the zone is too crowded for two robots, "
                        + "or when you do not trust a long drive. It is over in about 7 s, so the robot is free for TELEOP at once. POINTS: LEAVE 3 + the HIVE tip 20 if the 4 "
                        + "shots land (3 can be enough) = 23 (3 if the tip does not happen). SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: the tip is missed and nothing tries "
                        + "again; no PARK (5 points). THE PARTNER: it may take the whole LOADING ZONE.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, in line with the HIVE. The same start as the basic route: "
                        + "a shooting pose, so no drive comes before the volley."), ANCHOR_START)
                .driveConstant(CORRIDOR_X, SLIDE_Y, -90.0).label("off the wall")
                .note("Slides sideways along the audience wall, ending " + oneDecimal(SLIDE_Y - FRONT) + " in off it: the whole robot is more than 1.5 in off every wall, so the LEAVE is claimed. The robot is "
                        + "far below the cell that tipped by then, outside its spill zone (the rear edge is " + oneDecimal(SLIDE_Y + BioBuzzConstants.Robot.REAR_EXTENT_IN) + " in out, the zone starts 30.7 in out).")
                .build();
    }

    // ---- 3. Safe: anchor start, shoot 4, stay put ----

    private static AutoRoute shootOnly() {
        return firstVolley(opening(SHOOT_ONLY, ANCHOR_START,
                "Safe: shoot 4 from the start and do not move (the drive or the odometry cannot be trusted)",
                "THE NO-DRIVE FALLBACK. Use it only when the drive base or the odometry (the Pinpoint) is broken or not trusted, so you do not want the robot to move at all. The robot "
                        + "stands where it is put (front on the audience wall, in line with the HIVE), fires the 4 pre-loads and stops: nothing in the route depends on where it thinks it is "
                        + "after the start, so only the placement matters. It is over in about 5.5 s. POINTS: the HIVE tip 20 if the 4 shots land (3 can be enough; 0 if not). No LEAVE: the robot ends "
                        + "touching the audience wall (QA21 takes the LEAVE away from a robot that touches any wall at the end), and no PARK. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). "
                        + "WHAT CAN GO WRONG: the tip is missed and nothing tries again; it gives up 8 points that a working robot would take (see the basic route). THE PARTNER: it may take "
                        + "the whole LOADING ZONE; keep clear of the audience cell's spill (it falls in front of the HIVE) for 3.5 s after the tip.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, in line with the HIVE: a shooting pose, so the robot fires "
                        + "where it stands, with nothing to drive."), ANCHOR_START)
                .build();
    }

    // ---- 4. Safe: anchor start, no shooting, leave and park ----

    private static AutoRoute leavePark() {
        return toTheZoneAndPark(opening(LEAVE_PARK, ANCHOR_START,
                "Safe: no shooting, drive up the side corridor and park in the LOADING ZONE (the shooter is broken)",
                "THE BROKEN-SHOOTER FALLBACK. Use it when the shooter or the flywheel cannot be trusted: the robot never shoots, never uses the camera and picks nothing up. It stands "
                        + "where the basic route starts (front on the audience wall, in line with the HIVE), slides along the wall, goes up the left corridor and parks in the LOWER half "
                        + "of the LOADING ZONE, the same drive as the basic route. It is over in about 5 s. POINTS: LEAVE 3 + PARK 5 = 8; no HIVE tip. SPARE POLLEN: none, nothing is "
                        + "fired, so the robot keeps its 4 pre-loads (never more than 4 held, G407). WHAT CAN GO WRONG: it gives up the 20 points of the tip; it needs a working drive base and "
                        + "odometry (the Pinpoint). THE PARTNER: it may park in the upper half of the zone, and it may shoot the first tip itself.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, the middle of the robot over the HIVE's line (x "
                        + FieldGeometry.RED_HIVE_AXIS_X_IN + " in): the same start as the basic route. It is not used for a shot here; it is kept because this start is "
                        + "already checked and easy to place.")).build();
    }

    // ---- 5. Standard: anchor start, shoot 4, take the GARDEN, park with 4 ----

    private static AutoRoute gardenCarryPark() {
        return toTheZoneAndPark(takeTheGarden(firstVolley(opening(GARDEN_CARRY_PARK, ANCHOR_START,
                "Standard: shoot 4, take the 4 GARDEN POLLEN and park in the LOADING ZONE with them",
                "POLLEN FOR TELEOP. From the anchor start (front on the audience wall, in line with the HIVE) the robot fires the 4 pre-loads at once, drives 49 in along the "
                        + "wall to a spot in front of the GARDEN, drives straight in and takes all 4 of its POLLEN, goes up the left corridor and parks in the lower half of the LOADING ZONE holding them, so TELEOP starts with "
                        + "4 POLLEN loaded. POINTS: LEAVE 3 + PARK 5 + the tip 20 if the 4 shots land (3 can be enough) = 28; the GARDEN POLLEN score nothing in AUTO. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). "
                        + "It is over in about 17 s, so about 13 s are left: a slow GARDEN pick-up (the plan says " + oneDecimal(BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC) + " s) does not hurt. WHAT CAN GO WRONG: it "
                        + "does not shoot again, so a missed tip stays missed; if the feeder did stop in time the robot still holds 1 POLLEN and the intake must stop at 3 (never more "
                        + "than 4 held, G407). THE PARTNER: the GARDEN is ours alone; the partner may park in the upper half of the zone.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, in line with the HIVE: a shooting pose already. The turned start "
                        + "would save only about 0.3 s here, which is not worth the harder placement."), ANCHOR_START))).build();
    }

    // ---- 6. Standard: anchor start, shoot 4, take the GARDEN, wait ready ----

    private static AutoRoute gardenRefillReady() {
        return takeTheGarden(firstVolley(opening(GARDEN_REFILL_READY, ANCHOR_START,
                "Standard: shoot 4, take the 4 GARDEN POLLEN and wait 5 in off the wall at the shooting spot",
                "A LOADED ROBOT AT THE SHOOTING SPOT. The anchor start fires the 4 pre-loads, the robot takes the 4 GARDEN POLLEN and comes back to the spot it shot from, 5 in off the wall "
                        + "(still " + audienceStandoff(ANCHOR_START.x, SLIDE_Y, -90.0) + " in from the audience cell: still a shooting pose) and stops there: LEAVE, no PARK, no second volley in AUTO. At the start of TELEOP the robot is loaded "
                        + "and aimed: if the first volley did not tip the HIVE (the audience cell is still UP) the drivers can fire at once; if it did, the REAR cell is the UP one and they "
                        + "drive round. It is the same plan as the top-up routes without the AUTO volley, so it needs no camera in AUTO. POINTS: LEAVE 3 + the tip 20 if the 4 shots land "
                        + "(3 can be enough) = 23. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: it gives up the PARK (5) and the second chance in AUTO; the volley is not "
                        + "taken until TELEOP starts, after the 8 s pause in which no robot may move (G403). THE PARTNER: it may use the whole LOADING ZONE.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, in line with the HIVE: the same start as the basic route, "
                        + "a shooting pose, so the first volley needs no drive."), ANCHOR_START))
                .driveLinear(ANCHOR_START.x, SLIDE_Y, -90.0).label("back to the shot")
                .note("Back to the spot of the first volley but " + oneDecimal(SLIDE_Y - FRONT) + " in off the wall: the whole robot is more than 1.5 in off every wall (LEAVE), and the ball would leave " + audienceStandoff(ANCHOR_START.x, SLIDE_Y, -90.0) + " in from the "
                        + "audience cell's aim point, inside the " + bandText() + " band, straight at it.")
                .build();
    }

    // ---- 7. Aggressive: anchor start, shoot 4, GARDEN, top-up, step off ----

    private static AutoRoute gardenTopUpStepOff() {
        return topUp(takeTheGarden(firstVolley(opening(GARDEN_TOPUP_STEP_OFF, ANCHOR_START,
                "Aggressive: shoot 4, refill at the GARDEN, shoot again only if the HIVE did not tip, step off (no park)",
                "THE SECOND CHANCE WITHOUT THE LONG DRIVE. The anchor start (front on the audience wall in line with the HIVE, where the team saw the shot work) fires the 4 pre-loads at once. "
                        + "The robot then lines up in front of the GARDEN, drives straight in, takes its 4 POLLEN, comes BACK to the anchor pose and fires again at the audience cell, only if its camera still shows "
                        + "that cell UP (the first volley did not tip it). Then it steps 5 in off the wall and stops: it does NOT drive to the LOADING ZONE, so it is over at about 21 s, "
                        + "3 s earlier than the parking version, and it never has to share the zone. If the first volley DID tip, the robot sees the cell DOWN, skips the second volley "
                        + "and is done about 5 s sooner. With both volleys the chance of the tip goes from about 47 in 100 to about 95 in 100 (if 6 shots in 10 land and 3 are enough). POINTS: LEAVE 3 + "
                        + "the tip 20 = 23 (the PARK's 5 points are given up for time and for the zone; the second volley can only replace the first volley's tip, never add one). "
                        + "SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: with no camera, or on a bad read, the second volley is not fired; the GARDEN trip is 49 in "
                        + "each way. THE PARTNER: it may use the whole LOADING ZONE; it must NOT shoot into our audience cell in AUTO.",
                "Front edge ON the audience wall, facing it, in line with the HIVE: a shooting pose. Chosen because the SAME shot is used twice: the robot returns to this exact "
                        + "spot for the second volley, and it is the easiest start to place. The turned start would save about 1.1 s on the two trips."), ANCHOR_START)), ANCHOR_START)
                .driveConstant(CORRIDOR_X, SLIDE_Y, -90.0).label("off the wall")
                .note("Slides along the audience wall to " + oneDecimal(SLIDE_Y - FRONT) + " in off it and stops: LEAVE (the whole robot is more than 1.5 in off every wall).")
                .build();
    }

    // ---- 8. Aggressive: turned start, shoot 4, GARDEN, top-up, park ----

    private static AutoRoute gardenTopUpPark() {
        return gardenTopUpPark(TURNED_START);
    }

    /** The top-up route that parks, from any start that is a shooting pose (the catalog uses {@link #TURNED_START}). */
    static AutoRoute gardenTopUpPark(Pose2 start) {
        return toTheZoneAndPark(topUp(takeTheGarden(firstVolley(opening(GARDEN_TOPUP_PARK, start,
                "Aggressive: shoot 4, refill at the GARDEN, shoot again only if the HIVE did not tip, then park",
                "THE SECOND CHANCE, WITH THE PARK. Real teams land only about 6 shots in 10, so the first volley tips the HIVE less than half of the time (3 of 4 must land). This route "
                        + "plans the insurance and still parks: from the turned start it fires the 4 pre-loads, lines up in front of the GARDEN, drives straight in, takes its 4 POLLEN, comes back to the same pose and "
                        + "fires AGAIN at the audience cell, but only if the camera still shows that cell UP (the HIVE did not tip). Then it goes up the corridor and parks in the lower "
                        + "half of the LOADING ZONE. With both volleys the chance of the tip goes from about 47 in 100 to about 95 in 100 (if 6 shots in 10 land and 3 are enough). If the first volley DID tip, the "
                        + "robot sees the cell DOWN, skips the second volley and finishes about 5 s early. POINTS: LEAVE 3 + PARK 5 + the tip 20 = 28 (the second volley can only replace "
                        + "the first volley's tip, never add one). SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: it ends at about 24 s on the plan, the least "
                        + "time to spare of the routes with a park: a slow robot may not make it, and then the PARK is lost; no camera means no second volley. THE PARTNER: "
                        + "it must NOT shoot into our audience cell in AUTO; the upper half of the zone is free for it.",
                "A front corner ON the audience wall, turned 20 degrees clockwise, back toward the audience cell. Chosen because the robot comes back to it for the second volley: it is a "
                        + "shooting pose AND 13 in closer to the GARDEN than the anchor start, which saves about 1.0 s on the two trips to it, against the anchor start. "
                        + "The same pose is used twice, so the aim only has to be checked once. (On a route with only one trip the same start saves just 0.4 s, which is not worth "
                        + "the harder placement.)"), start)), start))
                .build();
    }

    // ---- 9. Advanced: anchor start, shoot 4, GARDEN, drive round to the rear cell and bank 4 ----

    private static AutoRoute rearBank() {
        return takeTheGarden(firstVolley(opening(REAR_BANK, ANCHOR_START,
                "Advanced: shoot 4, take the GARDEN, drive round the HIVE and shoot 4 into the cell that came up",
                "BANK FOR THE SECOND TIP. After our own tip the OTHER (rear) cell comes up and holds no NECTAR, so it needs 8 POLLEN (two volleys of 4); there is no time for both in "
                        + "AUTO, but the first 4 can be put in, so TELEOP needs only 4 more (POLLEN left in a cell are worth 2 each at the end of the match if nothing tips them). The robot "
                        + "fires the 4 pre-loads from the anchor start (the tip), takes the GARDEN's 4 POLLEN, drives up the left corridor and across above the HIVE to the REAR cell's "
                        + "shooting pose (" + rearStandoff(REAR_SHOT) + " in from it, a few degrees off its axis) and fires there ONLY after its camera has seen that cell UP and steady. It stops there, " + rearWallGapText() + " in off the rear wall, "
                        + "next to the rear FLOWER: TELEOP can fetch the other 4 from it. POINTS: LEAVE 3 + the tip 20 if the 4 first shots land (3 can be enough) = 23; the 4 banked POLLEN score "
                        + "nothing in AUTO. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: it works only if the first volley tipped the HIVE (about half of the time): "
                        + "otherwise the rear cell never comes up, the camera never sees it, and the robot just stands there with 4 POLLEN (use a top-up route if the tip matters more); "
                        + "it ends at about 24 s on the plan, with several seconds to spare; the PARK (5) does not fit: with it the route needs about 28 s. THE PARTNER: if the partner ALSO shoots into "
                        + "the rear cell, our 4 only help; keep out of its way in the corridor.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, in line with the HIVE: the same start as the basic route, "
                        + "a shooting pose. A start nearer the GARDEN saves only 0.3 s on this route, so the easy start is used."), ANCHOR_START))
                .driveConstant(CORRIDOR_X, 22.0, -90.0).label("along the wall")
                .note("From the spot in front of the GARDEN along the audience wall to the left corridor.")
                .driveReverseTangent(CORRIDOR_X, 112.0).label("up the left corridor")
                .note("Backwards up the left corridor, past the HIVE (the left edge " + oneDecimal(corridorGap()) + " in clear of its keep-out) and above it, out of the spill zone of the cell that tipped (it has been clear for a long time).")
                .driveLinear(REAR_SHOT.x, REAR_SHOT.y, REAR_SHOT.headingDegrees()).label("to the rear shot")
                .note("Across above the HIVE to the rear cell's shooting pose, turning to face the rear wall with the back toward the HIVE; the robot's left edge is " + rearPlateGapText() + " in clear of the rear-wall FLOWER's plate (x 44 to 50.3).")
                .shootUp(REAR_SHOT.x, REAR_SHOT.y, REAR_SHOT.headingDegrees(), 4)
                .note("THE BANK. After our own tip the REAR cell is the one that is UP, and it is empty, so these 4 POLLEN do not tip it (it needs 8): they wait in it for TELEOP. The robot "
                        + "fires ONLY after its camera has seen the rear cell UP and steady (0.5 s). With no camera, or if our first volley did not tip the HIVE (then the audience cell is "
                        + "still the UP one), the volley is skipped and the robot just stays here with the 4 POLLEN. From this pose the ball leaves " + rearStandoff(REAR_SHOT) + " in from the cell's aim point, a few degrees off "
                        + "its axis, and the robot ends " + rearWallGapText() + " in off the rear wall, so the LEAVE is kept.")
                .build();
    }
}
