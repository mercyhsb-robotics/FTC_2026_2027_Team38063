package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;

/**
 * The pieces of the routes where OUR robot shoots the first tip ({@link FirstTip#SELF}): the anchor start, the first volley and the
 * bank volley at the rear cell. The SELF TIP routes themselves are in {@link FlowerRoutes} (2026-12-16: every route shoots 4 or more,
 * so the shoot-and-park, GARDEN and HIDE routes were dropped). Partner-first routes are in {@link PartnerTipRoutes}.
 */
public final class SelfTipRoutes {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    /** SELF TIP with the GARDEN instead of the side-wall FLOWER: shoot 4, GARDEN 4, bank them at the rear cell, park. */
    public static final String GARDEN_BANK_PARK = "self_garden_bank_park";
    /**
     * The same with a GARDEN SWEEP (2026-12-18): the robot drives along the GARDEN row, its left side on the audience wall, instead of
     * straight at the wall. For a side-by-side field comparison with {@link #GARDEN_BANK_PARK}; the funnel (4 POLLEN past one wedge face)
     * is unproven.
     */
    public static final String GARDEN_SIDE_BANK_PARK = "self_garden_side_bank_park";

    // ---- starts and poses the routes share ----
    // Anchor start: front on the audience wall, centered on tile C1, 1 in beside the HIVE's line.
    // Keep every volley inside AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG of the cell direction: the validator does not check it.

    /** Front edge (wedge tips) on the audience wall, centered on tile C1. A shooting pose (40.1 in from the aim point): no drive before the volley. */
    static final Pose2 ANCHOR_START = Pose2.ofDegrees(TileGrid.centerX(2), FRONT, -90.0);
    /**
     * Gap (in) from the front (wedge tips) to the rear wall at {@link #REAR_SHOT} (user 2026-12-18, "in between distance": was 4.7, which
     * put the ball exit only 35.5 in from the aim point; 1.5 like the WATER BEARS spot gives 38.7 in, the closest to the 39 in benchmark
     * that keeps route 1 with its rear FLOWER collect inside 30 s with the park guard's spare; 1.2 would give 39.0 with less wall room).
     */
    static final double REAR_SHOT_WALL_GAP_IN = 1.5;
    /**
     * Shooting pose at the rear cell: back toward it, about 38.7 in from the aim point, a few degrees off its axis, clear of the rear FLOWER,
     * the front {@link #REAR_SHOT_WALL_GAP_IN} off the rear wall. x 60.3 (2026-12-18, was 60.2): the left side clears the rear FLOWER
     * plate's keep-out (0.55 in to spare) now that the shot is nearer the rear wall, and the whole robot stays 0.5 in or more left of the
     * center line, also while it still turns on the rise into the shot (route 1 in the simulation) and drives away (AUTO sides).
     * No route shoots at the rear cell from the LOADING ZONE: its opening is seen edge-on there.
     */
    static final Pose2 REAR_SHOT = Pose2.ofDegrees(60.3, FieldGeometry.SIZE_IN - FRONT - REAR_SHOT_WALL_GAP_IN, 90.0);

    /**
     * Robot x (in) at the GARDEN: the side bumper ON the red wall (FIXED 2026-12-18, was 9.3 = 0.3 in off it: on the field the robot
     * stopped 1-2 in off and the wall-side wedge hit the corner POLLEN). The pick-up slides onto the wall from the line-up first (the
     * seat, Auto.GARDEN_SEAT_*), so the wall-side wedge tip is outboard of the corner POLLEN and funnels it in. Used by the start shortcuts.
     */
    static final double GARDEN_ROBOT_X = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    /** Robot y (in) at the GARDEN pick-up: the wedge tips GARDEN_FRONT_GAP_IN off the audience wall. */
    private static final double GARDEN_ROBOT_Y = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
    /** Robot y (in) of the line-up in front of the GARDEN: the pick-up backed off INTAKE_LINEUP_STANDOFF_IN. */
    static final double GARDEN_LINEUP_Y = GARDEN_ROBOT_Y + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
    /** Y (in) of the leg along the audience wall from the GARDEN to the corridor. */
    static final double GARDEN_EXIT_Y = 22.0;
    /** GARDEN SWEEP pick-up (in): the wedge tips GARDEN_FRONT_GAP_IN off the red wall, the left bumper on the audience wall, heading 180. */
    static final double GARDEN_SWEEP_ROBOT_X = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
    static final double GARDEN_SWEEP_ROBOT_Y = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    /** GARDEN SWEEP line-up x (in): the pick-up backed off Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN along the row. */
    static final double GARDEN_SWEEP_LINEUP_X = GARDEN_SWEEP_ROBOT_X + BioBuzzConstants.Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN;
    /** Route 10: control point (in) of the curve from the first volley to the GARDEN SWEEP line-up: it turns clear of the wall first. */
    private static final double SWEEP_LINEUP_VIA_X = 34.0;
    private static final double SWEEP_LINEUP_VIA_Y = 20.0;
    /** Route 10: the leg from the sweep line-up to the bottom of the corridor keeps heading 180 to this share (0-1), so it leaves the wall before it turns. */
    private static final double SWEEP_EXIT_SQUARE_TO = 0.3;
    /** Control points (in) of the one curve from the bottom of the left corridor up to the rear shot: x of the corridor, then low and high y. */
    private static final double CORRIDOR_EXIT_X = 24.0;
    private static final double CORRIDOR_EXIT_LOW_Y = 104.0;
    private static final double CORRIDOR_EXIT_HIGH_Y = 122.0;
    /** The curve rises into the rear shot from this y (in), straight up, past the rear FLOWER plate. */
    private static final double REAR_SHOT_RISE_Y = 116.0;
    /** The half turn on that curve starts at and is done by these shares (0-1) of the leg. */
    private static final double REAR_TURN_START_AT = 0.35;
    private static final double REAR_TURN_DONE_AT = 0.75;
    /** The curve ends this far (deg) past the shot heading so its half turn goes the way the front swings past the red wall. */
    private static final double REAR_TURN_PIN_DEG = 0.1;
    /** The middle of the 4 GARDEN POLLEN (they lie along the audience wall). */
    static final double GARDEN_TARGET_X = (FieldGeometry.RED_GARDEN_POLLEN_X_IN[0]
            + FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]) / 2.0;
    /** Left corridor: robot center x (in); facing the audience, its left edge is 3.9 in clear of the HIVE keep-out (x 42.94). */
    static final double CORRIDOR_X = 30.0;
    /** Y (in) the robot drops to below the rear shot before it curves to the LOADING ZONE (clear of the rear FLOWER). */
    private static final double REAR_EXIT_Y = 112.0;
    /** The leg from the rear shot to the zone keeps the shot heading to this share (0-1) of the leg, so it drops square away from the rear FLOWER. */
    private static final double REAR_EXIT_SQUARE_TO = 0.2;

    private SelfTipRoutes() {
    }

    // ---- numbers the texts quote, computed from the constants ----

    /** Distance in inches (one decimal) from the ball exit of the robot at this pose to the aim point of the REAR cell. */
    private static String rearStandoff(Pose2 p) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(Side.REAR);
        return String.format(Locale.ROOT, "%.1f", RouteShotGeometry.standoff(p, cell));
    }

    /** Gap in inches (one decimal) between the left edge of the robot at {@link #REAR_SHOT} and the rear-wall FLOWER plate. */
    static String rearPlateGapText() {
        double plateRight = FieldGeometry.FLOWER_CENTERS_IN[1][0] + FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        return String.format(Locale.ROOT, "%.1f", (REAR_SHOT.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - plateRight);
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
                        + "on this step, and it is fine. The robot fires from where it was put, with no drive first. Our AUTO shots all "
                        + "landed when measured (2026-12-15), so the plan counts on this tip; a miss costs it.");
    }

    /** Spare time (s) a bank volley must leave inside the time budget; a bigger volley that leaves less is not planned. */
    static final double BANK_SPARE_SEC = 0.0;

    /** A route with a bank volley of {@code shots} POLLEN at the rear cell (the rest stay in the robot). */
    interface Bank {
        AutoRoute build(int shots);
    }

    /**
     * POLLEN the bank volley fires: the first of {@code tries} whose route still ends {@link #BANK_SPARE_SEC} or more inside the time
     * budget; the last one if none does (the validator then says why).
     */
    static int bankShots(Bank bank, int... tries) {
        for (int n : tries) {
            if (bank.build(n).analyze().totalSeconds() <= RouteAnalysis.timeBudgetSec() - BANK_SPARE_SEC + 1e-9) {
                return n;
            }
        }
        return tries[tries.length - 1];
    }

    /**
     * From the bottom of the left corridor ({@link #CORRIDOR_X}, {@link #GARDEN_EXIT_Y}, facing the audience wall) one curve with no stop
     * up the corridor, across above the HIVE and up into {@link #REAR_SHOT} (2026-12-18: was "up the left corridor" backwards, a stop and
     * a half turn in place; routes 2 and 10 share this exit so their side-by-side comparison is fair).
     */
    static AutoRoute.Builder upTheCorridorToTheRearShot(AutoRoute.Builder b) {
        Pose2 shot = REAR_SHOT;
        return b.driveLinear(shot.x, shot.y, shot.headingDegrees() + REAR_TURN_PIN_DEG)
                .via(CORRIDOR_EXIT_X, CORRIDOR_EXIT_LOW_Y).via(CORRIDOR_EXIT_X, CORRIDOR_EXIT_HIGH_Y).via(shot.x, REAR_SHOT_RISE_Y).via(shot.x, REAR_SHOT_RISE_Y)
                .rotationTarget(REAR_TURN_START_AT, -90.0).rotationTarget(REAR_TURN_DONE_AT, shot.headingDegrees() + REAR_TURN_PIN_DEG)
                .label("up the corridor to the rear shot")
                .note("One curve with no stop: backwards up the left corridor beside the HIVE, across above it and up into the rear cell's shooting pose, "
                        + "turning a half turn on the way (front past the red wall, away from the HIVE) so it ends facing the rear wall with the back toward "
                        + "the HIVE. It rises into the shot only once the robot is past the rear FLOWER plate. The flywheel spins up on the way.");
    }

    /** True if the route ends inside the time budget with BANK_SPARE_SEC to spare. */
    static boolean fits(AutoRoute route) {
        return route.analyze().totalSeconds() <= RouteAnalysis.timeBudgetSec() - BANK_SPARE_SEC + 1e-9;
    }

    /** "fires all 4" or "fires 3 and keeps 1 for TELEOP": the bank volley in words. */
    static String bankWords(int shots, int held) {
        return shots >= held ? "fires all " + held : "fires " + shots + " and keeps " + (held - shots) + " for TELEOP (all " + held + " do not fit in the time)";
    }

    /** The bank volley of {@code shots} at {@link #REAR_SHOT} while holding {@code held} (camera-gated: only after the camera has seen the rear cell UP and steady). */
    static AutoRoute.Builder rearBankVolley(AutoRoute.Builder b, int shots, int held) {
        return b.shootUp(REAR_SHOT.x, REAR_SHOT.y, REAR_SHOT.headingDegrees(), shots)
                .note("THE BANK. After our own tip the REAR cell is the one that is UP, and it is empty, so these " + shots + " POLLEN do not tip it (it needs 8): they wait in it for TELEOP. "
                        + "The robot holds " + held + " and " + bankWords(shots, held) + ". It fires ONLY after its camera has seen the rear cell UP and steady (0.5 s). With no camera, or if our first volley did not tip the HIVE (then the audience cell is "
                        + "still the UP one), the volley is skipped and the robot just stays here with the " + held + " POLLEN. From this pose the ball leaves " + rearStandoff(REAR_SHOT) + " in from the cell's aim point, a few degrees off "
                        + "its axis.");
    }

    /** After the bank: one curved drive down and round the top of the HIVE keep-out to {@code park}, then park. */
    static AutoRoute.Builder parkAfterTheRearBank(AutoRoute.Builder b, Pose2 park, String parkNote) {
        return b.driveLinear(park.x, park.y, park.headingDegrees()).via(REAR_SHOT.x, REAR_EXIT_Y).via(REAR_SHOT.x, REAR_EXIT_Y)
                .rotationTarget(REAR_EXIT_SQUARE_TO, REAR_SHOT.headingDegrees()).label("to the zone")
                .note("One curved leg: first straight down, away from the rear FLOWER, then round the top of the HIVE keep-out into the LOADING ZONE, turning to the park heading on the way.")
                .park(park.x, park.y, park.headingDegrees())
                .note(parkNote);
    }

    // ---- SELF TIP with the GARDEN: shoot 4 (first tip), take the 4 GARDEN POLLEN, bank them at the rear cell, park ----

    /** The SELF TIP GARDEN routes, written for RED (BLUE is the half turn), parking at the {@code side} end of the LOADING ZONE. */
    public static List<AutoRoute> routes(ParkSide side) {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(gardenBank(side, false));
        routes.add(gardenBank(side, true));
        return routes;
    }

    /**
     * The GARDEN SWEEP pick-up from its line-up ({@link #GARDEN_SWEEP_LINEUP_X}, {@link #GARDEN_SWEEP_ROBOT_Y}, heading 180, RED): seat the
     * left bumper on the audience wall, sweep along the row toward the red wall, wiggle, back out along the row.
     */
    static AutoRoute.Builder sweepTheGarden(AutoRoute.Builder b, boolean skipIfNoTip) {
        b.intakeGarden(GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, GARDEN_SWEEP_ROBOT_X, GARDEN_SWEEP_ROBOT_Y, 180.0,
                        BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                .note("GARDEN SWEEP (unproven: compare it with the straight-on GARDEN routes on the field). The 4 GARDEN POLLEN lie in a row along "
                        + "the audience wall. First the robot slides sideways onto the audience wall, slowly, until it is stopped against it (at most "
                        + oneDecimal(BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC) + " s), and resets its odometry y there. Then it drives ALONG the row "
                        + "toward the red wall, slowly (" + Math.round(BioBuzzConstants.Auto.GARDEN_SIDE_SPEED_FRACTION * 100.0) + "% of full speed), intake on, "
                        + "the left bumper pressing lightly on the audience wall, until the wedge tips are " + oneDecimal(BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN)
                        + " in from the red wall." + gardenWiggleWords() + " Then it backs straight out along the row. The POLLEN centers are "
                        + oneDecimal(GARDEN_SWEEP_ROBOT_Y - FieldGeometry.RED_GARDEN_POLLEN_Y_IN) + " in left of the robot's middle: the left wedge's face must "
                        + "funnel all 4 into the intake (VERIFY on the field). It never holds more than 4 (G407).");
        if (skipIfNoTip) {
            b.skippedOnGiveUp();
        }
        return b;
    }

    /** "WIGGLES once ..." for the GARDEN pick-up, from Auto.GARDEN_WIGGLE_COUNT and GARDEN_WIGGLE_BACK_IN. */
    static String gardenWiggleWords() {
        int n = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
        double back = Math.min(BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
        String wait = oneDecimal(BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC);
        if (n <= 0 || back <= 0.0) {
            return " At the wall it waits " + wait + " s with the intake on.";
        }
        return " At the wall it waits " + wait + " s, then WIGGLES " + (n == 1 ? "once" : n + " times") + ", intake on: backs up " + oneDecimal(back)
                + " in and drives in again until it hits the wall, and waits " + wait + " s again, to knock the POLLEN off the wall into the intake.";
    }

    /** Lines up in front of the GARDEN, drives straight in and takes its POLLEN (the wedges funnel the corner one in). */
    static AutoRoute.Builder takeTheGarden(AutoRoute.Builder b) {
        return takeTheGarden(b, false);
    }

    /** As {@link #takeTheGarden(AutoRoute.Builder)}; {@code skipIfNoTip}: both steps are skipped when no tip is seen ({@link AutoRoute.Builder#skippedOnGiveUp()}). */
    static AutoRoute.Builder takeTheGarden(AutoRoute.Builder b, boolean skipIfNoTip) {
        b.driveConstant(GARDEN_ROBOT_X, GARDEN_LINEUP_Y, -90.0).label("line up in front of the GARDEN")
                .note("Drives to the spot IN FRONT of the GARDEN, facing the audience wall with the intake toward it, the side bumper at the red wall: "
                        + "the front edge stops " + oneDecimal(GARDEN_LINEUP_Y - FRONT) + " in off the wall, above the POLLEN, so nothing touches them yet.");
        if (skipIfNoTip) {
            b.skippedOnGiveUp();
        }
        return pickUpTheGarden(b, skipIfNoTip);
    }

    /** The GARDEN pick-up from the spot in front of it ({@link #GARDEN_ROBOT_X}, {@link #GARDEN_LINEUP_Y}, facing the audience wall). */
    static AutoRoute.Builder pickUpTheGarden(AutoRoute.Builder b, boolean skipIfNoTip) {
        b.intakeGarden(GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, GARDEN_ROBOT_X, GARDEN_ROBOT_Y, -90.0,
                        BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                .note("The 4 GARDEN POLLEN lie in a row along the wall. First the robot slides sideways onto the red wall, slowly, until it is stopped "
                        + "against it (at most " + oneDecimal(BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC) + " s), and resets its odometry x there. "
                        + "Then it drives STRAIGHT in, slowly, intake on, the side bumper pressing lightly on the red wall, until the wedge tips are "
                        + oneDecimal(BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN) + " in from the wall." + gardenWiggleWords()
                        + " Then it backs straight out to the spot in front (never sideways across the row). With the side bumper on the red wall the wall-side "
                        + "wedge tip is " + oneDecimal(FieldGeometry.RED_GARDEN_POLLEN_X_IN[0] - (GARDEN_ROBOT_X - BioBuzzConstants.Robot.WEDGE_OUTER_SIDE_IN))
                        + " in outboard of the corner POLLEN's center, so it pushes that POLLEN in too (VERIFY on the field). It never holds more than 4 (G407).");
        if (skipIfNoTip) {
            b.skippedOnGiveUp();
        }
        return b;
    }

    private static AutoRoute gardenBank(final ParkSide side, final boolean sweep) {
        final int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        // the rear volley only if the whole route still ends inside the time budget with spare; else it parks holding them
        int shots = bankShots(new Bank() {
            @Override
            public AutoRoute build(int n) {
                return gardenBank(side, n, "", sweep);
            }
        }, held, 0);
        double sec = gardenBank(side, shots, "", sweep).analyze().totalSeconds();
        String description = (sweep
                ? "THE GARDEN SWEEP BANK: route 2 with a GARDEN SWEEP, for a side-by-side field comparison with route 2 (the same start, volley, "
                        + "corridor curve, bank and park; only the pick-up differs). The robot drives ALONG the GARDEN row, its left side on the audience "
                        + "wall, so the left wedge's face must funnel all 4 POLLEN into the intake: UNPROVEN, try it on the practice field before a match. "
                        + "From the anchor start the robot fires the 4 pre-loads (the first tip), drives to the GARDEN's line-up "
                        + oneDecimal(BioBuzzConstants.Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN) + " in out from the red wall, sweeps up its "
                : "THE GARDEN BANK: route 1 with the GARDEN instead of our side-wall FLOWER (use it when the partner wants that FLOWER). "
                        + "From the anchor start the robot fires the 4 pre-loads (the first tip), drives along the audience wall to the GARDEN, takes its ")
                + held + " POLLEN, goes up the left corridor and across above the HIVE to the REAR cell's shooting pose ("
                + rearStandoff(REAR_SHOT) + " in from it) and "
                + (shots > 0 ? bankWords(shots, held) + " there ONLY after its camera has seen that cell UP and steady (our tip brought it up; it is empty, so they do not tip it: "
                        + "a bank for the second tip, 8 with a partner's 4). With no camera, or if our first volley did not tip the HIVE, the volley is skipped and the robot keeps them. "
                        : "keeps them for TELEOP: a volley there does not fit in the time budget. ")
                + "Then one curved drive takes it to the " + side.zoneEnd + " of the LOADING ZONE, where it parks. "
                + "POINTS: LEAVE 3 + PARK 5 + the tip 20 if the volley tips the HIVE = 28; the banked POLLEN score nothing in AUTO. "
                + "It ends at about " + String.format(Locale.ROOT, "%.0f", sec) + " s on the plan. THE PARTNER: it uses the GARDEN, the left corridor and the rear cell; "
                + "both FLOWERs stay free. WHAT TO WATCH: all 4 GARDEN POLLEN come in (the corner one too)"
                + (sweep ? "; how many come in compared with route 2, and that the left bumper stays on the audience wall during the sweep." : ".");
        return gardenBank(side, shots, description, sweep);
    }

    private static AutoRoute gardenBank(ParkSide side, int shots, String description, boolean sweep) {
        Pose2 s = ANCHOR_START;
        Pose2 park = ParkPoses.at(side, ParkPoses.LOW_FACING_WALL);
        int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        AutoRoute.Builder opening = firstVolley(opening(sweep ? GARDEN_SIDE_BANK_PARK : GARDEN_BANK_PARK, s,
                "SELF TIP: shoot 4 (first tip), " + (sweep ? "sweep" : "take") + " the 4 GARDEN POLLEN"
                        + (shots > 0 ? ", shoot them into the cell that came up" : "") + ", park",
                description,
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the anchor start, "
                        + "a shooting pose, so the first volley needs no drive."), s);
        AutoRoute.Builder b;
        if (sweep) {
            b = sweepTheGarden(opening.driveLinear(GARDEN_SWEEP_LINEUP_X, GARDEN_SWEEP_ROBOT_Y, 180.0).via(SWEEP_LINEUP_VIA_X, SWEEP_LINEUP_VIA_Y)
                    .label("line up for the GARDEN sweep")
                    .note("Off the audience wall and round to the GARDEN SWEEP line-up: facing the red wall, the left bumper at the audience wall, the wedge "
                            + "tips " + oneDecimal(GARDEN_SWEEP_LINEUP_X - FRONT - (FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]
                            + FieldGeometry.POLLEN_DIAMETER_IN / 2.0)) + " in short of the row's far end, so nothing touches the POLLEN yet."), false);
            b.driveLinear(CORRIDOR_X, GARDEN_EXIT_Y, -90.0).rotationTarget(SWEEP_EXIT_SQUARE_TO, 180.0).label("off the wall")
                    .note("Off the audience wall to the bottom of the left corridor, turning a quarter turn to face the audience wall once it is clear of "
                            + "the wall (the same corridor curve as route 2 starts there).");
        } else {
            b = takeTheGarden(opening);
            b.driveConstant(CORRIDOR_X, GARDEN_EXIT_Y, -90.0).label("along the wall")
                    .note("From the spot in front of the GARDEN along the audience wall to the bottom of the left corridor, still facing the wall.");
        }
        upTheCorridorToTheRearShot(b);
        if (shots > 0) {
            rearBankVolley(b, shots, held);
        }
        return parkAfterTheRearBank(b, park, "Parks at the " + side.zoneEnd + " of the LOADING ZONE (" + side.label + " for the drive team), front toward the red wall, "
                + oneDecimal(park.x - FRONT) + " in off it so the LEAVE is kept (QA21). The " + side.other().zoneEnd + " of the zone stays free for the partner.").build();
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }
}
