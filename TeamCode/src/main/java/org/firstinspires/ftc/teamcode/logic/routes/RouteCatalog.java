package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * Every auto route as data, written once for RED ({@link AutoRoute#forAlliance} gives BLUE): the five here, {@link SelfTipRoutes}
 * (WE shoot the first tip), {@link PartnerTipRoutes}, then {@link TestRoutes}. To add one: add it to {@link #build()}, run {@code tools/render-autos.sh}.
 */
public final class RouteCatalog {
    /** Center of rotation to a wall the FRONT edge touches, in (robot facing the wall). */
    private static final double FRONT_ON_WALL_IN = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /** Y (in) of the line-up pose in front of the GARDEN: front edge 0.8 in off the wall at the pick-up, backed off the standoff. */
    private static final double GARDEN_LINEUP_Y = FRONT_ON_WALL_IN + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
    /** The first-tip rule in words (3 NECTAR are staged in the UP cell). */
    private static final String FOUR_TIP = "3 POLLEN can tip it and 4 make it reliable";

    public static final String RED_B1 = "red_b1";
    public static final String RED_C1 = "red_c1";
    public static final String RED_LEAVE_PARK = "red_leave_park";
    public static final String WALL_SHOOT_PARK = "wall_shoot_park";
    public static final String GARDEN_CYCLE = "garden_cycle";

    private static final List<AutoRoute> ALL = Collections.unmodifiableList(build());

    private RouteCatalog() {
    }

    /** All routes, in a stable order, authored in the RED frame. */
    public static List<AutoRoute> all() {
        return ALL;
    }

    /** The route with this id; throws IllegalArgumentException (naming the known ids) if there is none. */
    public static AutoRoute byId(String id) {
        for (AutoRoute r : ALL) {
            if (r.id().equals(id)) {
                return r;
            }
        }
        List<String> ids = new ArrayList<String>();
        for (AutoRoute r : ALL) {
            ids.add(r.id());
        }
        throw new IllegalArgumentException("no auto route with id '" + id + "'; known ids: " + ids);
    }

    private static List<AutoRoute> build() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();

        // Fixed-time volley from tile B1 (a first hand-written auto; refused: its turn swings through the wall)
        routes.add(AutoRoute.builder(RED_B1)
                .title("Shoot 4 for a fixed time, then along the side wall to the LOADING ZONE (do not run)")
                .description("Starts in tile B1, turns to -115 deg and fires the 4 "
                        + "pre-loads at the UP cell, waits for the launcher, then drives backwards up the left corridor "
                        + "to (35.8, 90) and sideways to (12, 90), ending partly in the red LOADING ZONE. With the staged NECTAR, " + FOUR_TIP + ", "
                        + "but it feeds for a fixed time and cannot stop, so a POLLEN after the tip goes into a cell that is already tipping. "
                        + "Its turn at the start swings through the audience wall and its corridor leg clips the HIVE keep-out: the validator says so. "
                        + "Kept as an example the picker refuses.")
                .startTile("B1")
                .start(35.0, 9.2, -90)
                    .note(oldStartNote("audience", 9.2))
                .shootUp(35.0, 9.2, -115, 4).launchSeconds(5.0)
                    .note("A timed volley: turn to -115 deg, then feed for a fixed 5 s. The model charges only the 5 s, not the "
                            + "flywheel spin-up before it (about 1.9 s), so the real tip and finish times are about that much later than shown.")
                .waitSeconds(4.5)
                    .note("Waits 4.5 s more with the launcher on: 9.5 s of volley in total.")
                .driveReverseTangent(35.8, 90, -90).label("path1")
                    .note("Drives backwards (shooter first) up the left corridor.")
                .driveReverseTangent(12, 90, 0).label("path2")
                    .note("Drives backwards toward -x, so the robot ends facing +x (0 deg) without a separate turn.")
                .park(12, 90, 0)
                    .note(String.format(Locale.ROOT, "This pose is the red LOADING ZONE corner: it overlaps the zone "
                            + "by %.1f in (the robot reaches %.2f in to its left, y %.1f; the zone, taken from the CAD tape, starts at y %.2f), "
                            + "deep enough for PARK.",
                            parkDepth(12, 90, 0), BioBuzzConstants.Robot.LEFT_EXTENT_IN, 90 + BioBuzzConstants.Robot.LEFT_EXTENT_IN,
                            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN))
                .build());

        // Fixed-time volley from tile C1 (a first hand-written auto; refused: it drives through the HIVE)
        routes.add(AutoRoute.builder(RED_C1)
                .title("Shoot 4 for a fixed time, then through the HIVE to the LOADING ZONE (do not run)")
                .description("Starts in tile C1 with the back toward the UP cell, "
                        + "fires the 4 pre-loads, waits, then drives (58, 9.2) -> (62, 118.1) -> (58, 118.1) -> (12, 118.1), "
                        + "all backwards. The first leg is a straight line through the HIVE footprint. With the staged NECTAR, " + FOUR_TIP + ", "
                        + "but it feeds for a fixed time and cannot stop, so a POLLEN after the tip goes into a cell that is already tipping: "
                        + "the validator says so. Kept as an example the picker refuses.")
                .startTile("C1")
                .start(58.0, 9.2, -90)
                    .note(oldStartNote("audience", 9.2))
                .shootUp(58.0, 9.2, -90, 4).launchSeconds(5.0)
                    .note("A timed volley: feed for a fixed 5 s. The model does not charge the flywheel spin-up before it "
                            + "(about 1.9 s), so the real times are later than shown.")
                .waitSeconds(4.5)
                    .note("Waits 4.5 s more with the launcher on.")
                .driveReverseTangent(62.0, 118.1, -90).label("path1")
                    .note("Drives backwards in a straight line across the HIVE frame footprint.")
                .driveReverseTangent(58.0, 118.1, -90).label("path2")
                    .note("4 in long: the robot has to turn about 90 deg inside it (reverse tangent now points to +x).")
                .driveReverseTangent(12.0, 118.1, -90).label("path3")
                    .note("Drives backwards toward -x, so the robot ends facing 0 deg.")
                .park(12.0, 118.1, 0)
                    .note(String.format(Locale.ROOT, "This pose overlaps the red LOADING ZONE by %s in (the back edge is %.3f in behind the center of rotation; the zone ends at y 117.27).",
                            parkSizes(12.0, 118.1, 0), BioBuzzConstants.Robot.REAR_EXTENT_IN))
                .build());

        // Leave and park from tile A3, no shooting (a first hand-written auto; valid with the measured robot)
        routes.add(AutoRoute.builder(RED_LEAVE_PARK)
                .title("Leave the wall and park (no shooting)")
                .description("Starts on the left wall in tile A3 facing 180 deg, "
                        + "drives to (24.86, 83.62) turning to 135 deg, then to (16, 91.5): LEAVE and a PARK with only a corner in the zone. "
                        + "The 4 pre-loads are never fired. Its old start number is legal with the measured robot, so it passes the validator.")
                .startTile("A3")
                .start(9.2112, 70.2702, 180)
                    .note(oldStartNote("red", 9.2112))
                .driveLinear(24.8608, 83.6152, 135).label("path1")
                    .note("Straight line; the heading turns evenly from 180 to 135 deg.")
                .driveLinear(16.0, 91.5, 135).label("path2")
                    .note("Straight line; the heading stays 135 deg.")
                .park(16.0, 91.5, 135)
                    .note(String.format(Locale.ROOT, "Only a corner of the robot reaches the LOADING ZONE, %.1f in deep.",
                            parkDepth(16.0, 91.5, 135)))
                .build());

        // demonstration routes (both pass the validator)
        routes.add(AutoRoute.builder(WALL_SHOOT_PARK)
                .title("Shoot 4 from the start wall (tips the HIVE), side corridor to the LOADING ZONE, park")
                .description("Starts in tile C1, fires the 4 pre-loads at the UP cell from the standoff pose the solver "
                        + "picks, then drives out through the left corridor (x < 43, clear of the HIVE frame keep-out) and "
                        + "parks deep inside the red LOADING ZONE. With the 3 NECTAR already in the UP cell, " + FOUR_TIP + " "
                        + "(3 NECTAR + 3 POLLEN tip only if the NECTAR sit right), so the plan fires all 4. "
                        + "If the 3rd POLLEN already tips it, the camera sees that only about 0.85 s after it lands, so the 4th is probably launched into the cell "
                        + "while it swings down and is spent (the validator says so; measure the real time on day one). The route "
                        + "claims LEAVE 3 + PARK 5 + our TIP 20: it parks standing about 3.3 in off the red wall, because a robot that "
                        + "touches ANY wall at the end of AUTO, the one inside the LOADING ZONE too, loses its LEAVE (QA21).")
                .startTile("C1")
                .start(58.0, FRONT_ON_WALL_IN, -90)
                    .note("Front edge ON the audience wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out). Place the robot with the "
                            + "wheel tips touching the wall and the middle of the robot over tile C1.")
                .shootUp(4)
                    .note("AUTO pose: the solver picks the spot nearest to where the robot stands, so from this start it fires from (almost) the start, "
                            + "about 39 in from the cell; the diagram shows the nominal pose (" + String.format(Locale.ROOT, "%.0f", AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN)
                            + " in). "
                            + "With the 3 staged NECTAR, " + FOUR_TIP + ": one volley is the first tip, and the 4th "
                            + "pre-load is what makes it reliable (the camera cannot stop the feeder before the 4th is launched, so it "
                            + "is probably spent).")
                .driveConstant(30.0, 14.8, -90.0).label("along the wall")
                    .note(String.format(Locale.ROOT, "Slides sideways along the audience wall, STAYING LOW and keeping the front toward the wall (at the nominal shooting pose "
                            + "the center is %.1f in from the wall, only %.1f in more than the %.1f in a robot needs to turn on the spot there). ",
                            nominalAudienceY(), nominalAudienceY() - Footprint.circumscribedRadiusIn(), Footprint.circumscribedRadiusIn())
                            + "Staying low matters for the tip: what falls out of the tipped cell lands up to 40 in out from the HIVE's middle line, "
                            + String.format(Locale.ROOT, "and the robot's rear edge (14.8 + %.2f = %.1f in from the wall) is %.1f in out, so it is clear of the spill (G409) ",
                                    BioBuzzConstants.Robot.REAR_EXTENT_IN, 14.8 + BioBuzzConstants.Robot.REAR_EXTENT_IN, FieldGeometry.CENTER_IN - 14.8 - BioBuzzConstants.Robot.REAR_EXTENT_IN)
                            + "until it is beside the cell, where it turns up the corridor.")
                .driveReverseTangent(30.0, 100.0).label("corridor")
                    .note("Straight up the left corridor, backwards (the shooter end first), 12.9 in (center to keep-out) clear of the HIVE frame "
                            + "keep-out at x 42.94 and clear of the spill zone (x 41.39 and more) beside it.")
                .driveLinear(12.0, 108.0, 0.0).label("to zone")
                    .note("Turns to face +x while sliding into the zone.")
                .park(12.0, 108.0, 0.0)
                .build());

        routes.add(AutoRoute.builder(GARDEN_CYCLE)
                .title("Shoot 4 (tips the HIVE), take 3 GARDEN POLLEN, step off the wall")
                .description("Starts in tile B1 and fires the 4 pre-loads at the UP cell. With the 3 NECTAR already in that "
                        + "cell " + FOUR_TIP + " (+20); if the 3rd already tips it, the camera sees that only about 0.85 s after it lands, so the 4th "
                        + "is probably launched into the swinging cell and spent. After a "
                        + "tip the UP cell is on the OTHER side of the HIVE, about 170 in of driving away around it, and it holds no NECTAR, "
                        + "so it needs 8 POLLEN (no spare is planned for an empty cell): far more than this route can carry there. So the route does not shoot "
                        + "again: it sweeps up 3 of the 4 POLLEN of the red GARDEN along the audience wall (the robot holds 0 + 3 = 3; "
                        + "if the feeder does stop in time it holds 1 + 3 = 4, the most it may hold, G407, so never take a 4th) to carry "
                        + "into TELEOP and steps off the wall. LEAVE 3 + our TIP 20.")
                .startTile("B1")
                .start(35.0, FRONT_ON_WALL_IN, -90)
                    .note("Front edge ON the audience wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out). Place the robot with the "
                            + "wheel tips touching the wall and the middle of the robot over tile B1.")
                .shootUp(4)
                    .note("AUTO pose: the solver drives from B1 to the nearest spot it allows, up to " + String.format(Locale.ROOT, "%.0f",
                            AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG) + " degrees off the cell's center line (from B1 about 25); the diagram shows the "
                            + "nominal pose in front of the cell. The 3 staged "
                            + "NECTAR plus 4 POLLEN tip the HIVE reliably (3 can be enough, then the 4th is probably spent: the feeder stops only "
                            + "about 0.85 s after the tip); the REAR cell is the UP one from now on.")
                .driveConstant(9.0, GARDEN_LINEUP_Y, -90).label("line up in front of the GARDEN")
                    .note("Drives to the spot IN FRONT of the GARDEN with the intake facing the wall: the front edge stops " + String.format(Locale.ROOT, "%.1f", GARDEN_LINEUP_Y - FRONT_ON_WALL_IN)
                            + " in off the wall, well above the 2.8 in POLLEN. The robot's side edge is only " + String.format(Locale.ROOT, "%.1f", 9.0 - BioBuzzConstants.Robot.LEFT_EXTENT_IN) + " in from the red wall here and "
                            + "in the GARDEN (by design, so that the wheel can reach the POLLEN): touching a wall is legal, but a heading error of about half a degree would press a corner into it.")
                .intakeGarden(5.7, 1.4, 9.0, FRONT_ON_WALL_IN + 0.8, -90, 3)
                    .note("Drives STRAIGHT in, slowly, with the intake already on, until the front edge is 0.8 in from the wall, on the row of POLLEN (x 0..12), then backs "
                            + "straight out to the spot in front (never sideways across the row: that knocks the POLLEN away). "
                            + "NOT MEASURED YET (day one): at this pose a flat wheel disc sits over two GARDEN POLLEN (its middle is 1.6 to 1.7 in from them, and a wheel and a POLLEN "
                            + "need 2.8 in between their middles), so which 3 of the 4 are taken, the +3 and the " + String.format(Locale.ROOT, "%.1f", BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC) + " s are placeholders until the intake is tried on the real GARDEN. "
                            + "The 4 GARDEN POLLEN lie along the wall at x 1.40, 4.29, 7.18 and 10.07 (CAD). The robot holds 0 (the spare "
                            + "pre-load was probably spent) or 1 (the feeder stopped in time) and takes 3, so it carries 3 or 4 into TELEOP; "
                            + "4 is the most it may hold (G407), so the intake never takes a 4th.")
                .driveConstant(20.0, 24.0, -90).label("off the wall")
                    .note("Ends with the whole footprint more than 1.5 in off every wall: LEAVE.")
                .build());

        // the two route families, each in its own file, then the TEST routes
        routes.addAll(SelfTipRoutes.routes());
        routes.addAll(PartnerTipRoutes.routes());
        routes.addAll(TestRoutes.routes());

        return routes;
    }

    // ---- numbers the notes quote, computed from the constants ----

    /** START note of an old OpMode start, {@code centerIn} from the {@code wall} wall and facing it: where the front edge is. */
    private static String oldStartNote(String wall, double centerIn) {
        double gap = centerIn - FRONT_ON_WALL_IN;
        String edge = gap >= 0.0 ? String.format(Locale.ROOT, "%.2f in off the wall (it counts as touching)", gap)
                : String.format(Locale.ROOT, "%.2f in through the wall", -gap);
        return String.format(Locale.ROOT, "Old OpMode number: the center of rotation is %.2f in from the %s wall and the front edge is %s in ahead of it, "
                + "so the front edge is %s. A real robot stands with its FRONT ON the wall (center %s in out).", centerIn, wall, FRONT_ON_WALL_IN, edge, FRONT_ON_WALL_IN);
    }

    /** Depth in inches (the smaller of the two overlaps) that the robot parked at this pose reaches into the red LOADING ZONE. */
    private static double parkDepth(double x, double y, double headingDeg) {
        Rect c = parkOverlap(x, y, headingDeg);
        return Math.min(c.maxX - c.minX, c.maxY - c.minY);
    }

    /** The two overlaps in inches of the parked robot with the red LOADING ZONE, as "width x height". */
    private static String parkSizes(double x, double y, double headingDeg) {
        Rect c = parkOverlap(x, y, headingDeg);
        return String.format(Locale.ROOT, "%.1f x %.1f", c.maxX - c.minX, c.maxY - c.minY);
    }

    /** The part of the red LOADING ZONE the robot parked at this pose covers. */
    private static Rect parkOverlap(double x, double y, double headingDeg) {
        return Footprint.of(Pose2.ofDegrees(x, y, headingDeg)).clippedBounds(new AllianceField(new FieldModel(), Alliance.RED).ownLoadingZone());
    }

    /** Distance in inches from the audience wall to the center of rotation at the nominal shooting pose of the audience cell. */
    private static double nominalAudienceY() {
        CellSpec cell = new FieldModel().cell(Alliance.RED, Side.AUDIENCE);
        return RouteShotGeometry.nominalPose(cell).y;
    }

    /** Describes every route in a family file ({@link SelfTipRoutes} = SELF, {@link PartnerTipRoutes} = PARTNER) with another first tip. */
    static List<String> familyProblems(String fileName, List<AutoRoute> routes, FirstTip expected) {
        List<String> problems = new ArrayList<String>();
        for (AutoRoute r : routes) {
            if (r.firstTip() != expected) {
                problems.add("route '" + r.id() + "' is in " + fileName + " but assumes " + r.firstTip() + "; every route in that file"
                        + " must assume " + expected + (expected == FirstTip.PARTNER ? " (start its entry with partnerTipsFirst())"
                        : " (remove partnerTipsFirst() or move the route to PartnerTipRoutes)"));
            }
        }
        return problems;
    }
}
