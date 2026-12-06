package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Every auto route as data, written once for RED ({@link AutoRoute#forAlliance} gives BLUE): the three here, {@link SelfTipRoutes}
 * (WE shoot the first tip), {@link PartnerTipRoutes}, {@link FlowerRoutes} and {@link PartnerTeamRoutes} (made for one partner team each). The Driver Station menu shows them in {@link #MENU_ORDER}.
 * To add one: write it, add its id to {@link #MENU_ORDER} and a menu name to {@link RouteMenuNames}, run {@code tools/render-autos.sh}.
 */
public final class RouteCatalog {
    /** Center of rotation to a wall the FRONT edge touches, in (robot facing the wall). */
    private static final double FRONT_ON_WALL_IN = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /** Robot y (in) at the GARDEN pick-up: the intake wheel tips Auto.GARDEN_FRONT_GAP_IN off the audience wall. */
    private static final double GARDEN_ROBOT_Y = FRONT_ON_WALL_IN + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
    /** Y (in) of the line-up pose in front of the GARDEN: the pick-up pose backed off the standoff. */
    private static final double GARDEN_LINEUP_Y = GARDEN_ROBOT_Y + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
    /** The first-tip rule in words (3 NECTAR are staged in the UP cell). */
    private static final String FOUR_TIP = "3 POLLEN can tip it and 4 make it reliable";

    /** Leave-and-park start: front on the red wall, centered on tile A4 (below the LOADING ZONE). */
    private static final Pose2 LEAVE_PARK_START = Pose2.ofDegrees(FRONT_ON_WALL_IN, TileGrid.centerY(3), 180.0);

    public static final String RED_LEAVE_PARK = "red_leave_park";
    public static final String RED_LEAVE_HIDE = "red_leave_hide";
    public static final String GARDEN_THREE = "self_garden3_no_park";

    /**
     * The Driver Station menu order (Route 1, 2, ...): TIP 1 routes (we tip first), simplest first, then TIP 2 routes (the partner tips
     * first), then NO SHOT routes, then the PARTNER TEAMS routes (no HIDE twins). Every HIDE twin comes right after its PARK route.
     * The diagrams are named by this number too. Each group is one Auto Route Picker set ({@link RouteSet}): keep a group together.
     */
    static final String[] MENU_ORDER = {
            // TIP 1
            SelfTipRoutes.SHOOT_ONLY,
            SelfTipRoutes.SHOOT_SLIDE_OFF,
            SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.ANCHOR_SHOOT_HIDE,
            GARDEN_THREE,
            SelfTipRoutes.GARDEN_CARRY_PARK, SelfTipRoutes.GARDEN_CARRY_HIDE,
            SelfTipRoutes.GARDEN_REFILL_READY,
            FlowerRoutes.FLOWER_RELEASE_PARK, FlowerRoutes.FLOWER_RELEASE_HIDE,
            SelfTipRoutes.REAR_BANK, SelfTipRoutes.REAR_BANK_HIDE,
            // TIP 2
            PartnerTipRoutes.B6_SHOOT_PARK, PartnerTipRoutes.B6_SHOOT_HIDE,
            PartnerTipRoutes.A6_SHOOT_PARK, PartnerTipRoutes.A6_SHOOT_HIDE,
            PartnerTipRoutes.A4_SHOOT_PARK, PartnerTipRoutes.A4_SHOOT_HIDE,
            PartnerTipRoutes.A2_SHOOT_PARK, PartnerTipRoutes.A2_SHOOT_HIDE,
            PartnerTipRoutes.B1_SHOOT_PARK, PartnerTipRoutes.B1_SHOOT_HIDE,
            PartnerTipRoutes.C1_SHOOT_PARK, PartnerTipRoutes.C1_SHOOT_HIDE,
            PartnerTipRoutes.B6_TURN_SHOT_PARK, PartnerTipRoutes.B6_TURN_SHOT_HIDE,
            PartnerTipRoutes.B6_SIDE_SHOT_PARK, PartnerTipRoutes.B6_SIDE_SHOT_HIDE,
            FlowerRoutes.PARTNER_FLOWER_PARK, FlowerRoutes.PARTNER_FLOWER_HIDE,
            // NO SHOT
            RED_LEAVE_PARK, RED_LEAVE_HIDE,
            SelfTipRoutes.LEAVE_PARK, SelfTipRoutes.LEAVE_HIDE,
            // PARTNER TEAMS (one route per partner team, named for it)
            PartnerTeamRoutes.M2, PartnerTeamRoutes.WATER_BEARS,
    };

    private static final List<AutoRoute> ALL = Collections.unmodifiableList(build());

    private RouteCatalog() {
    }

    /** All routes, in the menu order ({@link #MENU_ORDER}), authored in the RED frame. */
    public static List<AutoRoute> all() {
        return ALL;
    }

    /** The Driver Station menu number (1, 2, ...) of the route with this id, or 0 if no catalog route has it. */
    public static int menuNumber(String id) {
        for (int i = 0; i < ALL.size(); i++) {
            if (ALL.get(i).id().equals(id)) {
                return i + 1;
            }
        }
        return 0;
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
        Pose2 park = ParkPoses.LOW_FACING_WALL;

        // Leave and park, no shooting: a short slide along the red wall into the LOADING ZONE
        routes.add(AutoRoute.builder(RED_LEAVE_PARK)
                .title("NO SHOT: slide along the side wall into the LOADING ZONE and park")
                .description("Starts with the front on the red wall in tile A4, just below the LOADING ZONE, and slides along the wall into the "
                        + "lower end of the zone, still facing the wall: LEAVE 3 + PARK 5 = 8. The 4 pre-loads are never fired. "
                        + "The shortest drive of any route, for a robot whose shooter does not work.")
                .startTile(TileGrid.nameAt(LEAVE_PARK_START.x, LEAVE_PARK_START.y))
                .start(LEAVE_PARK_START.x, LEAVE_PARK_START.y, LEAVE_PARK_START.headingDegrees())
                    .note("Front edge ON the red wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out), the robot centered on tile A4.")
                .driveConstant(park.x, park.y, park.headingDegrees()).label("into the zone")
                    .note("Up along the red wall, still facing it, and a little off it.")
                .park(park.x, park.y, park.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks in the LOWER end of the LOADING ZONE, %.1f in deep, %.1f in off the red wall so the LEAVE is kept (QA21).",
                            parkDepth(park.x, park.y, park.headingDegrees()), park.x - FRONT_ON_WALL_IN))
                .build());

        routes.add(redLeaveHide());

        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        routes.add(SelfTipRoutes.firstVolley(SelfTipRoutes.opening(GARDEN_THREE, anchor,
                "TIP 1: shoot 4 (tips the HIVE), take 3 GARDEN POLLEN, stop off the wall (no park)",
                "Starts at the anchor start (tile C1, a shooting pose) and fires the 4 pre-loads at the UP cell from there, with no drive first. With the 3 NECTAR "
                        + "already in that cell " + FOUR_TIP + " (+20); if the 3rd already tips it, the camera sees that only about 0.85 s after it lands, so the 4th "
                        + "is probably launched into the swinging cell and spent. After a "
                        + "tip the UP cell is on the OTHER side of the HIVE, about 170 in of driving away around it, and it holds no NECTAR, "
                        + "so it needs 8 POLLEN (no spare is planned for an empty cell): far more than this route can carry there. So the route does not shoot "
                        + "again: it sweeps up 3 of the 4 POLLEN of the red GARDEN along the audience wall (the robot holds 0 + 3 = 3; "
                        + "if the feeder does stop in time it holds 1 + 3 = 4, the most it may hold, G407, so never take a 4th) to carry "
                        + "into TELEOP and stops off the wall, out of the LOADING ZONE (no PARK: with a PARK and 4 POLLEN it would be the GARDEN-and-park route). "
                        + "LEAVE 3 + our TIP 20.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out), facing the wall, centered on tile C1: the same start as "
                        + "the basic route, a shooting pose, so the first volley needs no drive."), anchor)
                .driveConstant(9.0, GARDEN_LINEUP_Y, -90).label("line up in front of the GARDEN")
                    .note("Drives to the spot IN FRONT of the GARDEN with the intake facing the wall: the front edge stops " + String.format(Locale.ROOT, "%.1f", GARDEN_LINEUP_Y - FRONT_ON_WALL_IN)
                            + " in off the wall, well above the 2.8 in POLLEN. The robot's side edge is only " + String.format(Locale.ROOT, "%.1f", 9.0 - BioBuzzConstants.Robot.LEFT_EXTENT_IN) + " in from the red wall here and "
                            + "in the GARDEN (by design, so that the wheel can reach the POLLEN): touching a wall is legal, but a heading error of about half a degree would press a corner into it.")
                .intakeGarden(5.7, 1.4, 9.0, GARDEN_ROBOT_Y, -90, 3)
                    .note("Drives STRAIGHT in, slowly, with the intake already on, until the wheel tips are " + String.format(Locale.ROOT, "%.1f", BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN)
                            + " in from the wall, on the row of POLLEN (x 0..12), then backs "
                            + "straight out to the spot in front (never sideways across the row: that knocks the POLLEN away). "
                            + "NOT MEASURED YET (day one): at this pose a flat wheel disc sits over two GARDEN POLLEN, so which 3 of the 4 are taken, the +3 and the "
                            + String.format(Locale.ROOT, "%.1f", BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC) + " s are placeholders until the intake is tried on the real GARDEN. "
                            + "The 4 GARDEN POLLEN lie along the wall at x 1.40, 4.29, 7.18 and 10.07 (CAD). The robot holds 0 (the spare "
                            + "pre-load was probably spent) or 1 (the feeder stopped in time) and takes 3, so it carries 3 or 4 into TELEOP; "
                            + "4 is the most it may hold (G407), so the intake never takes a 4th.")
                .driveConstant(20.0, 24.0, -90).label("off the wall")
                    .note("Ends with the whole footprint more than 1.5 in off every wall: LEAVE.")
                .build());

        // the two route families and the FLOWER routes, each in its own file
        routes.addAll(SelfTipRoutes.routes());
        routes.addAll(PartnerTipRoutes.routes());
        routes.addAll(FlowerRoutes.routes());
        routes.addAll(PartnerTeamRoutes.routes());

        return inMenuOrder(routes);
    }

    /** The routes sorted by {@link #MENU_ORDER}; throws if a route is missing from it or an id there has no route. */
    static List<AutoRoute> inMenuOrder(List<AutoRoute> routes) {
        Map<String, AutoRoute> byId = new LinkedHashMap<String, AutoRoute>();
        for (AutoRoute r : routes) {
            if (byId.put(r.id(), r) != null) {
                throw new IllegalStateException("two routes share the id '" + r.id() + "'");
            }
        }
        List<AutoRoute> ordered = new ArrayList<AutoRoute>();
        for (String id : MENU_ORDER) {
            AutoRoute r = byId.remove(id);
            if (r == null) {
                throw new IllegalStateException("RouteCatalog.MENU_ORDER names '" + id + "', but no route has that id");
            }
            ordered.add(r);
        }
        if (!byId.isEmpty()) {
            throw new IllegalStateException("add these routes to RouteCatalog.MENU_ORDER: " + byId.keySet());
        }
        return ordered;
    }

    /**
     * The HIDE twin of {@link #RED_LEAVE_PARK}: the same start, but it drives off the wall, up beside the LOADING ZONE (never in it)
     * and into the corner above the zone, still facing the red wall (no turn).
     */
    private static AutoRoute redLeaveHide() {
        Pose2 corner = HidePoses.rearCorner(LEAVE_PARK_START.headingDegrees());
        double lane = HidePoses.laneX(corner.headingDegrees());
        AutoRoute.Builder b = AutoRoute.builder(RED_LEAVE_HIDE)
                .title("NO SHOT: drive round the LOADING ZONE and hide in the corner above it")
                .startTile(TileGrid.nameAt(LEAVE_PARK_START.x, LEAVE_PARK_START.y))
                .start(LEAVE_PARK_START.x, LEAVE_PARK_START.y, LEAVE_PARK_START.headingDegrees())
                    .note("Front edge ON the red wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out), the robot centered on tile A4.")
                .driveConstant(lane, LEAVE_PARK_START.y, corner.headingDegrees()).label("off the wall")
                    .note(String.format(Locale.ROOT, "Straight back from the red wall, still facing it, until the front edge is %.1f in past the LOADING ZONE's field edge.", HidePoses.ZONE_GAP_IN))
                .driveConstant(lane, corner.y, corner.headingDegrees()).label("up past the zone")
                    .note("Straight up the field beside the LOADING ZONE (never in it, so a robot parked there is not touched), still facing the red wall.")
                .driveConstant(corner.x, corner.y, corner.headingDegrees()).label("into the corner")
                    .note("Toward the red wall into the corner, above the zone. " + HidePoses.rearCornerNote(corner));
        double sec = b.build().analyze().totalSeconds();
        return b.description(String.format(Locale.ROOT, "THE NO-SHOOTING ROUTE THAT KEEPS OUT OF THE WAY (the HIDE twin of the slide-and-park route). The same start, front on the red wall "
                        + "in tile A4 just below the LOADING ZONE. The robot backs off the wall, drives up beside the zone (never into it) and stops in the corner above it, "
                        + "%.1f in off the red wall and the rear wall, so the partner has the whole LOADING ZONE. It ends at about %.0f s. POINTS: LEAVE 3; no PARK, no HIVE "
                        + "tip. The 4 pre-loads are never fired. For a robot whose shooter does not work.", HidePoses.WALL_GAP_IN, sec))
                .build();
    }

    // ---- numbers the notes quote, computed from the constants ----

    /** Depth in inches (the smaller of the two overlaps) that the robot parked at this pose reaches into the red LOADING ZONE. */
    static double parkDepth(double x, double y, double headingDeg) {
        Rect c = parkOverlap(x, y, headingDeg);
        return Math.min(c.maxX - c.minX, c.maxY - c.minY);
    }

    /** The part of the red LOADING ZONE the robot parked at this pose covers. */
    private static Rect parkOverlap(double x, double y, double headingDeg) {
        return Footprint.of(Pose2.ofDegrees(x, y, headingDeg)).clippedBounds(new AllianceField(new FieldModel(), Alliance.RED).ownLoadingZone());
    }

    /** Describes every route in a family file ({@link SelfTipRoutes} = SELF, {@link PartnerTipRoutes} = PARTNER, the TIP 2 menu group) with another first tip. */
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
