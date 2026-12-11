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

    /** Leave-and-park start: front on the red wall, centered on tile A4 (below the LOADING ZONE). */
    private static final Pose2 LEAVE_PARK_START = Pose2.ofDegrees(FRONT_ON_WALL_IN, TileGrid.centerY(3), 180.0);

    public static final String RED_LEAVE_PARK = "red_leave_park";
    public static final String RED_LEAVE_HIDE = "red_leave_hide";

    /**
     * The Driver Station menu order (Route 1, 2, ...): SELF TIP routes (we tip first), simplest first, then PARTNER TIP routes (the partner
     * tips first), then NO TIP routes, then the TEAM ROUTES (no HIDE twins). Every HIDE twin comes right after its PARK route.
     * The diagrams are named by this number too. Each group is one Auto Route Picker set ({@link RouteSet}): keep a group together.
     */
    static final String[] MENU_ORDER = {
            // SELF TIP (all start at the audience anchor, C1)
            SelfTipRoutes.SHOOT_ONLY,
            SelfTipRoutes.SHOOT_SLIDE_OFF,
            SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.ANCHOR_SHOOT_HIDE,
            SelfTipRoutes.GARDEN_CARRY_PARK, SelfTipRoutes.GARDEN_CARRY_HIDE,
            SelfTipRoutes.GARDEN_REFILL_READY,
            FlowerRoutes.FLOWER_RELEASE_PARK, FlowerRoutes.FLOWER_RELEASE_HIDE,
            SelfTipRoutes.REAR_BANK, SelfTipRoutes.REAR_BANK_HIDE,
            // PARTNER TIP (least driving with POLLEN first)
            PartnerTipRoutes.B6_TURN_SHOT_PARK, PartnerTipRoutes.B6_TURN_SHOT_HIDE,
            FlowerRoutes.PARTNER_FLOWER_PARK, FlowerRoutes.PARTNER_FLOWER_HIDE,
            PartnerTipRoutes.A6_SHOOT_PARK, PartnerTipRoutes.A6_SHOOT_HIDE,
            PartnerTipRoutes.A4_SHOOT_PARK, PartnerTipRoutes.A4_SHOOT_HIDE,
            PartnerTipRoutes.A2_SHOOT_PARK, PartnerTipRoutes.A2_SHOOT_HIDE,
            PartnerTipRoutes.B1_SHOOT_PARK, PartnerTipRoutes.B1_SHOOT_HIDE,
            PartnerTipRoutes.C1_SHOOT_PARK, PartnerTipRoutes.C1_SHOOT_HIDE,
            // NO TIP (the shooter is not used)
            RED_LEAVE_PARK, RED_LEAVE_HIDE,
            SelfTipRoutes.LEAVE_PARK, SelfTipRoutes.LEAVE_HIDE,
            // TEAM ROUTES (one route per partner team, named for it)
            PartnerTeamRoutes.M2, PartnerTeamRoutes.WATER_BEARS, PartnerTeamRoutes.M_AND_MS,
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
                .driveConstant(corner.x, corner.y, corner.headingDegrees()).gentleStop().label("into the corner")
                    .note("Toward the red wall into the corner, above the zone, braking gently at the end. " + HidePoses.rearCornerNote(corner));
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
