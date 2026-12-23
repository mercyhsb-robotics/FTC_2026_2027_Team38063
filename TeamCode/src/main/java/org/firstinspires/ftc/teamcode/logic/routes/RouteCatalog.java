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

/** Every auto route as data, written for RED. */
public final class RouteCatalog {
    /** Center of rotation to a wall the front edge touches, in. */
    private static final double FRONT_ON_WALL_IN = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    /** Leave-and-park start: front on the red wall, centered on tile A4. */
    private static final Pose2 LEAVE_PARK_START = Pose2.ofDegrees(FRONT_ON_WALL_IN, TileGrid.centerY(3), 180.0);

    public static final String RED_LEAVE_PARK = "red_leave_park";

    /** The Driver Station menu order (Route 1, 2, ...). Tests pin it. */
    static final String[] MENU_ORDER = {
            // SELF TIP (audience anchor, C1)
            FlowerRoutes.FLOWER_COLLECT_PARK,
            SelfTipRoutes.GARDEN_BANK_PARK,
            // PARTNER TIP (behind the rear cell, B6)
            FlowerRoutes.PARTNER_FLOWER_PARK,
            PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK,
            PartnerTipRoutes.B6_GARDEN_TIP_PARK,
            // NO TIP
            RED_LEAVE_PARK,
            // TEAM ROUTES
            PartnerTeamRoutes.WATER_BEARS, PartnerTeamRoutes.M_AND_MS, PartnerTeamRoutes.M2,
            // GARDEN SWEEP siblings (10, 11)
            SelfTipRoutes.GARDEN_SIDE_BANK_PARK, PartnerTipRoutes.B6_GARDEN_SIDE_TIP_PARK, PartnerTeamRoutes.M_AND_MS_FIRST,
    };

    /** End of the LOADING ZONE the general routes plan to park at: the HIVE end. */
    public static final ParkSide PLANNED_PARK_SIDE = ParkSide.RIGHT;

    private static final List<AutoRoute> ALL = Collections.unmodifiableList(build(PLANNED_PARK_SIDE));
    /** The general routes built for the other end; built on first use. */
    private static List<AutoRoute> otherSide;

    private RouteCatalog() {
    }

    /** All routes in menu order (RED). */
    public static List<AutoRoute> all() {
        return ALL;
    }

    /** Menu number (1, 2, ...) of the route, or 0. */
    public static int menuNumber(String id) {
        for (int i = 0; i < ALL.size(); i++) {
            if (ALL.get(i).id().equals(id)) {
                return i + 1;
            }
        }
        return 0;
    }

    /** A team route keeps its own park (agreed with that partner). */
    public static boolean hasFixedPark(AutoRoute route) {
        return PartnerTeamRoutes.isTeamRoute(route.id());
    }

    /** The catalog route built to park at the {@code side} end; other routes are returned as they are. */
    public static AutoRoute withParkSide(AutoRoute planned, ParkSide side) {
        if (hasFixedPark(planned) || !isCatalogRoute(planned)) {
            return null;
        }
        if (side == PLANNED_PARK_SIDE) {
            return planned;
        }
        for (AutoRoute r : otherSide()) {
            if (r.id().equals(planned.id())) {
                return r;
            }
        }
        return null;
    }

    private static boolean isCatalogRoute(AutoRoute route) {
        for (AutoRoute r : ALL) {
            if (r == route) {
                return true;
            }
        }
        return false;
    }

    private static synchronized List<AutoRoute> otherSide() {
        if (otherSide == null) {
            otherSide = Collections.unmodifiableList(build(PLANNED_PARK_SIDE.other()));
        }
        return otherSide;
    }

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

    private static List<AutoRoute> build(ParkSide side) {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        Pose2 park = ParkPoses.at(side, ParkPoses.LOW_FACING_WALL);

        // Leave and park, no shooting: a short slide along the red wall.
        routes.add(AutoRoute.builder(RED_LEAVE_PARK)
                .title("NO TIP: slide along the side wall into the LOADING ZONE and park")
                .description("Starts with the front on the red wall in tile A4, just below the LOADING ZONE, and slides along the wall into the "
                        + side.zoneEnd + " of the zone, still facing the wall: LEAVE 3 + PARK 5 = 8. The 4 pre-loads are never fired. "
                        + "The shortest drive of any route, for a robot whose shooter does not work.")
                .startTile(TileGrid.nameAt(LEAVE_PARK_START.x, LEAVE_PARK_START.y))
                .start(LEAVE_PARK_START.x, LEAVE_PARK_START.y, LEAVE_PARK_START.headingDegrees())
                    .note("Front edge ON the red wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out), the robot centered on tile A4.")
                .driveConstant(park.x, park.y, park.headingDegrees()).label("into the zone")
                    .note("Up along the red wall, still facing it, and a little off it.")
                .park(park.x, park.y, park.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the %s of the LOADING ZONE (%s for the drive team), %.1f in deep, %.1f in off the red wall so the "
                                    + "LEAVE is kept (QA21).",
                            side.zoneEnd, side.label, parkDepth(park.x, park.y, park.headingDegrees()), park.x - FRONT_ON_WALL_IN))
                .build());

        routes.addAll(PartnerTipRoutes.routes(side));
        routes.addAll(FlowerRoutes.routes(side));
        routes.addAll(SelfTipRoutes.routes(side));
        routes.addAll(PartnerTeamRoutes.routes());

        return inMenuOrder(routes);
    }

    /** Sorted by MENU_ORDER; throws on a missing or unknown id. */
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

    // ---- numbers the notes quote ----

    /** How far (in) the robot parked at this pose reaches into the zone. */
    static double parkDepth(double x, double y, double headingDeg) {
        Rect c = parkOverlap(x, y, headingDeg);
        return Math.min(c.maxX - c.minX, c.maxY - c.minY);
    }

    private static Rect parkOverlap(double x, double y, double headingDeg) {
        return Footprint.of(Pose2.ofDegrees(x, y, headingDeg)).clippedBounds(new AllianceField(new FieldModel(), Alliance.RED).ownLoadingZone());
    }
}
