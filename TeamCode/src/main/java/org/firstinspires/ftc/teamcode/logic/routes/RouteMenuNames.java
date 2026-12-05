package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

/**
 * Short route names for the Driver Station menu (the full title is in docs/AUTOS.md and on the laptop). Each name starts with its group,
 * then says what the route does: "TIP 1:" = we shoot the first tip, "TIP 2:" = the partner tips first, "NO SHOT:" = the shooter is not used.
 * The PARTNER TEAMS routes (last) start with the route's name instead ("M^2:" for TEAM M, "WATER BEARS:" for COASTSIDE CIRCUITS);
 * that partner tips first.
 * The words after the colon are UPPERCASE action words (they read like a plan: "SHOOT 4, PARK"; numbers stay digits).
 * "PARK" ends in the LOADING ZONE, "HIDE" ends in a free corner (the HIDE twin of the route above it).
 * No tile names and no fixed walls (audience, rear, red, blue) here: BLUE turns the route half a turn, so these change with the
 * alliance. Say "BEHIND CELL" or "BY SIDE FLOWER" instead; the menu shows the start tile and walls on their own line.
 */
public final class RouteMenuNames {
    /** The longest name allowed (characters), so it fits on one Driver Station line with "Route 36/36: ". */
    public static final int MAX_LENGTH = 40;

    private static final Map<String, String> NAMES = new HashMap<String, String>();

    static {
        // TIP 1
        NAMES.put(SelfTipRoutes.SHOOT_ONLY, "TIP 1: SHOOT 4, DO NOT MOVE");
        NAMES.put(SelfTipRoutes.SHOOT_SLIDE_OFF, "TIP 1: SHOOT 4, SLIDE OFF WALL, NO PARK");
        NAMES.put(SelfTipRoutes.ANCHOR_SHOOT_PARK, "TIP 1: SHOOT 4, PARK");
        NAMES.put(SelfTipRoutes.ANCHOR_SHOOT_HIDE, "TIP 1: SHOOT 4, HIDE IN CORNER");
        NAMES.put(RouteCatalog.GARDEN_THREE, "TIP 1: SHOOT 4, GARDEN 3, NO PARK");
        NAMES.put(SelfTipRoutes.GARDEN_CARRY_PARK, "TIP 1: SHOOT 4, GARDEN 4, PARK");
        NAMES.put(SelfTipRoutes.GARDEN_CARRY_HIDE, "TIP 1: SHOOT 4, GARDEN 4, HIDE IN CORNER");
        NAMES.put(SelfTipRoutes.GARDEN_REFILL_READY, "TIP 1: SHOOT 4, GARDEN 4, WAIT LOADED");
        NAMES.put(FlowerRoutes.FLOWER_RELEASE_PARK, "TIP 1: SHOOT 4, RELEASE FLOWER, PARK");
        NAMES.put(FlowerRoutes.FLOWER_RELEASE_HIDE, "TIP 1: SHOOT 4, RELEASE FLOWER, HIDE");
        NAMES.put(SelfTipRoutes.REAR_BANK, "TIP 1: SHOOT 4, GARDEN 4, SHOOT 4, PARK");
        NAMES.put(SelfTipRoutes.REAR_BANK_HIDE, "TIP 1: SHOOT 4, GARDEN 4, SHOOT 4, HIDE");
        // TIP 2
        NAMES.put(PartnerTipRoutes.B6_SHOOT_PARK, "TIP 2: BEHIND CELL, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.B6_SHOOT_HIDE, "TIP 2: BEHIND CELL, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.A6_SHOOT_PARK, "TIP 2: CORNER BY CELL, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.A6_SHOOT_HIDE, "TIP 2: CORNER BY CELL, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.A4_SHOOT_PARK, "TIP 2: SIDE WALL MIDDLE, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.A4_SHOOT_HIDE, "TIP 2: SIDE WALL MIDDLE, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.A2_SHOOT_PARK, "TIP 2: BY SIDE FLOWER, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.A2_SHOOT_HIDE, "TIP 2: BY SIDE FLOWER, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.B1_SHOOT_PARK, "TIP 2: BACK ON WALL, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.B1_SHOOT_HIDE, "TIP 2: BACK ON WALL, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.C1_SHOOT_PARK, "TIP 2: IN LINE WITH HIVE, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.C1_SHOOT_HIDE, "TIP 2: IN LINE WITH HIVE, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.B6_TURN_SHOT_PARK, "TIP 2: BEHIND CELL, TURN, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.B6_TURN_SHOT_HIDE, "TIP 2: BEHIND CELL, TURN, SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.B6_SIDE_SHOT_PARK, "TIP 2: BEHIND CELL, SIDE SHOT, PARK");
        NAMES.put(PartnerTipRoutes.B6_SIDE_SHOT_HIDE, "TIP 2: BEHIND CELL, SIDE SHOT, HIDE");
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_PARK, "TIP 2: SHOOT 4, RELEASE FLOWER, PARK");
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_HIDE, "TIP 2: SHOOT 4, RELEASE FLOWER, HIDE");
        // NO SHOT
        NAMES.put(RouteCatalog.RED_LEAVE_PARK, "NO SHOT: NEXT TO ZONE, PARK");
        NAMES.put(RouteCatalog.RED_LEAVE_HIDE, "NO SHOT: NEXT TO ZONE, HIDE IN CORNER");
        NAMES.put(SelfTipRoutes.LEAVE_PARK, "NO SHOT: FROM SHOT SPOT, PARK");
        NAMES.put(SelfTipRoutes.LEAVE_HIDE, "NO SHOT: FROM SHOT SPOT, HIDE IN CORNER");
        // PARTNER TEAMS
        NAMES.put(PartnerTeamRoutes.M2, "M^2: WAIT, SHOOT, FLOWER, PARK");
        NAMES.put(PartnerTeamRoutes.WATER_BEARS, "WATER BEARS: FLOWER, SHOOT, FLOWER, PARK");
    }

    private RouteMenuNames() {
    }

    /** The short menu name of a route; its full title if it has none yet (RouteMenuNamesTest makes sure every route has one). */
    public static String of(AutoRoute route) {
        String name = NAMES.get(route.id());
        return name != null ? name : route.title();
    }

    /** True if this route id has a short name. */
    public static boolean has(String routeId) {
        return NAMES.containsKey(routeId);
    }
}
