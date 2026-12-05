package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

/**
 * Short route names for the Driver Station menu (the full title is in docs/AUTOS.md and on the laptop). Each name starts with its group,
 * then says what the route does: "TIP 1:" = we shoot the first tip, "TIP 2:" = the partner tips first, "NO SHOT:" = the shooter is not used.
 * The PARTNER TEAMS routes (last) start with the route's name instead ("M^2:" for TEAM M, "WATER BEARS:" for COASTSIDE CIRCUITS);
 * that partner tips first.
 * "park" ends in the LOADING ZONE, "hide" ends in a free corner (the HIDE twin of the route above it).
 * No tile names and no fixed walls (audience, rear, red, blue) here: BLUE turns the route half a turn, so these change with the
 * alliance. Say "behind the cell" or "by side FLOWER" instead; the menu shows the start tile and walls on their own line.
 */
public final class RouteMenuNames {
    /** The longest name allowed (characters), so it fits on one Driver Station line with "Route 36/36: ". */
    public static final int MAX_LENGTH = 40;

    private static final Map<String, String> NAMES = new HashMap<String, String>();

    static {
        // TIP 1
        NAMES.put(SelfTipRoutes.SHOOT_ONLY, "TIP 1: shoot 4, do not move");
        NAMES.put(SelfTipRoutes.SHOOT_SLIDE_OFF, "TIP 1: shoot 4, slide off wall, no park");
        NAMES.put(SelfTipRoutes.ANCHOR_SHOOT_PARK, "TIP 1: shoot 4, park");
        NAMES.put(SelfTipRoutes.ANCHOR_SHOOT_HIDE, "TIP 1: shoot 4, hide in corner");
        NAMES.put(RouteCatalog.GARDEN_THREE, "TIP 1: shoot 4, GARDEN 3, no park");
        NAMES.put(SelfTipRoutes.GARDEN_CARRY_PARK, "TIP 1: shoot 4, GARDEN 4, park");
        NAMES.put(SelfTipRoutes.GARDEN_CARRY_HIDE, "TIP 1: shoot 4, GARDEN 4, hide in corner");
        NAMES.put(SelfTipRoutes.GARDEN_REFILL_READY, "TIP 1: shoot 4, GARDEN 4, wait loaded");
        NAMES.put(FlowerRoutes.FLOWER_RELEASE_PARK, "TIP 1: shoot 4, release FLOWER, park");
        NAMES.put(FlowerRoutes.FLOWER_RELEASE_HIDE, "TIP 1: shoot 4, release FLOWER, hide");
        NAMES.put(SelfTipRoutes.REAR_BANK, "TIP 1: shoot 4, GARDEN 4, shoot 4, park");
        NAMES.put(SelfTipRoutes.REAR_BANK_HIDE, "TIP 1: shoot 4, GARDEN 4, shoot 4, hide");
        // TIP 2
        NAMES.put(PartnerTipRoutes.B6_SHOOT_PARK, "TIP 2: behind cell, shoot 4, park");
        NAMES.put(PartnerTipRoutes.B6_SHOOT_HIDE, "TIP 2: behind cell, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.A6_SHOOT_PARK, "TIP 2: corner by cell, shoot 4, park");
        NAMES.put(PartnerTipRoutes.A6_SHOOT_HIDE, "TIP 2: corner by cell, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.A4_SHOOT_PARK, "TIP 2: side wall middle, shoot 4, park");
        NAMES.put(PartnerTipRoutes.A4_SHOOT_HIDE, "TIP 2: side wall middle, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.A2_SHOOT_PARK, "TIP 2: by side FLOWER, shoot 4, park");
        NAMES.put(PartnerTipRoutes.A2_SHOOT_HIDE, "TIP 2: by side FLOWER, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.B1_SHOOT_PARK, "TIP 2: back on wall, shoot 4, park");
        NAMES.put(PartnerTipRoutes.B1_SHOOT_HIDE, "TIP 2: back on wall, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.C1_SHOOT_PARK, "TIP 2: in line with HIVE, shoot 4, park");
        NAMES.put(PartnerTipRoutes.C1_SHOOT_HIDE, "TIP 2: in line with HIVE, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.B6_TURN_SHOT_PARK, "TIP 2: behind cell, turn, shoot 4, park");
        NAMES.put(PartnerTipRoutes.B6_TURN_SHOT_HIDE, "TIP 2: behind cell, turn, shoot 4, hide");
        NAMES.put(PartnerTipRoutes.B6_SIDE_SHOT_PARK, "TIP 2: behind cell, side shot, park");
        NAMES.put(PartnerTipRoutes.B6_SIDE_SHOT_HIDE, "TIP 2: behind cell, side shot, hide");
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_PARK, "TIP 2: shoot 4, release FLOWER, park");
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_HIDE, "TIP 2: shoot 4, release FLOWER, hide");
        // NO SHOT
        NAMES.put(RouteCatalog.RED_LEAVE_PARK, "NO SHOT: next to zone, park");
        NAMES.put(RouteCatalog.RED_LEAVE_HIDE, "NO SHOT: next to zone, hide in corner");
        NAMES.put(SelfTipRoutes.LEAVE_PARK, "NO SHOT: from shot spot, park");
        NAMES.put(SelfTipRoutes.LEAVE_HIDE, "NO SHOT: from shot spot, hide in corner");
        // PARTNER TEAMS
        NAMES.put(PartnerTeamRoutes.M2, "M^2: wait, shoot, FLOWER, park HIVE end");
        NAMES.put(PartnerTeamRoutes.WATER_BEARS, "WATER BEARS: FLOWER, shoot, FLOWER, park");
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
