package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

/**
 * Short route names for the Driver Station menu (the full title is in docs/AUTOS.md and on the laptop).
 * SAFE = little can go wrong. PARTNER = the partner tips the HIVE first. TEST = for practice only.
 * No tile names and no fixed walls (audience, rear, red, blue) here: BLUE turns the route half a turn, so these change with the
 * alliance. Say "behind the cell" or "by FLOWER" instead; the menu shows the start tile and walls on their own line.
 */
public final class RouteMenuNames {
    /** The longest name allowed (characters), so it fits on one Driver Station line with "Route 25/25: ". */
    public static final int MAX_LENGTH = 30;

    private static final Map<String, String> NAMES = new HashMap<String, String>();

    static {
        NAMES.put(RouteCatalog.RED_B1, "OLD: shoot 4, park (no run)");
        NAMES.put(RouteCatalog.RED_C1, "OLD: shoot 4, HIVE (no run)");
        NAMES.put(RouteCatalog.RED_LEAVE_PARK, "Leave wall, park");
        NAMES.put(RouteCatalog.WALL_SHOOT_PARK, "Shoot 4, corridor, park");
        NAMES.put(RouteCatalog.GARDEN_CYCLE, "Shoot 4, GARDEN 3, step off");
        NAMES.put("self_anchor_shoot_park", "SAFE: shoot 4, park");
        NAMES.put("self_shoot_step_off", "SAFE: shoot 4, step off");
        NAMES.put("self_shoot_only", "SAFE: shoot 4, stay");
        NAMES.put("self_leave_park", "SAFE: no shooting, park");
        NAMES.put("self_garden_carry_park", "Shoot 4, GARDEN 4, park");
        NAMES.put("self_garden_refill_ready", "Shoot 4, GARDEN 4, wait");
        NAMES.put("self_garden_topup_step_off", "Shoot, GARDEN, shoot, step off");
        NAMES.put("self_garden_topup_park", "Shoot, GARDEN, shoot, park");
        NAMES.put("self_rear_bank", "Shoot, GARDEN, other cell");
        NAMES.put("partner_rear_shoot_park", "PARTNER: corner, shoot, park");
        NAMES.put("partner_safe_rear_wall_b6", "PARTNER SAFE: wall behind cell");
        NAMES.put("partner_safe_red_corner_a6", "PARTNER SAFE: corner by cell");
        NAMES.put("partner_standard_red_wall_a4", "PARTNER: side wall, middle");
        NAMES.put("partner_standard_red_wall_a2", "PARTNER: side wall, by FLOWER");
        NAMES.put("partner_standard_b1_corridor", "PARTNER: usual spot");
        NAMES.put("partner_standard_c1_corridor", "PARTNER: in line with HIVE");
        NAMES.put("partner_standard_b1_back_first", "PARTNER: usual spot, back in");
        NAMES.put("partner_aggressive_rear_edge", "PARTNER: fast, near cell");
        NAMES.put("test_flower_pickup", "TEST: shoot 4, FLOWER, park");
        NAMES.put("test_second_tip", "TEST: second tip");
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
