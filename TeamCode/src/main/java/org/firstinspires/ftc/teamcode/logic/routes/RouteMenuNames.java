package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;

/**
 * Driver Station menu names: every action step in order (WAIT, SHOOT n, FLOWER, GARDEN, PARK), with
 * the team name first for TEAM ROUTES. No walls or tiles, since BLUE turns the route half a turn.
 */
public final class RouteMenuNames {
    /** Longest name (characters). */
    public static final int MAX_LENGTH = 50;

    private static final Map<String, String> PREFIX = new HashMap<String, String>();

    static {
        PREFIX.put(PartnerTeamRoutes.M2, "M^2: ");
        PREFIX.put(PartnerTeamRoutes.WATER_BEARS, "WATER BEARS: ");
        PREFIX.put(PartnerTeamRoutes.M_AND_MS, "M&Ms: ");
        PREFIX.put(PartnerTeamRoutes.M_AND_MS_FIRST, "M&Ms FIRST: ");
    }

    private RouteMenuNames() {
    }

    /** The menu name of a route; its title if it is not a menu route. */
    public static String of(AutoRoute route) {
        if (!java.util.Arrays.asList(RouteCatalog.MENU_ORDER).contains(route.id())) {
            return route.title();
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < route.size(); i++) {
            Step s = route.step(i);
            String word = null;
            if (route.giveUpOnly(i)) {
                continue;
            }
            if (s instanceof Step.WaitForTip) {
                word = "WAIT";
            } else if (s instanceof Step.Shoot) {
                word = "SHOOT " + ((Step.Shoot) s).count();
            } else if (s instanceof Step.Intake) {
                IntakeSource src = ((Step.Intake) s).source();
                word = src == IntakeSource.GARDEN ? (StraightPickup.isSweep((Step.Intake) s) ? "GARDEN SWEEP" : "GARDEN") : src == IntakeSource.FLOWER ? flowerWord(((Step.Intake) s).target()) : "PICK UP";
            } else if (s instanceof Step.Park) {
                word = "PARK";
            }
            if (word != null) {
                sb.append(sb.length() == 0 ? "" : ", ").append(word);
            }
        }
        String prefix = PREFIX.get(route.id());
        return (prefix == null ? "" : prefix) + sb;
    }

    /** "SIDE FLOWER" for a FLOWER on an alliance wall, else "FLOWER"; the same for RED and BLUE. */
    public static String flowerWord(org.firstinspires.ftc.teamcode.logic.geometry.Point2 target) {
        double size = FieldGeometry.SIZE_IN;
        double toAllianceWall = Math.min(target.x, size - target.x);
        double toEndWall = Math.min(target.y, size - target.y);
        return toAllianceWall < toEndWall ? "SIDE FLOWER" : "FLOWER";
    }
}
