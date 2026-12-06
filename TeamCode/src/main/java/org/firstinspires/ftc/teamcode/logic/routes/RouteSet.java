package org.firstinspires.ftc.teamcode.logic.routes;

/**
 * The sets of the Auto Route Picker, in menu order. LB / RB pick the set, the D-pad picks a route in it.
 * A route's set comes from its menu group (the first word of its menu name, {@link RouteMenuNames}), so a new route lands in the
 * right set by itself. The code takes the set titles only from here; the docs are checked by RouteSetDocsTest.
 */
public enum RouteSet {
    /** We tip the HIVE ourselves (menu group TIP 1). */
    SELF_TIP("SELF TIP", "TIP 1"),
    /** The partner tips the HIVE first (TIP 2). */
    PARTNER_TIP("PARTNER TIP", "TIP 2"),
    /** The shooter is not used, so we never tip (NO SHOT). */
    NO_TIP("NO TIP", "NO SHOT"),
    /** Made for one partner team each (PARTNER TEAMS: their menu names start with the route's own name). */
    TEAM_ROUTES("TEAM ROUTES", "PARTNER TEAMS");

    /** The set's name on the Driver Station, e.g. "PARTNER TIP". */
    public final String title;
    /** The menu group of its routes, e.g. "TIP 2" (the docs and the booklet use these). */
    public final String group;

    RouteSet(String title, String group) {
        this.title = title;
        this.group = group;
    }

    /** "TIP 1", "TIP 2" or "NO SHOT" (the menu name's first word), else "PARTNER TEAMS". */
    public static String groupOf(AutoRoute route) {
        return of(route).group;
    }

    /** The set of a route, from its menu name: "TIP 1:" = SELF TIP, ... Any other first word = TEAM ROUTES. */
    public static RouteSet of(AutoRoute route) {
        String name = RouteMenuNames.of(route);
        for (RouteSet s : values()) {
            if (s != TEAM_ROUTES && name.startsWith(s.group + ":")) {
                return s;
            }
        }
        return TEAM_ROUTES;
    }
}
