package org.firstinspires.ftc.teamcode.logic.routes;

/** The sets of the Auto Route Picker, in menu order; a route's set follows from what it does. */
public enum RouteSet {
    /** We tip the HIVE with our 4 pre-loads. */
    SELF_TIP("SELF TIP"),
    /** The partner tips first; we shoot the other cell. */
    PARTNER_TIP("PARTNER TIP"),
    /** No shooting: LEAVE and PARK only. */
    NO_TIP("NO TIP"),
    /** Made for one partner team. */
    TEAM_ROUTES("TEAM ROUTES");

    public final String title;

    RouteSet(String title) {
        this.title = title;
    }

    public static String groupOf(AutoRoute route) {
        return of(route).title;
    }

    public static RouteSet of(AutoRoute route) {
        if (PartnerTeamRoutes.isTeamRoute(route.id())) {
            return TEAM_ROUTES;
        }
        if (!route.shoots()) {
            return NO_TIP;
        }
        return route.firstTip() == FirstTip.PARTNER ? PARTNER_TIP : SELF_TIP;
    }
}
