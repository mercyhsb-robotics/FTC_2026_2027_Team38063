package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;

/**
 * ADD 2026-12-18 (field log 12-18 12:17:50: every INIT opened the menu on RED again, and the robot ran RED on the BLUE start):
 * the Auto Route Picker's last route, alliance and park side, kept in static fields from one INIT to the next until the app restarts.
 * The next INIT opens on them if the route is still in the catalog (checked by {@link RoutePicker#restore}). Pure Java.
 */
public final class MenuMemory {
    private static String routeId;
    private static Alliance alliance;
    private static ParkSide parkSide;

    private MenuMemory() {
    }

    /** Keeps the picker's choice now (call every INIT loop and at PLAY). */
    public static synchronized void remember(RoutePicker picker) {
        routeId = picker.choice().route.id();
        alliance = picker.alliance();
        parkSide = picker.parkSideToRemember();
    }

    /** Opens {@code picker} on the kept choice; false (picker unchanged) if nothing is kept or the route is no longer in its list. */
    public static synchronized boolean restoreInto(RoutePicker picker) {
        return routeId != null && picker.restore(routeId, alliance, parkSide);
    }

    /** "FLOWER_COLLECT_PARK, BLUE, park LEFT", or "nothing" before the first INIT (for the Act log). */
    public static synchronized String describe() {
        return routeId == null ? "nothing" : routeId + ", " + alliance + ", park " + parkSide;
    }

    /** Forgets the kept choice (as after an app restart). */
    public static synchronized void clear() {
        routeId = null;
        alliance = null;
        parkSide = null;
    }
}
