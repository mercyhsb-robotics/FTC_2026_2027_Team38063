package org.firstinspires.ftc.teamcode.dashboard;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import com.kinetic.Kinetic;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * Lets the laptop pick the Auto Route Picker's route ("Auto/Route" dropdown) and alliance (Kinetic's Red / Blue chip) while the
 * gamepad keeps working: the last change wins. Also shows the chosen route's set, park side, start pose, plan and verdict.
 *
 * <p>Both exist from startup ({@link #registerChoosers}), so the drive coach can pick before INIT. When an INIT opens, a laptop
 * pick made since the robot last wrote them wins over MenuMemory ({@link #adoptLaptopPick}).
 */
public final class RouteMenuSync {
    private static final String ROUTE = "Auto/Route";

    /**
     * Route id and alliance ("RED", "BLUE", "" = none) the robot last wrote, kept from one INIT to the next (null = not written
     * yet). A different value at INIT was picked on the laptop.
     */
    private static volatile String sentRoute;
    private static volatile String sentAlliance;

    private final String[] ids;
    private String lastRoute;
    private String lastAlliance;
    /** Route, alliance and park side of the plan last sent to "Field/Auto". */
    private String lastPlanKey;

    /** @param routes the same list the picker was built from (RouteCatalog.all()) */
    public RouteMenuSync(List<AutoRoute> routes) {
        ids = idsOf(routes);
    }

    private static String[] idsOf(List<AutoRoute> routes) {
        String[] out = new String[routes.size()];
        for (int i = 0; i < out.length; i++) {
            out[i] = routes.get(i).id();
        }
        return out;
    }

    /** Startup: creates the dropdown (the same options as {@link #sync}) and the alliance chip before any OpMode runs. */
    static void registerChoosers(List<AutoRoute> routes) {
        DashboardHooks.send(() -> {
            String[] ids = idsOf(routes);
            sentRoute = Kinetic.chooser(ROUTE, ids, ids[0]);
            sentAlliance = dashAlliance();
        });
    }

    /**
     * INIT, after MenuMemory was restored and before the gamepad is read: puts a route or alliance picked on the laptop into the
     * picker. Returns what was taken, for the Act log ("" = nothing). Never throws.
     */
    public String adoptLaptopPick(RoutePicker picker) {
        if (!DashboardHooks.linkOn()) {
            return "";
        }
        try {
            String taken = "";
            String dashRoute = Kinetic.chooser(ROUTE, ids, ids[picker.routeIndex()]);
            if (pickedOnLaptop(dashRoute, sentRoute) && select(picker, dashRoute)) {
                taken = dashRoute;
            }
            String dashAlliance = dashAlliance();
            if (pickedOnLaptop(dashAlliance, sentAlliance) && !dashAlliance.isEmpty()) {
                picker.setAlliance(Alliance.valueOf(dashAlliance));
                taken = taken.isEmpty() ? dashAlliance : taken + ", " + dashAlliance;
            }
            return taken;
        } catch (Throwable t) {
            return "";
        }
    }

    /** Kinetic's match-wide alliance as "RED", "BLUE", or "" (none picked yet). */
    private static String dashAlliance() {
        String a = Kinetic.alliance();
        return a == null ? "" : a.toUpperCase(Locale.ROOT);
    }

    /** True if the dashboard reads a value the robot did not write last. False before the robot wrote one. */
    static boolean pickedOnLaptop(String dashValue, String robotWrote) {
        return robotWrote != null && dashValue != null && !dashValue.equals(robotWrote);
    }

    /** Selects the route with this id; false if there is none. */
    private boolean select(RoutePicker picker, String id) {
        int i = Arrays.asList(ids).indexOf(id);
        if (i >= 0) {
            picker.select(i);
        }
        return i >= 0;
    }

    /** Tests: forgets what the robot wrote (as after an app restart). */
    static void resetSent() {
        sentRoute = null;
        sentAlliance = null;
    }

    /** Call once per INIT loop, after {@code picker.buttons(...)}. Never throws. */
    public void sync(RoutePicker picker) {
        try {
            String dashRoute = Kinetic.chooser(ROUTE, ids, ids[picker.routeIndex()]);
            String dashAlliance = dashAlliance();
            if (pickedOnLaptop(dashRoute, lastRoute)) {
                select(picker, dashRoute);
            }
            if (pickedOnLaptop(dashAlliance, lastAlliance) && !dashAlliance.isEmpty()) {
                picker.setAlliance(Alliance.valueOf(dashAlliance));
            }
            lastRoute = ids[picker.routeIndex()];
            lastAlliance = picker.alliance().name();
            Kinetic.put(ROUTE, lastRoute);
            // the chip follows the robot in competition mode too (nothing is sent then, but the chip keeps it)
            Kinetic.setAlliance(lastAlliance);
            sentAlliance = lastAlliance;
            if (DashboardHooks.linkOn()) {   // in competition mode put() writes nothing
                sentRoute = lastRoute;
            }
            RoutePicker.Choice c = picker.choice();
            Kinetic.put("Auto/Set", picker.routeSet().title);
            Kinetic.put("Auto/Title", c.route.title());
            Kinetic.put("Auto/Placement", c.placement);
            String park = picker.parkLine();
            Kinetic.put("Auto/Park", park == null ? "" : park);
            Kinetic.put("Auto/Errors", c.errors);
            Kinetic.put("Auto/Warnings", c.warnings);
            DashboardHooks.start(c.route.startPose());
            String planKey = lastRoute + "/" + lastAlliance + "/" + picker.parkSide();
            if (!planKey.equals(lastPlanKey)) {
                lastPlanKey = planKey;
                DashboardHooks.plan(c, picker.alliance());
            }
        } catch (Throwable t) {
            Kinetic.warn("dashboard", "Route menu sync failed: " + t);
        }
    }
}
