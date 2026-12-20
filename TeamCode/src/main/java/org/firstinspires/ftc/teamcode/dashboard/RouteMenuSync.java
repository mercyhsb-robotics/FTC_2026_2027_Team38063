package org.firstinspires.ftc.teamcode.dashboard;

import java.util.List;

import com.kinetic.Kinetic;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * Lets the Kinetic dashboard pick the Auto Route Picker's route (the "Auto/Route" dropdown) and alliance (Kinetic's match-wide
 * Red / Blue chip, {@code Kinetic.alliance()}, since Kinetic 1.9.6), while the gamepad keeps working: whichever changed last wins. The route list is in menu order, so it is
 * grouped by set; a route picked here also picks its set. Also shows the set ("Auto/Set"), the park side ("Auto/Park"), the chosen route's start pose,
 * its plan ("Field/Auto") and its verdict text. Call {@link #sync} once per INIT loop, after {@code picker.buttons(...)}.
 *
 * <p>ADD 2026-12-18 (Kinetic brief item 1): the two dropdowns exist from startup ({@link #registerChoosers}), so the drive coach can
 * pick on the laptop in the pit or queue, before INIT. Who wins when an INIT opens ({@link #adoptLaptopPick}, in {@code init()}):
 * <ol>
 * <li>a laptop pick made since the robot last wrote the dropdowns (the last INIT, or startup) wins over MenuMemory;</li>
 * <li>otherwise MenuMemory's route and alliance (the last INIT's) stay;</li>
 * <li>the driver's gamepad changes during INIT always win, and {@link #sync} pushes them back to the laptop dropdowns.</li>
 * </ol>
 * After that, whichever side changed last wins, as before.
 */
public final class RouteMenuSync {
    private static final String ROUTE = "Auto/Route";

    /**
     * Route id and alliance ("RED", "BLUE", "" = none) the robot last wrote to the dropdown and the alliance chip (startup or
     * {@link #sync}), kept from one INIT to the next. One that reads something else at INIT was changed on the laptop since.
     * Null = not written yet.
     */
    private static volatile String sentRoute;
    private static volatile String sentAlliance;

    private final String[] ids;
    private String lastRoute;
    private String lastAlliance;
    /** Route id and alliance of the plan last sent to "Field/Auto". */
    private String lastPlanKey;

    /** @param routes the same list the picker was built from (RouteCatalog.all()) */
    public RouteMenuSync(List<AutoRoute> routes) {
        ids = idsOf(routes);
    }

    private static String[] idsOf(List<AutoRoute> routes) {
        String[] out = new String[routes.size()];
        for (int i = 0; i < routes.size(); i++) {
            out[i] = routes.get(i).id();
        }
        return out;
    }

    /**
     * Startup (DashboardSetup): creates the "Auto/Route" dropdown (same option array as {@link #sync}; a different array would
     * redefine its options) and Kinetic's alliance chip topic before any OpMode runs. Nothing in competition mode; never throws.
     *
     * @param routes the list the picker is built from (RouteCatalog.all())
     */
    public static void registerChoosers(List<AutoRoute> routes) {
        try {
            if (Kinetic.isCompetitionMode() || routes.isEmpty()) {
                return;
            }
            String[] ids = idsOf(routes);
            sentRoute = Kinetic.chooser(ROUTE, ids, ids[0]);
            sentAlliance = dashAlliance();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /**
     * INIT, after {@code MenuMemory.restoreInto(picker)} and before the first INIT loop: a route or alliance picked on the laptop
     * since the robot last wrote the dropdowns goes into the picker (it wins over MenuMemory); anything else keeps the picker's
     * choice. Called before the gamepad is read, so a button pressed during INIT still wins. Nothing in competition mode; never
     * throws.
     *
     * @return what was taken from the laptop, for the Act log ("" = nothing)
     */
    public String adoptLaptopPick(RoutePicker picker) {
        try {
            if (Kinetic.isCompetitionMode()) {
                return "";
            }
            String taken = "";
            String dashRoute = Kinetic.chooser(ROUTE, ids, ids[picker.routeIndex()]);
            int route = indexOf(ids, dashRoute);
            if (pickedOnLaptop(dashRoute, sentRoute) && route >= 0) {
                picker.select(route);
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
        return a == null ? "" : a.toUpperCase(java.util.Locale.ROOT);
    }

    /** True if the dropdown reads a value the robot did not write last (the laptop changed it). False before the robot wrote it. */
    static boolean pickedOnLaptop(String dashValue, String robotWrote) {
        return robotWrote != null && dashValue != null && !dashValue.equals(robotWrote);
    }

    private static int indexOf(String[] options, String value) {
        for (int i = 0; i < options.length; i++) {
            if (options[i].equals(value)) {
                return i;
            }
        }
        return -1;
    }

    /** Tests: forgets what the robot wrote (as after an app restart). */
    static void resetSent() {
        sentRoute = null;
        sentAlliance = null;
    }

    public void sync(RoutePicker picker) {
        try {
            String robotRoute = ids[picker.routeIndex()];
            String dashRoute = Kinetic.chooser(ROUTE, ids, robotRoute);
            String dashAlliance = dashAlliance();
            if (lastRoute != null && dashRoute != null && !dashRoute.equals(lastRoute)) {
                for (int i = 0; i < ids.length; i++) {
                    if (ids[i].equals(dashRoute)) {
                        picker.select(i);
                    }
                }
            }
            if (lastAlliance != null && !dashAlliance.isEmpty() && !dashAlliance.equals(lastAlliance)) {
                picker.setAlliance(Alliance.valueOf(dashAlliance));
            }
            lastRoute = ids[picker.routeIndex()];
            lastAlliance = picker.alliance().name();
            Kinetic.put(ROUTE, lastRoute);
            // The chip follows the robot; set in competition mode too (nothing is sent then, but the chip keeps it).
            Kinetic.setAlliance(lastAlliance);
            sentAlliance = lastAlliance;
            if (!Kinetic.isCompetitionMode()) {   // in competition mode put() writes nothing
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
            // The whole route plan: sent only when the route, alliance or park side changes.
            String planKey = lastRoute + "/" + lastAlliance + "/" + picker.parkSide();
            if (!planKey.equals(lastPlanKey)) {
                lastPlanKey = planKey;
                DashboardHooks.plan(c, picker.alliance());
            }
        } catch (Throwable t) {
            Kinetic.log("warn", "dashboard", "Route menu sync failed: " + t);
        }
    }
}
