package org.firstinspires.ftc.teamcode.logic.run;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TipCameraPolicy;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * INIT screen logic of the Route Picker: which route and alliance are chosen, and may the robot start. Routes are for RED; BLUE flips them.
 * The routes come in sets ({@link RouteSet}): LB / RB pick the set, the D-pad steps through the routes of that set only.
 * A route keeps its menu number (Route 17/36) in every set.
 * SAFETY: the robot REFUSES to start ({@link Readiness#refusal}) on a route ERROR, or if it waits for a tip and the Limelight is down.
 */
public final class RoutePicker {

    /** What is known about one choice of route and alliance. */
    public static final class Choice {
        /** The route in the frame of the chosen alliance. */
        public final AutoRoute route;
        /** The route played through (poses, times, points, who tips). */
        public final RouteAnalysis analysis;
        /** Every finding of the route checker, ERRORs and WARNs. */
        public final List<Issue> issues;
        public final int errors;
        public final int warnings;
        /** Where to put the robot, in plain words (docs and laptop). */
        public final String placement;
        /** Where to put the robot, short (Driver Station menu). */
        public final String placementShort;
        /** The short route name for the Driver Station menu. */
        public final String menuName;
        /** True if the route has a WAIT_FOR_TIP step. */
        public final boolean waitsForTip;
        private final Map<VisionFrame.Status, TipCameraPolicy.Finding> policies = new EnumMap<VisionFrame.Status, TipCameraPolicy.Finding>(VisionFrame.Status.class);

        Choice(AutoRoute route, RouteAnalysis analysis, List<Issue> issues, String placement, String placementShort) {
            this.route = route;
            this.analysis = analysis;
            this.issues = issues;
            int e = 0;
            for (Issue i : issues) {
                if (i.isError()) {
                    e++;
                }
            }
            this.errors = e;
            this.warnings = issues.size() - e;
            this.placement = placement;
            this.placementShort = placementShort;
            this.menuName = RouteMenuNames.of(route);
            boolean waits = false;
            for (Step s : route.steps()) {
                waits |= s.kind() == StepKind.WAIT_FOR_TIP;
            }
            this.waitsForTip = waits;
        }

        /** What {@link TipCameraPolicy} says about this route when the camera reports {@code camera} (worked out once, then kept). */
        public TipCameraPolicy.Finding cameraPolicy(VisionFrame.Status camera) {
            TipCameraPolicy.Finding f = policies.get(camera);
            if (f == null) {
                f = TipCameraPolicy.atInit(route, camera);
                policies.put(camera, f);
            }
            return f;
        }
    }

    /** Whether the robot may start with this choice, and what to tell the drive team. */
    public static final class Readiness {
        /** Null if the robot may start; otherwise the reason it refuses, in plain words. */
        public final String refusal;
        /** The same reason in a few words, for the menu's first line (null if the robot may start). */
        public final String shortRefusal;
        /** Things that do not stop the robot but that the drive team should know. */
        public final List<String> warnings;
        /** True if the camera is down and the route will skip the volleys that need it (it still runs). */
        public final boolean cameraWarning;

        Readiness(String refusal, String shortRefusal, List<String> warnings, boolean cameraWarning) {
            this.cameraWarning = cameraWarning;
            this.refusal = refusal;
            this.shortRefusal = shortRefusal;
            this.warnings = Collections.unmodifiableList(warnings);
        }

        public boolean canStart() {
            return refusal == null;
        }
    }

    /** Routes to open on, best first: the safest shooting routes (docs/AUTOS.md; the robot never moves, then a slide off the wall, then a park). */
    static final String[] FIRST_RUN_IDS = {SelfTipRoutes.SHOOT_ONLY, SelfTipRoutes.SHOOT_SLIDE_OFF, SelfTipRoutes.ANCHOR_SHOOT_PARK};

    private final List<AutoRoute> routes;
    private final Map<String, Choice> cache = new HashMap<String, Choice>();
    private int index;
    private Alliance alliance;
    /** The sets that have routes, in menu order, and the list positions of each set's routes. */
    private final List<RouteSet> sets = new ArrayList<RouteSet>();
    private final List<List<Integer>> setRoutes = new ArrayList<List<Integer>>();
    /** The set shown now (position in {@link #sets}). */
    private int set;
    /** The route last chosen in each set: changing set goes back to it. */
    private final int[] lastInSet;
    private final ButtonPress previousPress = new ButtonPress();
    private final ButtonPress nextPress = new ButtonPress();
    private final ButtonPress previousSetPress = new ButtonPress();
    private final ButtonPress nextSetPress = new ButtonPress();
    private final ButtonPress redPress = new ButtonPress();
    private final ButtonPress bluePress = new ButtonPress();

    /** @param routes the routes to choose from, authored for RED (as in {@code RouteCatalog.all()}); at least one */
    public RoutePicker(List<AutoRoute> routes, Alliance initialAlliance) {
        if (routes.isEmpty()) {
            throw new IllegalArgumentException("there is no route to pick");
        }
        this.routes = Collections.unmodifiableList(new ArrayList<AutoRoute>(routes));
        this.alliance = initialAlliance;
        for (RouteSet rs : RouteSet.values()) {
            List<Integer> members = new ArrayList<Integer>();
            for (int i = 0; i < this.routes.size(); i++) {
                if (RouteSet.of(this.routes.get(i)) == rs) {
                    members.add(i);
                }
            }
            if (!members.isEmpty()) {
                sets.add(rs);
                setRoutes.add(members);
            }
        }
        lastInSet = new int[sets.size()];
        for (int k = 0; k < sets.size(); k++) {
            lastInSet[k] = setRoutes.get(k).get(0);    // each set opens on its first route
        }
        select(firstRunnableIndex());
    }

    /**
     * The route to open on: never one the picker refuses. Best first: the first runs ({@link #FIRST_RUN_IDS}), then any
     * TIP 1 route without a camera wait, then any route without a camera wait, then any route without ERRORs, else 0 (all refused).
     * A route counts only with no ERROR for RED and BLUE (the pick survives an alliance toggle). The buttons reach every route.
     */
    private int firstRunnableIndex() {
        for (String id : FIRST_RUN_IDS) {
            for (int i = 0; i < routes.size(); i++) {
                if (routes.get(i).id().equals(id) && isRunnable(routes.get(i), false)) {
                    return i;
                }
            }
        }
        for (int pass = 0; pass < 3; pass++) {
            for (int i = 0; i < routes.size(); i++) {
                AutoRoute r = routes.get(i);
                boolean titleOk = pass > 0 || r.title().startsWith("TIP 1");
                if (titleOk && isRunnable(r, pass < 2)) {
                    return i;
                }
            }
        }
        return 0;
    }

    /** True if the RED route has no ERROR for either alliance; {@code noCameraWait} also rules out a route that waits for the tip. */
    private boolean isRunnable(AutoRoute red, boolean noCameraWait) {
        for (Alliance a : Alliance.values()) {
            Choice c = choiceOf(red, a);
            if (c.errors > 0 || (noCameraWait && c.waitsForTip)) {
                return false;
            }
        }
        return true;
    }

    // ---- choosing ----------------------------------------------------------------------------------------------------

    /** {@link #buttons(boolean, boolean, boolean, boolean, boolean, boolean)} with the set buttons up. */
    public void buttons(boolean previousRoute, boolean nextRoute, boolean red, boolean blue) {
        buttons(false, false, previousRoute, nextRoute, red, blue);
    }

    /**
     * Call once per INIT loop with the six buttons as they are NOW (true = held down). A button counts when it goes down.
     * Set buttons: previous / next set (wraps), back to the route last chosen there. Route buttons: previous / next route
     * in this set (wraps inside the set).
     */
    public void buttons(boolean previousSet, boolean nextSet, boolean previousRoute, boolean nextRoute, boolean red, boolean blue) {
        if (previousSetPress.pressed(previousSet)) {
            changeSet(-1);
        }
        if (nextSetPress.pressed(nextSet)) {
            changeSet(1);
        }
        if (previousPress.pressed(previousRoute)) {
            stepInSet(-1);
        }
        if (nextPress.pressed(nextRoute)) {
            stepInSet(1);
        }
        if (redPress.pressed(red)) {
            alliance = Alliance.RED;
        }
        if (bluePress.pressed(blue)) {
            alliance = Alliance.BLUE;
        }
    }

    /** Goes {@code step} sets on (-1 = back), wrapping, to the route last chosen in that set. */
    private void changeSet(int step) {
        set = Math.floorMod(set + step, sets.size());
        index = lastInSet[set];
    }

    /** Goes {@code step} routes on (-1 = back) inside the set shown, wrapping inside it. */
    private void stepInSet(int step) {
        List<Integer> members = setRoutes.get(set);
        int at = Math.floorMod(members.indexOf(index) + step, members.size());
        index = members.get(at);
        lastInSet[set] = index;
    }

    /** Jumps to the route at {@code routeIndex} (from the laptop dashboard's menu) and its set; an index outside the list is ignored. */
    public void select(int routeIndex) {
        if (routeIndex >= 0 && routeIndex < routes.size()) {
            index = routeIndex;
            for (int k = 0; k < sets.size(); k++) {
                if (setRoutes.get(k).contains(routeIndex)) {
                    set = k;
                }
            }
            lastInSet[set] = index;
        }
    }

    /** Sets the alliance (from the laptop dashboard's menu), like the RED / BLUE buttons. */
    public void setAlliance(Alliance alliance) {
        if (alliance != null) {
            this.alliance = alliance;
        }
    }

    public Alliance alliance() {
        return alliance;
    }

    /** Position in the list, from 0. */
    public int routeIndex() {
        return index;
    }

    public int routeCount() {
        return routes.size();
    }

    /** The set shown now. */
    public RouteSet routeSet() {
        return sets.get(set);
    }

    /** Position of the set shown, from 0 (only sets that have routes count). */
    public int setIndex() {
        return set;
    }

    /** Number of sets that have routes (4 with the catalog). */
    public int setCount() {
        return sets.size();
    }

    /** The menu numbers (from 1) of the routes in the set shown. */
    public List<Integer> routeNumbersInSet() {
        List<Integer> out = new ArrayList<Integer>();
        for (int i : setRoutes.get(set)) {
            out.add(i + 1);
        }
        return out;
    }

    /** "SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES": every set title, in order. */
    public static String setTitles() {
        StringBuilder b = new StringBuilder();
        for (RouteSet rs : RouteSet.values()) {
            b.append(b.length() == 0 ? "" : ", ").append(rs.title);
        }
        return b.toString();
    }

    /** What is known about the chosen route and alliance (worked out once, then kept). */
    public Choice choice() {
        return choiceOf(routes.get(index), alliance);
    }

    private Choice choiceOf(AutoRoute red, Alliance alliance) {
        String key = red.id() + "/" + alliance;
        Choice c = cache.get(key);
        if (c == null) {
            AutoRoute mine = red.forAlliance(alliance);
            c = new Choice(mine, mine.analyze(), RouteValidator.check(mine), StartPlacement.placementText(mine), StartPlacement.shortText(mine));
            cache.put(key, c);
        }
        return c;
    }

    // ---- may it start? -----------------------------------------------------------------------------------------------

    /** Whether the robot may start with the chosen route when the Limelight reports {@code camera}. */
    public Readiness readiness(VisionFrame.Status camera) {
        Choice c = choice();
        List<String> warnings = new ArrayList<String>();
        String refusal = null;
        String shortRefusal = null;
        if (c.errors > 0) {
            shortRefusal = c.errors + " route ERROR" + (c.errors == 1 ? "" : "S") + ": pick another route";
            Issue first = null;
            for (Issue i : c.issues) {
                if (i.isError()) {
                    first = i;
                    break;
                }
            }
            refusal = "this route has " + c.errors + " ERROR" + (c.errors == 1 ? "" : "S") + " from the route checker, so it breaks a rule or cannot work. The first: "
                    + first + ". Fix the route (or pick another) before the match.";
        }
        TipCameraPolicy.Finding policy = c.cameraPolicy(camera);
        String cameraRefusal = null;
        boolean cameraWarning = false;
        if (policy.verdict == TipCameraPolicy.Verdict.REFUSE) {
            cameraRefusal = "the Limelight camera is not working and this route needs it: " + policy.message;
        } else if (c.waitsForTip && camera != VisionFrame.Status.OK) {
            cameraRefusal = "this route waits for the HIVE to tip, and the Limelight is not working (" + TipCameraPolicy.reason(camera)
                    + "), so it could never see the tip. Fix the camera or pick a route that does not wait.";
        } else if (policy.verdict == TipCameraPolicy.Verdict.WARN) {
            warnings.add(policy.message);
            cameraWarning = true;
        }
        if (cameraRefusal != null) {
            refusal = refusal == null ? cameraRefusal : refusal + "  ALSO " + cameraRefusal;
            String cameraShort = "camera not working, this route needs it";
            shortRefusal = shortRefusal == null ? cameraShort : shortRefusal + "; " + cameraShort;
        }
        if (c.warnings > 0) {
            warnings.add(c.warnings + " WARN" + (c.warnings == 1 ? "" : "S") + " from the route checker: probably fine, check them on the field.");
        }
        return new Readiness(refusal, shortRefusal, warnings, cameraWarning);
    }

    /** Why the Pinpoint cannot be trusted (null if READY). {@code status} is its DeviceStatus name; a loose cable still reads, so ask it. */
    public static String pinpointProblem(String status) {
        if ("READY".equals(status)) {
            return null;
        }
        return "the Pinpoint reports " + status + ", not READY: wait a moment, or check its I2C cable and both pod cables";
    }

    /**
     * The camera status to decide on at PLAY ({@code AutoPlanning.Run.PLAY_GRACE_SEC}). One bad frame is normal, so a camera that was OK at most {@code graceSec} (s) ago
     * still counts as OK; the route's own camera checks still stop any volley that needs it. Clocks in s; NaN = never OK.
     */
    public static VisionFrame.Status playCamera(VisionFrame.Status now, double nowSec, double lastOkSec, double graceSec) {
        return now != VisionFrame.Status.OK && okRecently(nowSec, lastOkSec, graceSec) ? VisionFrame.Status.OK : now;
    }

    /** True if something was last OK at most {@code graceSec} (s) before {@code nowSec} (s). NaN = never OK = false. */
    public static boolean okRecently(double nowSec, double lastOkSec, double graceSec) {
        return nowSec - lastOkSec <= graceSec;
    }

    // ---- the screen --------------------------------------------------------------------------------------------------

    /** The lines of the INIT screen when odometry works. See {@link #screen(VisionFrame.Status, String)}. */
    public List<String> screen(VisionFrame.Status camera) {
        return screen(camera, null);
    }

    /**
     * The INIT screen, short: the verdict, alliance, route, where to place the robot, time and points, the buttons.
     * Extra lines only when something is wrong. The full route checker findings are in docs/autos and on the laptop.
     * @param odometryFailure null if Pedro and the Pinpoint started; otherwise why they did not (then EVERY route is refused).
     */
    public List<String> screen(VisionFrame.Status camera, String odometryFailure) {
        Choice c = choice();
        Readiness ready = readiness(camera);
        List<String> out = new ArrayList<String>();
        // The verdict goes first: the phone screen is short and this is the line the driver must see.
        if (odometryFailure != null) {
            out.add(">>> REFUSED, EVERY route: odometry failed (" + odometryFailure + "). Check \"" + HardwareNames.PINPOINT
                    + "\" in the Robot Configuration and its cables, restart the app. Use Manual TeleOp meanwhile.");
        } else {
            out.add(ready.canStart() ? ">>> READY: place the robot, press PLAY" : ">>> REFUSED: " + ready.shortRefusal);
        }
        out.add(alliance + " alliance");
        out.add(setLine());
        out.add("Route " + (index + 1) + "/" + routes.size() + ": " + c.menuName);
        String tile = c.route.startTile();
        out.add("Start" + (tile.isEmpty() ? "" : " " + tile) + ": " + c.placementShort);
        RouteAnalysis a = c.analysis;
        // the same rounding as the printed route pages
        String plan = String.format(Locale.ROOT, "About %d s, %d points",
                org.firstinspires.ftc.teamcode.logic.render.RouteStepList.aboutSeconds(a.totalSeconds()), a.points());
        if (a.partnerTipAssumed() && !Double.isInfinite(a.latestPartnerTipSec())) {
            // the latest tip less a little for the camera's frame timing: the time to tell the partner
            plan += String.format(Locale.ROOT, ", partner must tip by %.1f s", PartnerTeamRoutes.quotedLatestTip(a));
        }
        out.add(plan);
        String cameraLine = cameraLine(camera, ready.cameraWarning, hasTopUp(a));
        if (cameraLine != null) {
            out.add(cameraLine);
        }
        out.add(buttonsLine());
        return out;
    }

    /**
     * One short camera line whenever the Limelight is not OK (null when it is), for every route: even a start-cell-only route loses
     * camera aim. Adds what the route loses: shots after a tip (WARN), or the top-up volley.
     */
    static String cameraLine(VisionFrame.Status camera, boolean tipShotsSkipped, boolean hasTopUp) {
        if (camera == VisionFrame.Status.OK) {
            return null;
        }
        String line = "Camera " + camera + ": check cable, power, name";
        if (tipShotsSkipped) {
            line += "; shots after a tip are skipped";
        } else if (hasTopUp) {
            line += "; the top-up volley is skipped";
        }
        return line;
    }

    /** True if the route has a top-up volley (not after a tip, cell not up): the runner skips it with no camera. */
    private static boolean hasTopUp(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot && !info.tipDependent && !info.targetWasUp) {
                return true;
            }
        }
        return false;
    }

    /** "Set 2/4: PARTNER TIP (routes 13-30); LB/RB: set": the set shown, its route numbers and the set buttons. */
    public String setLine() {
        List<Integer> numbers = routeNumbersInSet();
        int first = numbers.get(0);
        int last = numbers.get(numbers.size() - 1);
        String which;
        if (numbers.size() == 1) {
            which = "route " + first;
        } else if (last - first + 1 == numbers.size()) {
            which = "routes " + first + "-" + last;
        } else {
            which = numbers.size() + " routes";     // not side by side in the list (never with the catalog)
        }
        return "Set " + (set + 1) + "/" + sets.size() + ": " + routeSet().title + " (" + which + "); " + setButtons() + ": set";
    }

    /** "LB/RB": the previous and next set buttons, short. */
    static String setButtons() {
        return Controls.MENU_PREVIOUS_SET_BUTTON.shortLabel() + "/" + Controls.MENU_NEXT_SET_BUTTON.shortLabel();
    }

    /** "D-pad up/down: route   left: RED   right: BLUE" (says "D-pad" once when all four buttons are on the D-pad). */
    static String buttonsLine() {
        String prev = Controls.MENU_PREVIOUS_ROUTE_BUTTON.label();
        String next = Controls.MENU_NEXT_ROUTE_BUTTON.label();
        String red = Controls.ALLIANCE_RED_BUTTON.label();
        String blue = Controls.ALLIANCE_BLUE_BUTTON.label();
        String pad = "D-pad ";
        if (prev.startsWith(pad) && next.startsWith(pad) && red.startsWith(pad) && blue.startsWith(pad)) {
            next = next.substring(pad.length());
            red = red.substring(pad.length());
            blue = blue.substring(pad.length());
        }
        return prev + "/" + next + ": route   " + red + ": RED   " + blue + ": BLUE";
    }
}
