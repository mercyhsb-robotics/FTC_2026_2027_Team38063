package org.firstinspires.ftc.teamcode.logic.run;

import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TipCameraPolicy;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * INIT menu of the Auto Route Picker: which route, alliance and park side are chosen, and may the robot start. Routes are written for
 * RED; BLUE turns them. LB / RB pick a set ({@link RouteSet}), the D-pad a route in it, X the end of the LOADING ZONE to park at.
 * SAFETY: the robot REFUSES to start ({@link Readiness#refusal}) on a route ERROR, or if it waits for a tip and the Limelight is down.
 */
public final class RoutePicker {

    /** What is known about one choice of route and alliance. */
    public static final class Choice {
        /** The route in the frame of the chosen alliance. */
        public final AutoRoute route;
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
            int errorCount = 0;
            boolean waits = false;
            for (Issue i : issues) {
                errorCount += i.isError() ? 1 : 0;
            }
            for (Step s : route.steps()) {
                waits |= s.kind() == StepKind.WAIT_FOR_TIP;
            }
            this.errors = errorCount;
            this.warnings = issues.size() - errorCount;
            this.placement = placement;
            this.placementShort = placementShort;
            this.menuName = RouteMenuNames.of(route);
            this.waitsForTip = waits;
        }

        /** What {@link TipCameraPolicy} says about this route with the camera in this state. */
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
        /** Null if the robot may start; otherwise why not. */
        public final String refusal;
        /** The same in a few words, for the menu's first line. */
        public final String shortRefusal;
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

    /** Builds a route for the other end of the LOADING ZONE ({@link RouteCatalog#withParkSide}); null = that route's park is fixed. */
    interface ParkSideRoutes {
        AutoRoute build(AutoRoute planned, ParkSide side);
    }

    /** The route to open on if it runs: it needs no camera wait. */
    static final String FIRST_RUN_ID = FlowerRoutes.FLOWER_COLLECT_PARK;

    final List<AutoRoute> routes;
    private final Map<String, Choice> cache = new HashMap<String, Choice>();
    private int index;
    private Alliance alliance;
    /** The sets that have routes, in menu order, and the list positions of each set's routes. */
    final List<RouteSet> sets = new ArrayList<RouteSet>();
    private final List<List<Integer>> setRoutes = new ArrayList<List<Integer>>();
    /** The set shown (position in {@link #sets}). */
    int set;
    /** The route last chosen in each set. */
    private final int[] lastInSet;
    private final ButtonPress previousPress = new ButtonPress();
    private final ButtonPress nextPress = new ButtonPress();
    private final ButtonPress previousSetPress = new ButtonPress();
    private final ButtonPress nextSetPress = new ButtonPress();
    private final ButtonPress redPress = new ButtonPress();
    private final ButtonPress bluePress = new ButtonPress();
    private final ButtonPress parkSidePress = new ButtonPress();
    private final ParkSideRoutes parkSideRoutes;
    /** The park side chosen for each route (by id); a route not in it parks on its planned side. */
    private final Map<String, ParkSide> chosenSides = new HashMap<String, ParkSide>();
    /** The route built for each route id and side (null = not offered: fixed park). */
    private final Map<String, AutoRoute> sideRoutes = new HashMap<String, AutoRoute>();
    /**
     * False while {@link #warmUpInBackground} still checks the other park side of each route (2.5 s on the Control Hub: a STOP during it
     * would hang the OpMode). The caches are shared with that thread: use them only inside {@code synchronized}, never while building.
     */
    private volatile boolean sidesChecked = true;
    private volatile long warmUpMs = -1;
    private volatile String warmUpError = "";
    /** A park side restored from the last INIT that still waits for its check. */
    private ParkSide pendingSide;
    private String pendingSideRouteId;
    private static final long NANOS_PER_MS = 1_000_000L;

    /** @param routes the routes to choose from, authored for RED (as in {@code RouteCatalog.all()}); at least one */
    public RoutePicker(List<AutoRoute> routes, Alliance initialAlliance) {
        this(routes, initialAlliance, RouteCatalog::withParkSide);
    }

    /** As above, with another source of park-side routes (tests). */
    RoutePicker(List<AutoRoute> routes, Alliance initialAlliance, ParkSideRoutes parkSideRoutes) {
        this.parkSideRoutes = parkSideRoutes;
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
            lastInSet[k] = setRoutes.get(k).get(0);
        }
        select(firstRunnableIndex());
    }

    /**
     * The route to open on, never one the picker refuses for RED or BLUE: FIRST_RUN_ID, else a SELF TIP route without a camera wait, else
     * any without a camera wait, else any without ERRORs, else 0.
     */
    private int firstRunnableIndex() {
        for (int pass = 0; pass < 4; pass++) {
            for (int i = 0; i < routes.size(); i++) {
                AutoRoute r = routes.get(i);
                boolean fits = pass == 0 ? r.id().equals(FIRST_RUN_ID) : pass > 1 || RouteSet.of(r) == RouteSet.SELF_TIP;
                if (fits && isRunnable(r, pass == 1 || pass == 2)) {
                    return i;
                }
            }
        }
        return 0;
    }

    /** True if the RED route has no ERROR for either alliance; {@code noCameraWait} also rules out a route that waits for the tip. */
    private boolean isRunnable(AutoRoute red, boolean noCameraWait) {
        for (Alliance a : Alliance.values()) {
            Choice c = choiceOf(red, a, null);
            if (c.errors > 0 || (noCameraWait && c.waitsForTip)) {
                return false;
            }
        }
        return true;
    }

    // ---- choosing ----

    /** Call once per INIT loop with the seven buttons as they are now (true = held down). A button counts when it goes down. */
    public void buttons(boolean previousSet, boolean nextSet, boolean previousRoute, boolean nextRoute, boolean red, boolean blue,
                        boolean parkSide) {
        applyPendingSide(false);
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
        if (parkSidePress.pressed(parkSide)) {
            ParkSide now = parkSide();
            if (now != null) {
                setParkSide(now.other());
            }
        }
    }

    // ---- park side ----

    /** The end of the LOADING ZONE the route shown parks at. Null for a fixed park (team routes). */
    public ParkSide parkSide() {
        AutoRoute red = routes.get(index);
        if (fixedPark(red)) {
            return null;
        }
        ParkSide chosen = chosenSides.get(red.id());
        return chosen != null ? chosen : ParkSide.of(red);
    }

    /** The side the route shown plans to park at (also for a fixed park); null if it never parks. */
    public ParkSide plannedParkSide() {
        return ParkSide.of(routes.get(index));
    }

    /** True if the route shown keeps the park agreed with its partner team. */
    public boolean fixedPark() {
        return fixedPark(routes.get(index));
    }

    private boolean fixedPark(AutoRoute red) {
        ParkSide planned = ParkSide.of(red);
        return planned == null || sideRoute(red, planned) == null;
    }

    /** Picks the end of the LOADING ZONE for the route shown, if that side is offered; true if it is the side now. */
    public boolean setParkSide(ParkSide side) {
        if (side == null || parkSideRefusal(side) != null) {
            return side != null && side == parkSide();
        }
        chosenSides.put(routes.get(index).id(), side);
        return true;
    }

    /** Null if the route shown may park at {@code side}; otherwise why not. */
    public String parkSideRefusal(ParkSide side) {
        if (!sidesChecked && side != null && !fixedPark() && side != plannedParkSide()) {
            return "still checking the " + side.label + " park (a few seconds after the app starts)";
        }
        return parkSideRefusalNow(side);
    }

    /** The same without waiting for the warm-up: builds the side here if needed. */
    private String parkSideRefusalNow(ParkSide side) {
        AutoRoute red = routes.get(index);
        if (fixedPark(red)) {
            return "this team route keeps the park agreed with its partner team (" + ParkSide.of(red).zoneEnd + ")";
        }
        for (Alliance a : Alliance.values()) {
            Choice c = choiceOf(red, a, side);
            if (c == null) {
                return "this route has no " + side.label + " park";
            }
            if (c.errors > 0) {
                return side.label + " (" + side.zoneEnd + ") has " + c.errors + " route ERROR" + (c.errors == 1 ? "" : "S") + " on " + a + ". The first: " + firstError(c);
            }
        }
        return null;
    }

    private static Issue firstError(Choice c) {
        for (Issue i : c.issues) {
            if (i.isError()) {
                return i;
            }
        }
        return null;
    }

    /** "Park: RIGHT (HIVE end); X: LEFT", or why the other side cannot be picked. Null if the route never parks. */
    public String parkLine() {
        ParkSide planned = plannedParkSide();
        if (planned == null) {
            return null;
        }
        if (fixedPark()) {
            return "Park: " + planned.zoneEnd + ", fixed (partner plan)";
        }
        ParkSide side = parkSide();
        String line = "Park: " + side.text() + "; ";
        if (!sidesChecked) {
            return line + side.other().label + ": checking";
        }
        if (parkSideRefusalNow(side.other()) == null) {
            return line + Controls.MENU_PARK_SIDE_BUTTON.shortLabel() + ": " + side.other().label;
        }
        return line + side.other().label + " not offered";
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

    /** Jumps to a route and its set (the laptop's menu); an index outside the list is ignored. */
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

    /** The set shown now. */
    public RouteSet routeSet() {
        return sets.get(set);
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

    /** What is known about the chosen route, alliance and park side (worked out once, then kept). */
    public Choice choice() {
        return choiceOf(routes.get(index), alliance, parkSide());
    }

    /** The route built for {@code side} (null = as planned); null if that side has no route. */
    private Choice choiceOf(AutoRoute red, Alliance alliance, ParkSide side) {
        AutoRoute built = side == null || side == ParkSide.of(red) ? red : sideRoute(red, side);
        if (built == null) {
            return null;
        }
        return cachedChoice(red.id() + "/" + alliance + "/" + (side == null ? ParkSide.of(red) : side), built, alliance);
    }

    /** The choice kept under {@code key}, else {@code built} worked out (outside the lock) and kept. */
    private Choice cachedChoice(String key, AutoRoute built, Alliance alliance) {
        synchronized (cache) {
            Choice c = cache.get(key);
            if (c != null) {
                return c;
            }
        }
        AutoRoute mine = built.forAlliance(alliance);
        Choice made = new Choice(mine, mine.analyze(), RouteValidator.check(mine), StartPlacement.placementText(mine), StartPlacement.shortText(mine));
        synchronized (cache) {
            Choice c = cache.get(key);
            if (c == null) {
                cache.put(key, made);
                c = made;
            }
            return c;
        }
    }

    /** The RED route {@code red} built to park at {@code side} (kept once built); null if it has none. */
    private AutoRoute sideRoute(AutoRoute red, ParkSide side) {
        String key = red.id() + "/" + side;
        synchronized (sideRoutes) {
            if (sideRoutes.containsKey(key)) {
                return sideRoutes.get(key);
            }
        }
        AutoRoute built = parkSideRoutes.build(red, side);
        synchronized (sideRoutes) {
            if (!sideRoutes.containsKey(key)) {
                sideRoutes.put(key, built);
            }
            return sideRoutes.get(key);
        }
    }

    // ---- warm-up and the last INIT's menu ----

    /**
     * Builds and checks the other park side of every route on a daemon thread, so init_loop never waits for it. Until it is done the
     * park line says "checking" and X does nothing.
     */
    public void warmUpInBackground() {
        if (!sidesChecked) {
            return;
        }
        sidesChecked = false;
        final long startNanos = System.nanoTime();
        Thread t = new Thread(() -> {
            try {
                warmSides();
            } catch (Throwable e) {
                warmUpError = String.valueOf(e);
            } finally {
                warmUpMs = (System.nanoTime() - startNanos) / NANOS_PER_MS;
                sidesChecked = true;
            }
        }, "RoutePicker warm-up");
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY);
        t.start();
    }

    private void warmSides() {
        for (AutoRoute red : routes) {
            ParkSide planned = ParkSide.of(red);
            if (!fixedPark(red)) {
                for (Alliance a : Alliance.values()) {
                    choiceOf(red, a, planned.other());
                }
            }
        }
    }

    /** True once the other park side is checked (always true without {@link #warmUpInBackground}). */
    public boolean sidesChecked() {
        return sidesChecked;
    }

    /** How long the warm-up took (ms); -1 while it runs or if it never ran. */
    public long warmUpMs() {
        return warmUpMs;
    }

    /** What stopped the warm-up early ("" = nothing). */
    public String warmUpError() {
        return warmUpError;
    }

    /**
     * Opens on the menu of the last INIT ({@link MenuMemory}). A park side still being checked is put in later ({@link #buttons},
     * {@link #finishRestore}). False (nothing changed) if there is no route with that id.
     */
    public boolean restore(String routeId, Alliance alliance, ParkSide side) {
        for (int i = 0; i < routes.size(); i++) {
            if (routes.get(i).id().equals(routeId)) {
                select(i);
                setAlliance(alliance);
                if (side != null && !fixedPark() && side != parkSide() && !setParkSide(side) && !sidesChecked) {
                    pendingSide = side;
                    pendingSideRouteId = routeId;
                }
                return true;
            }
        }
        return false;
    }

    /** The park side to keep for the next INIT. */
    ParkSide parkSideToRemember() {
        return pendingSide != null && routes.get(index).id().equals(pendingSideRouteId) ? pendingSide : parkSide();
    }

    /** PLAY: puts in a restored park side that still waits for its check. */
    public void finishRestore() {
        applyPendingSide(true);
    }

    /** A restored park side, once checked ({@code now}: without waiting). Dropped if the drive team has moved to another route. */
    private void applyPendingSide(boolean now) {
        if (pendingSide == null || (!sidesChecked && !now)) {
            return;
        }
        ParkSide side = pendingSide;
        pendingSide = null;
        if (routes.get(index).id().equals(pendingSideRouteId) && parkSideRefusalNow(side) == null) {
            chosenSides.put(pendingSideRouteId, side);
        }
    }

    // ---- may it start? ----

    /** Whether the robot may start with the chosen route when the Limelight reports {@code camera}. */
    public Readiness readiness(VisionFrame.Status camera) {
        Choice c = choice();
        List<String> warnings = new ArrayList<String>();
        String refusal = null;
        String shortRefusal = null;
        if (c.errors > 0) {
            shortRefusal = c.errors + " route ERROR" + (c.errors == 1 ? "" : "S");
            refusal = "this route has " + c.errors + " ERROR" + (c.errors == 1 ? "" : "S") + " from the route checker, so it breaks a rule or cannot work. The first: "
                    + firstError(c) + ". Fix the route (or pick another) before the match.";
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
            shortRefusal = shortRefusal == null ? "camera down, route needs it" : shortRefusal + ", camera down";
        } else if (shortRefusal != null) {
            shortRefusal += ": pick another";
        }
        if (c.warnings > 0) {
            warnings.add(c.warnings + " WARN" + (c.warnings == 1 ? "" : "S") + " from the route checker: probably fine, check them on the field.");
        }
        return new Readiness(refusal, shortRefusal, warnings, cameraWarning);
    }

    /** Why the Pinpoint cannot be trusted (null if READY). {@code status} is its DeviceStatus name. */
    public static String pinpointProblem(String status) {
        if ("READY".equals(status)) {
            return null;
        }
        return "the Pinpoint reports " + status + ", not READY: wait a moment, or check its I2C cable and both pod cables";
    }

    /** The camera status to decide on at PLAY: one bad frame is normal, so OK at most {@code graceSec} (s) ago still counts as OK. */
    public static VisionFrame.Status playCamera(VisionFrame.Status now, double nowSec, double lastOkSec, double graceSec) {
        return now != VisionFrame.Status.OK && okRecently(nowSec, lastOkSec, graceSec) ? VisionFrame.Status.OK : now;
    }

    /** True if something was last OK at most {@code graceSec} (s) before {@code nowSec} (s). NaN = never OK = false. */
    public static boolean okRecently(double nowSec, double lastOkSec, double graceSec) {
        return nowSec - lastOkSec <= graceSec;
    }

    // ---- the screen ----

    /**
     * The INIT screen, every line at most {@link ScreenText#MAX} characters, the verdict first.
     *
     * @param odometryFailure null if Pedro and the Pinpoint started; otherwise why not (then EVERY route is refused)
     */
    public List<String> screen(VisionFrame.Status camera, String odometryFailure) {
        Choice c = choice();
        Readiness ready = readiness(camera);
        RouteAnalysis a = c.analysis;
        List<String> out = new ArrayList<String>();
        if (odometryFailure != null) {
            out.add(">>> REFUSED: NO ODOMETRY, every route");
            out.add(odometryLine(odometryFailure));
        } else {
            out.add(ready.canStart() ? ">>> READY: place robot, press PLAY" : ">>> REFUSED: " + ready.shortRefusal);
        }
        String cameraLine = cameraLine(camera, ready.cameraWarning, hasTopUp(a));
        if (cameraLine != null) {
            out.add(cameraLine);
        }
        out.add(allianceLine());
        out.add(setLine());
        out.addAll(ScreenText.wrap("Route " + (index + 1) + "/" + routes.size() + ": " + c.menuName));
        String tile = c.route.startTile();
        out.addAll(ScreenText.wrap("Start" + (tile.isEmpty() ? "" : " " + tile) + ": " + c.placementShort));
        out.add(String.format(Locale.ROOT, "About %d s, %d points", RouteStepList.aboutSeconds(a.totalSeconds()), a.points()));
        if (a.partnerTipAssumed() && !Double.isInfinite(a.latestPartnerTipSec())) {
            out.add(String.format(Locale.ROOT, "Partner tip COMPLETE by %.1f s", PartnerTeamRoutes.quotedLatestTip(a)));
        }
        String parkLine = parkLine();
        if (parkLine != null) {
            out.add(parkLine);
        }
        out.add(buttonsLine());
        return out;
    }

    /** "RED alliance; D-pad right: BLUE". */
    private String allianceLine() {
        Alliance other = alliance.opposite();
        String button = (other == Alliance.RED ? Controls.ALLIANCE_RED_BUTTON : Controls.ALLIANCE_BLUE_BUTTON).label();
        return alliance + " alliance; " + button + ": " + other;
    }

    /** The second line of a REFUSED for no odometry: what failed and what to do. {@code failure} is the full reason (for the log). */
    public static String odometryLine(String failure) {
        String reports = "the Pinpoint reports ";
        if (failure.startsWith(reports)) {
            int end = failure.indexOf(',', reports.length());
            String status = "Pinpoint " + failure.substring(reports.length(), end < 0 ? failure.length() : end);
            return status.length() + ": check cables".length() <= ScreenText.MAX ? status + ": check cables" : ScreenText.fit(status);
        }
        if (failure.startsWith("the Pinpoint cannot be read")) {
            return "Pinpoint cannot be read: check cable";
        }
        if (failure.startsWith("the Pinpoint gyro drifts")) {
            return "Gyro drifts: hands off, STOP, INIT again";
        }
        if (failure.startsWith("NO DRIVE")) {
            return "NO DRIVE: check \"" + HardwareNames.PINPOINT + "\" config";
        }
        return ScreenText.fit(failure);
    }

    /** What the route loses while the Limelight is not OK; null when it is. */
    static String cameraLine(VisionFrame.Status camera, boolean tipShotsSkipped, boolean hasTopUp) {
        if (camera == VisionFrame.Status.OK) {
            return null;
        }
        String line = "Camera " + camera;
        if (tipShotsSkipped) {
            return line + ": tip shots skipped";
        }
        if (hasTopUp) {
            return line + ": top-up skipped";
        }
        return line + ": check cable";
    }

    /** True if the route has a top-up volley (at a cell the plan has seen tip): it is skipped with no camera. */
    private static boolean hasTopUp(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot && !info.tipDependent && !info.targetWasUp) {
                return true;
            }
        }
        return false;
    }

    /** "Set 2/4: PARTNER TIP (routes 3-5, 11)". */
    public String setLine() {
        List<Integer> numbers = routeNumbersInSet();
        StringBuilder which = new StringBuilder(numbers.size() == 1 ? "route " : "routes ");
        for (int k = 0; k < numbers.size(); ) {
            int end = k;
            while (end + 1 < numbers.size() && numbers.get(end + 1) == numbers.get(end) + 1) {
                end++;
            }
            which.append(k == 0 ? "" : ", ").append(numbers.get(k)).append(end > k ? "-" + numbers.get(end) : "");
            k = end + 1;
        }
        return "Set " + (set + 1) + "/" + sets.size() + ": " + routeSet().title + " (" + which + ")";
    }

    /** "LB/RB: set   D-pad up/down: route". */
    static String buttonsLine() {
        String prev = Controls.MENU_PREVIOUS_ROUTE_BUTTON.label();
        String next = Controls.MENU_NEXT_ROUTE_BUTTON.label();
        String pad = "D-pad ";
        if (prev.startsWith(pad) && next.startsWith(pad)) {
            next = next.substring(pad.length());
        }
        return Controls.MENU_PREVIOUS_SET_BUTTON.shortLabel() + "/" + Controls.MENU_NEXT_SET_BUTTON.shortLabel() + ": set   " + prev + "/" + next + ": route";
    }
}
