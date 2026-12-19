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
 * INIT screen logic of the Route Picker: which route and alliance are chosen, and may the robot start. Routes are for RED; BLUE flips them.
 * The routes come in sets ({@link RouteSet}): LB / RB pick the set, the D-pad steps through the routes of that set only.
 * A route keeps its menu number (Route 2/7) in every set.
 * PARK SIDE: X picks the end of the LOADING ZONE a general route parks at, LEFT or RIGHT as the drive team sees it ({@link ParkSide}).
 * Each route starts on its planned side; a side whose route has an ERROR on RED or BLUE is not offered (the screen says why).
 * The team routes keep the park agreed with their partner team (shown as fixed).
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
        /** The same reason in a few words, for the menu's first line after ">>> REFUSED: " (null if the robot may start). */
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

    /** Builds a route for the other end of the LOADING ZONE ({@link RouteCatalog#withParkSide}); null = that route's park is fixed. */
    interface ParkSideRoutes {
        AutoRoute build(AutoRoute planned, ParkSide side);
    }

    /** The catalog's own park-side routes. */
    static final ParkSideRoutes CATALOG_PARK_SIDES = new ParkSideRoutes() {
        @Override
        public AutoRoute build(AutoRoute planned, ParkSide side) {
            return RouteCatalog.withParkSide(planned, side);
        }
    };

    /** Routes to open on, best first: the SELF TIP route (no camera wait; the shoot-only and anchor routes were dropped 2026-12-16). */
    static final String[] FIRST_RUN_IDS = {FlowerRoutes.FLOWER_COLLECT_PARK};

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
    private final ButtonPress parkSidePress = new ButtonPress();
    private final ParkSideRoutes parkSideRoutes;
    /** The park side chosen for each route (by id); a route not in it parks on its planned side. */
    private final Map<String, ParkSide> chosenSides = new HashMap<String, ParkSide>();
    /** The route built for each route id and side (null = not offered: fixed park). */
    private final Map<String, AutoRoute> sideRoutes = new HashMap<String, AutoRoute>();
    /**
     * ADD 2026-12-18 (field log 12-16 17:22: a STOP during the 2.5 s other-side build in init_loop hung stop() and restarted the app):
     * false while {@link #warmUpInBackground} still builds and checks the other park side. Until then the park line says "checking..."
     * and the other side is not offered, so the OpMode thread never waits for that build. {@link #cache} and {@link #sideRoutes} are
     * shared with that thread: read and written only inside {@code synchronized} on the map, never while building.
     */
    private volatile boolean sidesChecked = true;
    /** How long the warm-up took (ms); -1 until it is done. */
    private volatile long warmUpMs = -1;
    /** What stopped the warm-up early ("" = nothing); the rest is then built here on demand, as before. */
    private volatile String warmUpError = "";
    /** A park side {@link #restore}d from the last INIT for route {@link #pendingSideRouteId}, waiting for the other side's check. */
    private ParkSide pendingSide;
    private String pendingSideRouteId;
    private static final long NANOS_PER_MS = 1_000_000L;
    /** Tests: how often {@link #awaitSidesChecked} looks (ms). */
    private static final long AWAIT_POLL_MS = 5;

    /** @param routes the routes to choose from, authored for RED (as in {@code RouteCatalog.all()}); at least one */
    public RoutePicker(List<AutoRoute> routes, Alliance initialAlliance) {
        this(routes, initialAlliance, CATALOG_PARK_SIDES);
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
            lastInSet[k] = setRoutes.get(k).get(0);    // each set opens on its first route
        }
        select(firstRunnableIndex());
    }

    /**
     * The route to open on: never one the picker refuses. Best first: the first runs ({@link #FIRST_RUN_IDS}), then any
     * SELF TIP route without a camera wait, then any route without a camera wait, then any route without ERRORs, else 0 (all refused).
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
                boolean titleOk = pass > 0 || RouteSet.of(r) == RouteSet.SELF_TIP;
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

    /** {@link #buttons(boolean, boolean, boolean, boolean, boolean, boolean, boolean)} with the park side button up. */
    public void buttons(boolean previousSet, boolean nextSet, boolean previousRoute, boolean nextRoute, boolean red, boolean blue) {
        buttons(previousSet, nextSet, previousRoute, nextRoute, red, blue, false);
    }

    /**
     * Call once per INIT loop with the seven buttons as they are NOW (true = held down). A button counts when it goes down.
     * Set buttons: previous / next set (wraps), back to the route last chosen there. Route buttons: previous / next route
     * in this set (wraps inside the set). Park side: the other end of the LOADING ZONE for the route shown, if it is offered.
     */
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

    // ---- park side ---------------------------------------------------------------------------------------------------

    /** The end of the LOADING ZONE the route shown parks at: the side chosen, else its planned side. Null for a fixed park (team routes). */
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

    /** True if the route shown keeps the park agreed with its partner team (no park side to pick). */
    public boolean fixedPark() {
        return fixedPark(routes.get(index));
    }

    private boolean fixedPark(AutoRoute red) {
        ParkSide planned = ParkSide.of(red);
        return planned == null || sideRoute(red, planned) == null;
    }

    /**
     * Picks the end of the LOADING ZONE for the route shown (the button, the laptop, tests). Done only if that side is offered
     * ({@link #parkSideRefusal}); returns true if it is the side now.
     */
    public boolean setParkSide(ParkSide side) {
        if (side == null || parkSideRefusal(side) != null) {
            return side != null && side == parkSide();
        }
        chosenSides.put(routes.get(index).id(), side);
        return true;
    }

    /** Null if the route shown may park at {@code side}; otherwise why not, in plain words (a fixed park, or a route ERROR on RED or BLUE). */
    public String parkSideRefusal(ParkSide side) {
        if (!sidesChecked && side != null && !fixedPark() && side != plannedParkSide()) {
            return "still checking the " + side.label + " park (a few seconds after the app starts)";
        }
        return parkSideRefusalNow(side);
    }

    /** {@link #parkSideRefusal} without waiting for the warm-up: builds the side here if it is not built yet. */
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

    /** Why {@code side} is not offered in a few words ("step 9 keep out of FLOWER plates, BLUE"); null if it is. Not for a fixed park. */
    private String shortParkSideRefusal(ParkSide side) {
        AutoRoute red = routes.get(index);
        for (Alliance a : Alliance.values()) {
            Choice c = choiceOf(red, a, side);
            if (c == null) {
                return "no such park";
            }
            if (c.errors > 0) {
                Issue first = firstError(c);
                return (first.stepIndex < 0 ? "" : "step " + first.stepNumber() + " ") + first.rule.title() + ", " + a;
            }
        }
        return null;
    }

    /** The first ERROR of a choice. */
    private static Issue firstError(Choice c) {
        for (Issue i : c.issues) {
            if (i.isError()) {
                return i;
            }
        }
        return null;
    }

    /**
     * "Park: RIGHT (HIVE end); X: LEFT", "...; LEFT: checking" (the other side is still being built), "...; LEFT not offered" (why:
     * {@link #parkSideRefusal}, in the match log), or the fixed park of a team route. Null if the route never parks.
     */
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
            return line + side.other().label + ": checking";   // never waits for the warm-up's build
        }
        if (shortParkSideRefusal(side.other()) == null) {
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

    /** What is known about the chosen route, alliance and park side (worked out once, then kept). */
    public Choice choice() {
        return choiceOf(routes.get(index), alliance, parkSide());
    }

    /** The route as planned (its own park side). */
    private Choice choiceOf(AutoRoute red, Alliance alliance) {
        return choiceOf(red, alliance, null);
    }

    /** The route built for {@code side} (null = as planned); null if that side has no route. */
    private Choice choiceOf(AutoRoute red, Alliance alliance, ParkSide side) {
        AutoRoute built = side == null || side == ParkSide.of(red) ? red : sideRoute(red, side);
        if (built == null) {
            return null;
        }
        return cachedChoice(red.id() + "/" + alliance + "/" + (side == null ? ParkSide.of(red) : side), built, alliance);
    }

    /** The choice kept under {@code key}, else {@code built} worked out for {@code alliance} (outside the lock) and kept; the first kept wins. */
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

    // ---- warm-up and the last INIT's menu (ADD 2026-12-18, field logs 12-16 and 12-18) -----------------------------------

    /**
     * Builds and checks the other park side of every route on a daemon thread (the first time after an app start it builds
     * {@code RouteCatalog}'s other-side routes: about 2.5 s on the Control Hub). Until it is done {@link #sidesChecked} is false: the
     * park line says "checking..." and X does nothing, so init_loop never waits. Never joined: STOP leaves it to finish on its own.
     * A second call while it runs does nothing.
     */
    public void warmUpInBackground() {
        if (!sidesChecked) {
            return;
        }
        sidesChecked = false;
        final long startNanos = System.nanoTime();
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    warmSides();
                } catch (Throwable e) {
                    warmUpError = String.valueOf(e);
                } finally {
                    warmUpMs = (System.nanoTime() - startNanos) / NANOS_PER_MS;
                    sidesChecked = true;
                }
            }
        }, "RoutePicker warm-up");
        t.setDaemon(true);
        t.setPriority(Thread.MIN_PRIORITY);
        t.start();
    }

    /** The other park side of every route, both alliances, into the caches (what parkLine and X would build). */
    private void warmSides() {
        for (AutoRoute red : routes) {
            ParkSide planned = ParkSide.of(red);
            if (planned == null || sideRoute(red, planned) == null) {
                continue;                     // never parks, or a fixed park
            }
            AutoRoute built = sideRoute(red, planned.other());
            if (built == null) {
                continue;
            }
            for (Alliance a : Alliance.values()) {
                cachedChoice(red.id() + "/" + a + "/" + planned.other(), built, a);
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

    /** Tests: waits up to {@code timeoutMs} for the warm-up; true if it is done. */
    boolean awaitSidesChecked(long timeoutMs) throws InterruptedException {
        long end = System.nanoTime() + timeoutMs * NANOS_PER_MS;
        while (!sidesChecked && System.nanoTime() < end) {
            Thread.sleep(AWAIT_POLL_MS);
        }
        return sidesChecked;
    }

    /**
     * Opens on the menu of the last INIT (field log 12-18 12:17:50: the menu opened on RED again and the robot ran RED on the BLUE
     * start): the route with this id, the alliance and the park side. A park side still being checked is put in once it is checked
     * ({@link #buttons}), or at PLAY ({@link #finishRestore}). False (nothing changed) if this list has no route with that id.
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

    /** The park side to keep for the next INIT: a restored side still waiting for its check, else {@link #parkSide}. */
    ParkSide parkSideToRemember() {
        return pendingSide != null && routes.get(index).id().equals(pendingSideRouteId) ? pendingSide : parkSide();
    }

    /** PLAY: puts in a restored park side still waiting for its check (builds it now if the warm-up is not done). */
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

    // ---- may it start? -----------------------------------------------------------------------------------------------

    /** Whether the robot may start with the chosen route when the Limelight reports {@code camera}. */
    public Readiness readiness(VisionFrame.Status camera) {
        Choice c = choice();
        List<String> warnings = new ArrayList<String>();
        String refusal = null;
        String shortRefusal = null;
        if (c.errors > 0) {
            shortRefusal = c.errors + " route ERROR" + (c.errors == 1 ? "" : "S");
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
            shortRefusal = shortRefusal == null ? "camera down, route needs it" : shortRefusal + ", camera down";
        } else if (shortRefusal != null) {
            shortRefusal += ": pick another";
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
     * The INIT screen, every line at most {@link ScreenText#MAX} characters: the verdict, a camera problem, the alliance, set, route,
     * where to place the robot, time and points, the partner's tip deadline, the park, the buttons. A long route name or start wraps
     * onto a second line. The full route checker findings are in docs/autos and on the laptop; the full refusal is in the match log.
     * @param odometryFailure null if Pedro and the Pinpoint started; otherwise why they did not (then EVERY route is refused).
     */
    public List<String> screen(VisionFrame.Status camera, String odometryFailure) {
        Choice c = choice();
        Readiness ready = readiness(camera);
        RouteAnalysis a = c.analysis;
        List<String> out = new ArrayList<String>();
        // The verdict goes first: the screen is short and this is the line the driver must see.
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
        // the same rounding as the printed route pages
        out.add(String.format(Locale.ROOT, "About %d s, %d points",
                org.firstinspires.ftc.teamcode.logic.render.RouteStepList.aboutSeconds(a.totalSeconds()), a.points()));
        if (a.partnerTipAssumed() && !Double.isInfinite(a.latestPartnerTipSec())) {
            // the latest tip less a little for the camera's frame timing: the time to tell the partner
            out.add(String.format(Locale.ROOT, "Partner tip COMPLETE by %.1f s", PartnerTeamRoutes.quotedLatestTip(a)));
        }
        String parkLine = parkLine();
        if (parkLine != null) {
            out.add(parkLine);
        }
        out.add(buttonsLine());
        return out;
    }

    /** "RED alliance; D-pad right: BLUE": the alliance chosen and the button for the other one. */
    String allianceLine() {
        Alliance other = alliance.opposite();
        String button = (other == Alliance.RED ? Controls.ALLIANCE_RED_BUTTON : Controls.ALLIANCE_BLUE_BUTTON).label();
        return alliance + " alliance; " + button + ": " + other;
    }

    /**
     * The second line of a REFUSED for no odometry, short: what failed and what to do. {@code failure} is the full reason
     * ({@link #pinpointProblem}, the gyro check, or the drive that did not start), which goes to the match log.
     */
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

    /**
     * One short camera line whenever the Limelight is not OK (null when it is), for every route: even a start-cell-only route loses
     * camera aim. Adds what the route loses: shots after a tip (WARN), or the top-up volley.
     */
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

    /** True if the route has a top-up volley (not after a tip, cell not up): the runner skips it with no camera. */
    private static boolean hasTopUp(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot && !info.tipDependent && !info.targetWasUp) {
                return true;
            }
        }
        return false;
    }

    /** "Set 2/4: PARTNER TIP (routes 3-5, 11)": the set shown and its route numbers (the set buttons are on {@link #buttonsLine}). */
    public String setLine() {
        List<Integer> numbers = routeNumbersInSet();
        // runs of neighbours as "1-2", the rest by commas: "routes 1-2, 10" (since 2026-12-18 routes 10 to 12 close three sets)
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

    /** "LB/RB": the previous and next set buttons, short. */
    static String setButtons() {
        return Controls.MENU_PREVIOUS_SET_BUTTON.shortLabel() + "/" + Controls.MENU_NEXT_SET_BUTTON.shortLabel();
    }

    /**
     * "LB/RB: set   D-pad up/down: route" (says "D-pad" once when both route buttons are on the D-pad). The alliance and park
     * buttons are on their own lines.
     */
    static String buttonsLine() {
        String prev = Controls.MENU_PREVIOUS_ROUTE_BUTTON.label();
        String next = Controls.MENU_NEXT_ROUTE_BUTTON.label();
        String pad = "D-pad ";
        if (prev.startsWith(pad) && next.startsWith(pad)) {
            next = next.substring(pad.length());
        }
        return setButtons() + ": set   " + prev + "/" + next + ": route";
    }
}
