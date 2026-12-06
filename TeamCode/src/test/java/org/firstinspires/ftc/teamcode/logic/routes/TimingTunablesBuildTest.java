package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.KineticTunable;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * The route timing tunables over the values Kinetic accepts: the routes must always build (a route may be refused, the menu may
 * not crash), and M^2's volley must always wait for the camera to see Team M's tip. RouteCatalog keeps its list once per run, so
 * these tests build the route families directly after changing a value.
 */
public class TimingTunablesBuildTest {
    // Shipped values, put back after every test.
    private static final double TIME_PER_SHOT = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
    private static final double AIM_AFTER_PRESPIN = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
    private static final int CYCLES_PER_POLLEN = BioBuzzConstants.Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN;
    private static final int MAX_CYCLES = BioBuzzConstants.Auto.FLOWER_WIGGLE_MAX_CYCLES;
    private static final double GENTLE_STOP = BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2;
    private static final double GENTLE_START = BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2;

    @After
    public void restore() {
        BioBuzzConstants.Auto.TIME_PER_SHOT_SEC = TIME_PER_SHOT;
        BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC = AIM_AFTER_PRESPIN;
        BioBuzzConstants.Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN = CYCLES_PER_POLLEN;
        BioBuzzConstants.Auto.FLOWER_WIGGLE_MAX_CYCLES = MAX_CYCLES;
        BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2 = GENTLE_STOP;
        BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2 = GENTLE_START;
    }

    /** Builds every route family now (as RouteCatalog does at INIT); fails the test with the value if one throws. */
    private static List<AutoRoute> buildAll(String what) {
        RouteCatalog.all();      // load the catalog once with the shipped values, so the families below are built fresh
        List<AutoRoute> all = new ArrayList<AutoRoute>();
        try {
            all.addAll(SelfTipRoutes.routes());
            all.addAll(PartnerTipRoutes.routes());
            all.addAll(FlowerRoutes.routes());
            all.addAll(PartnerTeamRoutes.routes());
        } catch (RuntimeException e) {
            throw new AssertionError(what + ": the routes do not build (Auto Route Picker INIT would crash): " + e, e);
        }
        return all;
    }

    /** M^2's volley waits for the camera to see Team M's tip (never planned at the cell that is up before the tip). */
    private static void assertM2WaitsForTheTip(String what, List<AutoRoute> all) {
        for (AutoRoute r : all) {
            if (!r.id().equals(PartnerTeamRoutes.M2)) {
                continue;
            }
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo shot = PartnerTeamRoutes.shootStep(a);
            assertTrue(what + ": the M^2 volley must need the tip", shot.tipDependent);
            assertTrue(what + ": the M^2 give-up plan exists", a.giveUpPlan() != null);
            return;
        }
        fail(what + ": no M^2 route");
    }

    /**
     * Situation (review): Auto.TIME_PER_SHOT_SEC set from 0.2 to 3.0 s (Kinetic: min 0.01, no max). At 1.5 s and more the M^2 give-up
     * fell before Team M's tip, the give-up plan was null and RouteCatalog threw at INIT. Expected: the routes build every time.
     */
    @Test
    public void everyTimePerShotBuildsTheRoutes() {
        for (double sec : new double[] {0.2, 0.5, 1.0, 1.45, 1.5, 2.0, 3.0}) {
            BioBuzzConstants.Auto.TIME_PER_SHOT_SEC = sec;
            String what = "TIME_PER_SHOT_SEC " + sec;
            assertM2WaitsForTheTip(what, buildAll(what));
        }
    }

    /**
     * Situation (review): Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN 1 to 3 (Kinetic: min 1), with FLOWER_WIGGLE_MAX_CYCLES = 4 x that (the
     * INIT check needs FLOWER_POLLEN x cycles per POLLEN). At 2 the routes threw at INIT. Expected: they build every time.
     */
    @Test
    public void everyWiggleCycleCountBuildsTheRoutes() {
        for (int cycles = 1; cycles <= 3; cycles++) {
            BioBuzzConstants.Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN = cycles;
            BioBuzzConstants.Auto.FLOWER_WIGGLE_MAX_CYCLES = 4 * cycles;
            String what = "FLOWER_WIGGLE_CYCLES_PER_POLLEN " + cycles;
            assertM2WaitsForTheTip(what, buildAll(what));
        }
    }

    /**
     * Situation (review): Auto.AIM_AFTER_PRESPIN_SEC = AIM_SPINUP_SEC (2.0 s, the worst case: the plan caps it there; Kinetic min 0).
     * Before, the M^2 give-up (8.4 s) fell before Team M's tip is confirmed (8.5 s) and route 35 was REFUSED (G417), so the robot stood
     * still. Expected: M^2 can run, its volley still waits for the tip.
     */
    @Test
    public void m2StillRunsWithTheLongestAimAfterPreSpin() {
        for (double sec : new double[] {0.0, 1.9, BioBuzzConstants.Auto.AIM_SPINUP_SEC, 5.0}) {
            BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC = sec;
            String what = "AIM_AFTER_PRESPIN_SEC " + sec;
            List<AutoRoute> all = buildAll(what);
            assertM2WaitsForTheTip(what, all);
            for (AutoRoute r : all) {
                if (r.id().equals(PartnerTeamRoutes.M2)) {
                    List<Issue> issues = RouteValidator.check(r);
                    assertTrue(what + ": M^2 refused: " + issues, RouteValidator.isRunnable(issues));
                }
            }
        }
    }

    /** Kinetic's range of an Auto setting. */
    private static KineticTunable range(String field) throws Exception {
        return BioBuzzConstants.Auto.class.getField(field).getAnnotation(KineticTunable.class);
    }

    /**
     * Situation (review): Auto.GENTLE_STOP_IN_PER_SEC2 and Auto.GENTLE_START_IN_PER_SEC2 over the values Kinetic accepts, both at
     * the slow end too (before, 0.2 in/s^2 threw at INIT and 10 made route 12 take 32 s, refused). Expected: the routes build, every
     * route can still run (none longer than the 30 s AUTO), and M^2's volley still waits for the tip.
     */
    @Test
    public void everyGentleLimitKineticAcceptsKeepsEveryRouteRunnable() throws Exception {
        KineticTunable stop = range("GENTLE_STOP_IN_PER_SEC2");
        KineticTunable start = range("GENTLE_START_IN_PER_SEC2");
        double[][] pairs = {
                {stop.min(), start.min()}, {stop.min(), GENTLE_START}, {GENTLE_STOP, start.min()},
                {stop.max(), start.min()}, {stop.max(), 300.0}, {20.0, 110.0}};
        for (double[] pair : pairs) {
            BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2 = pair[0];
            BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2 = pair[1];
            String what = "GENTLE_STOP " + pair[0] + ", GENTLE_START " + pair[1];
            List<AutoRoute> all = buildAll(what);
            assertM2WaitsForTheTip(what, all);
            for (AutoRoute r : all) {
                List<Issue> issues = RouteValidator.check(r);
                assertTrue(what + ": " + r.id() + " refused: " + issues, RouteValidator.isRunnable(issues));
            }
        }
    }
}
