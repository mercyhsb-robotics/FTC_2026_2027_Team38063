package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.KineticTunable;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/** The route timing settings over their ranges. Builds the families directly: RouteCatalog keeps its list once per run. */
public class TimingTunablesBuildTest {
    // Shipped values, put back after every test.
    private static final double TIME_PER_SHOT = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
    private static final double AIM_AFTER_PRESPIN = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
    private static final double COLLECT = BioBuzzConstants.Shovel.COLLECT_SEC;
    private static final double GENTLE_STOP = BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2;
    private static final double GENTLE_START = BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2;
    private static final int GARDEN_WIGGLES = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
    private static final double GARDEN_WIGGLE_BACK = BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN;
    private static final double GARDEN_DWELL = BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC;
    private static final double M2_SLIDE = BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION;
    private static final double M2_CREEP = BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION;
    private static final double GATE_OPEN = BioBuzzConstants.Gate.OPEN_SEC;
    private static final double GATE_STILL = BioBuzzConstants.Gate.STILL_SEC;
    private static final double GATE_STILL_SPEED = BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC;
    private static final double GATE_STILL_TURN = BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC;

    @After
    public void restore() {
        BioBuzzConstants.Auto.TIME_PER_SHOT_SEC = TIME_PER_SHOT;
        BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC = AIM_AFTER_PRESPIN;
        BioBuzzConstants.Shovel.COLLECT_SEC = COLLECT;
        BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2 = GENTLE_STOP;
        BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2 = GENTLE_START;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = GARDEN_WIGGLES;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = GARDEN_WIGGLE_BACK;
        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = GARDEN_DWELL;
        BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION = M2_SLIDE;
        BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION = M2_CREEP;
        BioBuzzConstants.Gate.OPEN_SEC = GATE_OPEN;
        BioBuzzConstants.Gate.STILL_SEC = GATE_STILL;
        BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC = GATE_STILL_SPEED;
        BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC = GATE_STILL_TURN;
    }

    /** Every live gate setting at its Kinetic edges still builds, and M^2 still waits for the tip. */
    @Test
    public void everyGateSettingKineticAcceptsBuildsTheRoutes() throws Exception {
        RouteCatalog.all();      // the catalog keeps its first list for the whole run: load it with the shipped values first
        String[] fields = {"OPEN_SEC", "STILL_SEC", "STILL_SPEED_IN_PER_SEC", "STILL_TURN_DEG_PER_SEC"};
        for (String name : fields) {
            java.lang.reflect.Field f = BioBuzzConstants.Gate.class.getField(name);
            KineticTunable k = f.getAnnotation(KineticTunable.class);
            for (double v : new double[] {k.min(), k.max()}) {
                restore();
                f.setDouble(null, v);
                String what = "Gate." + name + " " + v;
                assertM2WaitsForTheTip(what, buildAll(what));
            }
        }
    }

    /** Builds every route family now (as RouteCatalog does at INIT); fails the test with the value if one throws. */
    private static List<AutoRoute> buildAll(String what) {
        RouteCatalog.all();      // load the catalog once with the shipped values, so the families below are built fresh
        List<AutoRoute> all = new ArrayList<AutoRoute>();
        try {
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

    /** A slow TIME_PER_SHOT_SEC may refuse a route but must never crash the menu at INIT. */
    @Test
    public void everyTimePerShotBuildsTheRoutes() {
        for (double sec : new double[] {0.2, 0.5, 1.0, 1.45, 1.5, 2.0, 3.0}) {
            BioBuzzConstants.Auto.TIME_PER_SHOT_SEC = sec;
            String what = "TIME_PER_SHOT_SEC " + sec;
            assertM2WaitsForTheTip(what, buildAll(what));
        }
    }

    /** Every FLOWER collect wait in its range builds. */
    @Test
    public void everyCollectWaitBuildsTheRoutes() {
        for (double sec : new double[] {0.0, 0.5, 1.5, 3.0, 10.0}) {
            BioBuzzConstants.Shovel.COLLECT_SEC = sec;
            String what = "Shovel.COLLECT_SEC " + sec;
            assertM2WaitsForTheTip(what, buildAll(what));
        }
    }

    /** The longest aim after pre-spin must not get M^2 refused (G417). */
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

    /** The gentle limits at their edges keep every route runnable (the slow end once threw at INIT). */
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

    /** No, shortest and longest GARDEN wiggle, with slow gentle limits and a short dwell. */
    @Test
    public void everyGardenWiggleKineticAcceptsKeepsEveryRouteRunnable() throws Exception {
        KineticTunable back = range("GARDEN_WIGGLE_BACK_IN");
        KineticTunable stop = range("GENTLE_STOP_IN_PER_SEC2");
        KineticTunable start = range("GENTLE_START_IN_PER_SEC2");
        double[][] gentle = {{GENTLE_STOP, GENTLE_START}, {stop.min(), start.min()}};
        // {wiggles, back-up in}: none, the shortest, and the longest Kinetic accepts
        double[][] wiggles = {{0, GARDEN_WIGGLE_BACK}, {GARDEN_WIGGLES, back.min()}, {GARDEN_WIGGLES, back.max()}};
        for (double dwell : new double[] {GARDEN_DWELL, 0.5}) {
            for (double[] g : gentle) {
                for (double[] wg : wiggles) {
                    BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = dwell;
                    BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2 = g[0];
                    BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2 = g[1];
                    BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = (int) wg[0];
                    BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = wg[1];
                    String what = "GARDEN dwell " + dwell + ", GENTLE " + g[0] + "/" + g[1] + ", wiggles " + (int) wg[0] + " of " + wg[1] + " in";
                    List<AutoRoute> all = buildAll(what);
                    assertM2WaitsForTheTip(what, all);
                    for (AutoRoute r : all) {
                        List<Issue> issues = RouteValidator.check(r);
                        assertTrue(what + ": " + r.id() + " refused: " + issues, RouteValidator.isRunnable(issues));
                    }
                }
            }
        }
    }

    /** M^2 slide 0.3-1 and creep 0.35-1 (the limits in their comments) keep M^2 runnable and clear of Team M. */
    @Test
    public void everyM2SlideAndCreepSpeedKineticAcceptsKeepsM2RunnableAndClearOfTeamM() throws Exception {
        KineticTunable stop = range("GENTLE_STOP_IN_PER_SEC2");
        for (double s : new double[] {0.3, M2_SLIDE, 1.0}) {
            for (double c : new double[] {M2_CREEP, 0.5, 0.7, 1.0}) {
                for (double g : new double[] {stop.min(), GENTLE_STOP, stop.max()}) {
                    BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION = s;
                    BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION = c;
                    BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2 = g;
                    String what = "M2_SLIDE " + s + ", M2_CREEP " + c + ", GENTLE_STOP " + g;
                    AutoRoute r = PartnerTeamRoutes.routes().get(0);
                    assertTrue(what, r.id().equals(PartnerTeamRoutes.M2));
                    List<Issue> issues = RouteValidator.check(r);
                    assertTrue(what + ": M^2 refused: " + issues, RouteValidator.isRunnable(issues));
                    RouteAnalysis a = r.analyze();
                    RouteAnalysis.StepInfo shot = PartnerTeamRoutes.shootStep(a);
                    assertTrue(what + ": the M^2 volley must need the tip", shot.tipDependent && a.giveUpPlan() != null);
                    Step.Shoot sh = (Step.Shoot) r.step(3);
                    assertTrue(what + ": the planned volley ends at " + shot.endSec() + ", after its end-by " + sh.endBySec(),
                            shot.endSec() < sh.endBySec());
                    RouteAnalysis late = RouteAnalysis.ofWithPartnerTipAt(r, a.latestPartnerTipSec());
                    assertEquals(what + ": the latest tip gets the full volley", PartnerTeamRoutes.M2_VOLLEY, late.pollenShot());
                    for (RouteAnalysis plan : new RouteAnalysis[] {a, late, a.giveUpPlan()}) {
                        double clear = TeamMRoute.m2SpotClearSec(plan);
                        assertTrue(what + ": out of Team M's spot at " + clear, clear <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
                    }
                    PartnerTeamRoutes.TeamMGap gap = PartnerTeamRoutes.teamMGapOfAllPlans(r);
                    assertTrue(what + ": " + gap, gap.gapIn >= PartnerTeamRoutes.TEAM_M_CLEARANCE_IN - 1e-9);
                    if (g == GENTLE_STOP) {
                        double giveUp = ((Step.WaitForTip) r.step(2)).giveUpSec();
                        assertTrue(what + ": gives up at " + giveUp, giveUp <= a.latestGiveUpSec(a.step(2)) + 1e-9);
                        assertTrue(what + ": needs " + a.totalSeconds() + " s", a.totalSeconds() <= RouteAnalysis.timeBudgetSec());
                    }
                }
            }
        }
    }
}
