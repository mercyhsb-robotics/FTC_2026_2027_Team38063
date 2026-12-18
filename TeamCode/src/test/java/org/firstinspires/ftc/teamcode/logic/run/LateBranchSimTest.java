package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * Drives the merged partner FLOWER route (route 2) with the real {@link RouteExecutor} on the simulated robot (realistic drive), RED and
 * BLUE, with the partner's tip early, just before and just after the switch time, late, very late, and never. The late decision is made
 * at the FLOWER collect (it can shorten itself), not when the tip is seen. Early, and up to about 12 s: the full plan (8 shots, our tip).
 * Very late: shoot 4, collect the rear FLOWER, park holding 4. Never: park holding the 4 pre-loads. Every run ends PARKED in time.
 */
public class LateBranchSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static AutoRoute route(Alliance a) {
        return RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK).forAlliance(a);
    }

    /** Route time (s) after which a seen tip takes the late branch. */
    private static double switchSec(AutoRoute r) {
        RouteAnalysis plan = r.analyze();
        RouteAnalysis.StepInfo wait = plan.lateBranchWait();
        assertNotNull("the route has a late branch", wait);
        return plan.lateAfterSec(wait);
    }

    /** The give-up time (s) of the route's camera wait. */
    private static double giveUpSec(AutoRoute r) {
        return ((Step.WaitForTip) r.analyze().lateBranchWait().step).giveUpSec();
    }

    /** Runs the route with the partner tip at {@code tipSec} (infinity = never) and checks what every run needs. */
    private static RouteWorld run(AutoRoute r, double tipSec, String what) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.realisticDrive = true;
        w.partnerTipAt = tipSec;
        w.runUntilFinished(LIMIT + 1.0);
        return checked(w, what);
    }

    /** What every run needs: finished in time, no clip, G407, no shot at a DOWN cell, the counts agree, parked off every wall. */
    private static RouteWorld checked(RouteWorld w, String what) {
        assertTrue(what + ": finished at " + w.t + " s: " + w.lastOut.status.line(), w.executor.finished());
        assertTrue(what + ": inside the AUTO limit, ended at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        assertEquals(what + ": no clip of a wall, the HIVE or a FLOWER plate; first " + w.firstClip, 0, w.clipTicks);
        assertTrue(what + ": never more than 4 POLLEN held (G407)", w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
        assertEquals(what + ": the runner's POLLEN count is the simulation's", w.balls, w.executor.pollenHeld());
        Pose2 p = w.pose();
        Footprint f = Footprint.of(p);
        assertNotNull(what + ": PARKED in the LOADING ZONE at " + p, f.clippedBounds(w.plan.field().ownLoadingZone()));
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        assertTrue(what + ": off every wall (LEAVE) at " + p, b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m);
        return w;
    }

    /** Situation: the partner tips at the assumed 5.0 s. Expected: the full plan: 8 shots, the FLOWER's 4 taken, nothing held, no late branch. */
    @Test
    public void anEarlyTipRunsTheFullPlan() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            String what = r.id() + "/" + a + ", tip at " + r.partnerTipSec() + " s";
            RouteWorld w = run(r, r.partnerTipSec(), what);
            assertFalse(what + ": the full plan", w.executor.tookLateBranch());
            assertEquals(what + ": both volleys", 2 * GameRules.FLOWER_POLLEN, w.shotTimes.size());
            assertEquals(what + ": the FLOWER's 4", GameRules.FLOWER_POLLEN, w.takenFromFlowers);
            assertEquals(what + ": ends empty", 0, w.balls);
        }
    }

    /** Situation: the tip is seen just before the switch time. Expected: still the full plan, and it parks before the end of AUTO. */
    @Test
    public void aTipSeenJustBeforeTheSwitchRunsTheFullPlanAndStillParks() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            double tip = switchSec(r) - SETTLE - 0.3;
            String what = r.id() + "/" + a + ", tip at " + tip + " s (switch " + switchSec(r) + " s)";
            RouteWorld w = run(r, tip, what);
            assertFalse(what + ": the full plan", w.executor.tookLateBranch());
            assertEquals(what + ": both volleys", 2 * GameRules.FLOWER_POLLEN, w.shotTimes.size());
            assertEquals(what + ": ends empty", 0, w.balls);
        }
    }

    /**
     * Situation: the tip is seen just after the switch time. Expected: the late decision is deferred to the FLOWER collect (logged), where
     * the full plan still fits (a SHORT collect if needed): both volleys, ends empty, parked in time.
     */
    @Test
    public void aTipSeenJustAfterTheSwitchStillRunsTheFullPlan() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            double tip = switchSec(r) - SETTLE + 0.3;
            String what = r.id() + "/" + a + ", tip at " + tip + " s (switch " + switchSec(r) + " s)";
            RouteWorld w = run(r, tip, what);
            assertFullPlan(what, w);
            assertTrue(what + ": the log says the decision waits for the collect", said(w, "the late decision is deferred to the FLOWER collect"));
        }
    }

    /**
     * Situation: the partner's tip at 10.3, 11.0 and 12.0 s (after the switch time; field 2026-12-18: route 3 then parked holding 4 though
     * the full plan still fitted). Expected: the full plan: all 8 fire (our tip), the FLOWER's 4 taken, ends empty, parked before 30 s.
     */
    @Test
    public void tipsAfterTheSwitchUpToTwelveSecondsStillFireAllEight() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            for (double tip : new double[] {10.3, 11.0, 12.0}) {
                String what = r.id() + "/" + a + ", tip at " + tip + " s (switch " + switchSec(r) + " s)";
                assertFullPlan(what, run(r, tip, what));
            }
        }
    }

    /**
     * Situation: the tip is seen just before the switch time (the full plan), then the robot is held still 4 s on the leg to the FLOWER
     * (pushed or stuck; the ideal drive and 5 s more leg time-out, so the leg still arrives). Expected: at the collect neither the full nor the SHORT collect
     * fits the full plan any more, so the robot takes the late branch there (logged) instead of skipping the collect: the first volley,
     * the FLOWER's 4 taken and held, no problem line, parked in time.
     */
    @Test
    public void aStallBeforeTheCollectTakesTheLateBranchInsteadOfSkippingTheCollect() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
            cfg.moveTimeoutExtraSec += 5.0;
            RouteWorld w = new RouteWorld(r.analyze(), cfg);
            w.partnerTipAt = switchSec(r) - SETTLE - 0.3;
            int wait = w.plan.lateBranchWait().index;
            int toFlower = wait + 2;
            assertTrue("test premise: the leg to the FLOWER after the first volley", w.plan.step(toFlower).step instanceof Step.Drive
                    && w.plan.step(toFlower + 1).collect != null);
            double held = Double.NaN;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                if (Double.isNaN(held) && w.executor.stepIndex() == toFlower) {
                    held = w.t;
                }
                w.frozen = !Double.isNaN(held) && w.t < held + 4.0;
            }
            String what = r.id() + "/" + a + ", tip at " + w.partnerTipAt + " s, held still 4 s before the collect";
            checked(w, what);
            assertFalse(what + ": the tip itself kept the full plan", said(w, "the late decision is deferred"));
            assertLateBranch(what, w);
            assertTrue(what + ": decided at the collect", said(w, "the late branch (the full plan no longer fits): the FLOWER is collected"));
            assertTrue(what + ": no problem (the collect is not skipped, the leg arrives): " + w.executor.failures(), w.executor.failures().isEmpty());
        }
    }

    /** Situation: a very late tip (13 s) and the latest tip the late branch still takes (just before its give-up time). Expected: the late branch, parked in time. */
    @Test
    public void aVeryLateTipTakesTheLateBranchAndParksHoldingTheFlowersFour() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            for (double tip : new double[] {13.0, giveUpSec(r) - SETTLE - 0.3}) {
                String what = r.id() + "/" + a + ", tip at " + tip + " s (give-up " + giveUpSec(r) + " s)";
                assertLateBranch(what, run(r, tip, what));
            }
        }
    }

    /** Situation: the partner never tips. Expected: no volley, no FLOWER collect (G407: it still holds 4), parked holding the 4 pre-loads. */
    @Test
    public void noTipParksHoldingThePreloads() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            String what = r.id() + "/" + a + ", no tip";
            RouteWorld w = run(r, Double.POSITIVE_INFINITY, what);
            assertEquals(what + ": no volley", 0, w.shotTimes.size());
            assertEquals(what + ": no FLOWER POLLEN taken", 0, w.takenFromFlowers);
            assertFalse(what + ": the shovel never went out", w.phases.contains(RouteExecutor.Phase.FLOWER_EXTEND));
            assertEquals(what + ": still holds its 4", GameRules.PRELOAD_POLLEN, w.balls);
            assertTrue(what + ": the give-up is recorded", w.executor.tipNeverConfirmed());
        }
    }

    private static void assertLateBranch(String what, RouteWorld w) {
        assertTrue(what + ": the late branch", w.executor.tookLateBranch());
        assertEquals(what + ": the first volley only", GameRules.PRELOAD_POLLEN, w.shotTimes.size());
        assertEquals(what + ": the FLOWER's 4 taken", GameRules.FLOWER_POLLEN, w.takenFromFlowers);
        assertEquals(what + ": holds them for TELEOP", GameRules.FLOWER_POLLEN, w.balls);
        assertTrue(what + ": the log says so", said(w, "the late branch"));
    }

    private static void assertFullPlan(String what, RouteWorld w) {
        assertFalse(what + ": the full plan", w.executor.tookLateBranch());
        assertEquals(what + ": both volleys", 2 * GameRules.FLOWER_POLLEN, w.shotTimes.size());
        assertEquals(what + ": the FLOWER's 4", GameRules.FLOWER_POLLEN, w.takenFromFlowers);
        assertEquals(what + ": ends empty", 0, w.balls);
    }

    /** True if an event of the run contains {@code text}. */
    private static boolean said(RouteWorld w, String text) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.contains(text)) {
                return true;
            }
        }
        return false;
    }
}
