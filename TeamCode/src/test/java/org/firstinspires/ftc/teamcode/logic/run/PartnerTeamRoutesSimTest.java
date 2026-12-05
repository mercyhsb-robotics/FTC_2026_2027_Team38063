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
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * Drives the two PARTNER TEAMS routes (M^2 for TEAM M, WATER BEARS for COASTSIDE CIRCUITS) with the real {@link RouteExecutor} on the
 * simulated robot, both alliances: the partner tipping at the time the route assumes (8 s), at the latest tip the text promises, never,
 * and with a robot slower than the plan. Every tick checks the partner rules: M^2 stays out of Team M's spot and is out from under the
 * HIVE and its spill zone by 15.5 s; WATER BEARS stays out of Coastside's crossing from 9 to 11 s.
 */
public class PartnerTeamRoutesSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** What the partner-rule watch saw during one run. */
    private static final class Watch {
        /** Last time (s) the robot was under the HIVE frame or in the rear cell's spill zone (M^2); NaN if never. */
        double lastUnderOrInSpill = Double.NaN;
        /** Last time (s) the robot was under the HIVE frame; NaN if never. */
        double lastUnder = Double.NaN;
        /** First time (s) after 2 s the robot touched Team M's spot in front of the rear FLOWER (M^2); NaN if never. */
        double inTeamMSpot = Double.NaN;
        /** First time (s) the robot touched Coastside's crossing between 9 and 11 s (WATER BEARS); NaN if never. */
        double inCoastsideCrossing = Double.NaN;
    }

    private static Watch watch(RouteWorld w) {
        Watch seen = new Watch();
        Rect frame = w.plan.field().hiveFrame();
        Rect rearSpill = w.plan.field().spillZone(w.plan.field().alliance(), w.plan.field().initialUpSide().opposite());
        Rect teamM = PartnerTeamRoutes.inFrame(w.plan, PartnerTeamRoutes.TEAM_M_SPOT);
        Rect crossing = PartnerTeamRoutes.inFrame(w.plan, PartnerTeamRoutes.COASTSIDE_CROSSING);
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            Footprint f = Footprint.of(w.pose());
            if (f.overlaps(frame) || f.overlaps(rearSpill)) {
                seen.lastUnderOrInSpill = w.t;
            }
            if (f.overlaps(frame)) {
                seen.lastUnder = w.t;
            }
            if (Double.isNaN(seen.inTeamMSpot) && w.t >= 2.0 && f.overlaps(teamM)) {
                seen.inTeamMSpot = w.t;
            }
            if (Double.isNaN(seen.inCoastsideCrossing) && w.t >= PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC
                    && w.t <= PartnerTeamRoutes.COASTSIDE_PARKED_SEC && f.overlaps(crossing)) {
                seen.inCoastsideCrossing = w.t;
            }
        }
        return seen;
    }

    private static boolean isM2(AutoRoute r) {
        return r.id().equals(PartnerTeamRoutes.M2);
    }

    /** POLLEN in the volley: M^2 fires 3 (Team M's 4 make 7, no tip over our robot), WATER BEARS all 4. */
    private static int volley(AutoRoute r) {
        return isM2(r) ? PartnerTeamRoutes.M2_VOLLEY : PartnerTeamRoutes.WATER_BEARS_VOLLEY;
    }

    /** 4 POLLEN out of each FLOWER: M^2 releases one FLOWER, WATER BEARS two. */
    private static int flowerPollen(AutoRoute r) {
        return isM2(r) ? GameRules.FLOWER_POLLEN : 2 * GameRules.FLOWER_POLLEN;
    }

    /** Runs the route with the partner tipping at {@code tipAt} (s), watching the partner rules. */
    private static Watch run(RouteWorld w, AutoRoute r, double tipAt, String what) {
        w.partnerTipAt = tipAt;
        Watch seen = watch(w);
        assertPartnerRules(what, r, seen);
        return seen;
    }

    /** The partner rules, checked on the simulated robot (not on the plan). */
    private static void assertPartnerRules(String what, AutoRoute r, Watch seen) {
        if (isM2(r)) {
            assertTrue(what + ": in Team M's spot at " + seen.inTeamMSpot, Double.isNaN(seen.inTeamMSpot));
            assertTrue(what + ": under the HIVE or in its spill zone until " + seen.lastUnderOrInSpill,
                    seen.lastUnderOrInSpill <= PartnerTeamRoutes.M2_SAFE_BY_SEC);
        } else {
            assertTrue(what + ": in Coastside's crossing at " + seen.inCoastsideCrossing, Double.isNaN(seen.inCoastsideCrossing));
            assertTrue(what + ": under the HIVE at " + seen.lastUnder, Double.isNaN(seen.lastUnder));
        }
    }

    /** What every run needs: done in time, no clip, every FLOWER released, no POLLEN taken, parked in the zone off every wall. */
    private static void assertFinishedAndParked(String what, AutoRoute r, RouteWorld w) {
        assertTrue(what + ": finished at " + w.t + " s: " + w.lastOut.status.line(), w.executor.finished());
        assertTrue(what + ": inside the AUTO limit, ended at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        assertEquals(what + ": no clip of a wall, the HIVE or a FLOWER plate; first " + w.firstClip, 0, w.clipTicks);
        assertEquals(what + ": every FLOWER gave all its POLLEN", flowerPollen(r), w.releasedFromFlowers);
        assertEquals(what + ": the robot took none of it", 4 - w.shotsFired, w.balls);
        assertTrue(what + ": never more than 4 (G407): " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertEquals(what + ": the runner counts what the simulation holds", w.balls, w.executor.pollenHeld());
        assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
        Footprint f = Footprint.of(w.pose());
        assertNotNull(what + ": in the LOADING ZONE at " + w.pose(), f.clippedBounds(w.plan.field().ownLoadingZone()));
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        assertTrue(what + ": off every wall (LEAVE) at " + w.pose(), b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m);
    }

    @Test
    public void withThePartnerTippingOnTimeBothRoutesShootReleaseEveryFlowerAndPark() {
        for (AutoRoute red : PartnerTeamRoutes.routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                double tipAt = r.partnerTipSec();
                String what = r.id() + "/" + a + ", tip at " + tipAt;
                RouteWorld w = new RouteWorld(r.analyze());
                run(w, r, tipAt, what);
                assertFinishedAndParked(what, r, w);
                assertEquals(what + ": the volley was fired", volley(r), w.shotTimes.size());
                assertEquals(what + ": all into the cell that came up", volley(r), w.shotsIntoUpCell);
                for (double shot : w.shotTimes) {
                    assertTrue(what + ": a POLLEN left at " + shot + " s, before the cell was seen UP for " + SETTLE + " s", shot >= tipAt + SETTLE);
                }
                assertFalse(what, w.executor.tipNeverConfirmed());
                assertTrue(what + ": nothing failed: " + w.executor.failures(), w.executor.failures().isEmpty());
            }
        }
    }

    @Test
    public void withNoTipBothRoutesSkipTheVolleyButStillReleaseEveryFlowerAndPark() {
        for (AutoRoute red : PartnerTeamRoutes.routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                String what = r.id() + "/" + a + ", no tip";
                RouteWorld w = new RouteWorld(r.analyze());
                run(w, r, Double.POSITIVE_INFINITY, what);
                assertFinishedAndParked(what, r, w);
                assertEquals(what + ": no POLLEN left the robot", 0, w.shotTimes.size());
                assertEquals(what + ": it still holds its 4 pre-loads", 4, w.balls);
                assertTrue(what, w.executor.tipNeverConfirmed());
                assertTrue(what + ": the reason is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("gave up waiting"));
            }
        }
    }

    /** Route time (s) when the simulated robot starts its WAIT_FOR_TIP (the partner tips on time). */
    private static double simulatedWaitStart(AutoRoute r) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.partnerTipAt = r.partnerTipSec();
        while (w.t < LIMIT && (w.lastOut == null || w.lastOut.status.phase != RouteExecutor.Phase.WAITING_FOR_TIP)) {
            w.tick();
        }
        return w.t;
    }

    /**
     * Situation (review): the simulated robot drives faster than the plan, so it reached the wait early and hid a give-up time that left
     * no room for the camera's 0.5 s steady count. Expected: held back at the start so it reaches the wait 0.2 s LATER than the plan,
     * the robot still sees the tip in time and fires its volley.
     */
    @Test
    public void aRobotSlowerThanThePlanStillGetsTheVolley() {
        for (AutoRoute red : PartnerTeamRoutes.routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                double planned = PartnerTeamRoutes.waitStart(r.analyze());
                double delay = Math.max(0.0, planned - simulatedWaitStart(r)) + 0.2;
                RouteWorld w = new RouteWorld(r.analyze());
                w.partnerTipAt = r.partnerTipSec();
                w.frozen = true;
                w.runFor(delay);
                w.frozen = false;
                w.runUntilFinished(LIMIT + 1.0);
                String what = r.id() + "/" + a + ", held back " + delay + " s";
                assertEquals(what + ": the volley was fired; " + w.executor.failures(), volley(r), w.shotTimes.size());
                assertTrue(what + ": finished at " + w.t, w.executor.finished());
                assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
            }
        }
    }

    @Test
    public void aTipAtTheLatestTimeTheTextPromisesStillGetsTheVolley() {
        for (AutoRoute red : PartnerTeamRoutes.routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                double tipAt = PartnerTeamRoutes.quotedLatestTip(r.analyze());      // the latest tip the text promises (with its margin)
                String what = r.id() + "/" + a + ", late tip at " + tipAt;
                RouteWorld w = new RouteWorld(r.analyze());
                run(w, r, tipAt, what);
                assertFinishedAndParked(what, r, w);
                assertEquals(what + ": the volley was fired", volley(r), w.shotTimes.size());
            }
        }
    }

    /**
     * Situation: WATER BEARS holds until 11.0 s on the route clock. Expected: the simulated robot (which may drive faster than the plan)
     * does not leave the hold before 11.0 s, so it never meets Coastside crossing into the zone.
     */
    @Test
    public void waterBearsLeavesTheHoldOnlyAtTheClockTime() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = PartnerTeamRoutes.routes().get(1).forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            w.partnerTipAt = r.partnerTipSec();
            double holdStart = Double.NaN;
            double holdEnd = Double.NaN;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                boolean waiting = w.lastOut.status.phase == RouteExecutor.Phase.WAITING;
                if (waiting && Double.isNaN(holdStart)) {
                    holdStart = w.t;
                }
                if (!waiting && !Double.isNaN(holdStart) && Double.isNaN(holdEnd)) {
                    holdEnd = w.t;
                }
            }
            assertTrue(a + ": reached the hold at " + holdStart, holdStart < PartnerTeamRoutes.COASTSIDE_PARKED_SEC);
            assertTrue(a + ": left the hold at " + holdEnd, holdEnd >= PartnerTeamRoutes.COASTSIDE_PARKED_SEC);
            assertTrue(a + ": left the hold at " + holdEnd, holdEnd <= PartnerTeamRoutes.COASTSIDE_PARKED_SEC + 2 * RouteWorld.DT);
        }
    }
    /**
     * Situation (review): WATER BEARS on time, but the robot is stuck for 0.3 s (or 1.0 s) on the drive past Coastside, 0.3 s into it
     * (a brush past Coastside, a slow follower). Before, a 0.25 s stall made it give up and skip all 4 shots. Expected: it still fires
     * all 4, never under the HIVE, and parks in time (the second release is cut short if needed).
     */
    @Test
    public void waterBearsStuckOnTheDrivePastCoastsideStillShootsAll4() {
        for (double stall : new double[] {0.3, 1.0}) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = PartnerTeamRoutes.routes().get(1).forAlliance(a);
                RouteAnalysis plan = r.analyze();
                int driveStep = -1;
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.WaitForTip) {
                        driveStep = info.index - 1;       // the drive past Coastside ends at the wait
                    }
                }
                RouteWorld w = new RouteWorld(plan);
                w.partnerTipAt = r.partnerTipSec();
                double stallFrom = Double.NaN;
                while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                    if (Double.isNaN(stallFrom) && w.lastOut != null && w.lastOut.status.stepNumber - 1 == driveStep) {
                        stallFrom = w.t + 0.3;
                    }
                    w.frozen = !Double.isNaN(stallFrom) && w.t >= stallFrom && w.t < stallFrom + stall;
                    w.tick();
                }
                String what = r.id() + "/" + a + ", stuck " + stall + " s past Coastside";
                assertFalse(what + ": " + w.executor.failures(), w.executor.tipNeverConfirmed());
                assertEquals(what + ": all 4 fired; " + w.executor.failures(), PartnerTeamRoutes.WATER_BEARS_VOLLEY, w.shotTimes.size());
                assertTrue(what + ": finished at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
                assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
                assertNotNull(what + ": parked", Footprint.of(w.pose()).clippedBounds(w.plan.field().ownLoadingZone()));
            }
        }
    }

    /**
     * Situation (review): M^2 with a weak flywheel that sits just under the shot counter's dip line (the counter never arms). Before,
     * the feeder let all 4 POLLEN out (4 + Team M's 4 tip the rear cell) and the volley ran to 16.2 s, under the HIVE when Team M's shot
     * can tip it. Expected, for flywheels from 90 to 100 % of the target and a tip on time or at the promised latest: never more than
     * 3 POLLEN leave the robot, and the volley step is over by its end-by time.
     */
    @Test
    public void m2NeverFiresAFourthPollenAndEndsItsVolleyInTimeWithAWeakFlywheel() {
        AutoRoute r = PartnerTeamRoutes.routes().get(0);
        RouteAnalysis plan = r.analyze();
        double endBy = ((Step.Shoot) r.step(3)).endBySec();
        for (double frac : new double[] {1.0, 0.96, 0.95, 0.94, 0.935, 0.93, 0.92, 0.90}) {
            for (double tipAt : new double[] {r.partnerTipSec(), PartnerTeamRoutes.quotedLatestTip(plan)}) {
                RouteWorld w = new RouteWorld(plan);
                w.partnerTipAt = tipAt;
                w.flyMaxFrac = frac;
                double volleyOver = Double.NaN;
                while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                    w.tick();
                    if (Double.isNaN(volleyOver) && w.lastOut.status.stepNumber - 1 > 3) {
                        volleyOver = w.t;
                    }
                }
                String what = "flywheel " + frac + ", tip " + tipAt;
                assertTrue(what + ": " + w.shotTimes, w.shotTimes.size() <= PartnerTeamRoutes.M2_VOLLEY);
                assertTrue(what + ": volley over at " + volleyOver, volleyOver <= endBy + 2 * RouteWorld.DT);
                assertTrue(what + ": finished at " + w.t, w.executor.finished());
            }
        }
    }
}
