package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/** Tests {@link ParkGuard}: which steps a late robot keeps, the time it needs to PARK, and when it must leave. */
public class ParkGuardTest {
    private static final double CLOCK = GameRules.AUTO_DURATION_SEC;
    /** POLLEN enough for every tipping volley. */
    private static final int PLENTY = 99;
    private static final ParkGuard.Clearance ALWAYS_CLEAR = (from, to) -> true;
    private static final ParkGuard.Clearance NEVER_CLEAR = (from, to) -> false;

    private static ParkGuard.Tail tail(Case c, int from, int held, ParkGuard.Clearance clear, double factor) {
        return ParkGuard.Tail.of(c.plan, from, held, null, -1, c.late, false, null, false, clear, new ParkGuard.Memo(), factor);
    }

    /** Seconds to PARK from {@code at}: {@code firstSec} first, then the kept steps from step {@code from}. */
    private static double needSec(Case c, int from, Pose2 at, int held, double firstSec, double nowSec, ParkGuard.Clearance clear) {
        return firstSec + tail(c, from, held, clear, AutoPlanning.Run.PARK_GUARD_TIME_FACTOR).fromPose(from, at, nowSec + firstSec, clear);
    }

    /** Seconds to PARK as step {@code index} starts at {@code pose}. */
    private static double needSecAtStart(Case c, int index, Pose2 pose, int held, double nowSec, ParkGuard.Clearance clear) {
        ParkGuard.Tail t = tail(c, index, held, clear, AutoPlanning.Run.PARK_GUARD_TIME_FACTOR);
        return ParkGuard.needSecNow(t, c.plan.step(index), t.kept(index), pose, 0.0, nowSec, 0.0, clear);
    }

    /** The shipped settings: on, a 0.2 s run-time spare for the guard and the late checks, factor 1 (the plan's own times). */
    @Test
    public void theShippedSettings() {
        assertTrue(AutoPlanning.Run.PARK_GUARD_ON);
        assertEquals(0.2, AutoPlanning.Run.PARK_GUARD_MARGIN_SEC, 1e-12);
        assertEquals(0.2, AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC, 1e-12);
        assertEquals(0.0, AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC, 1e-12);
        assertEquals(0.0, AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC, 1e-12);
        assertEquals(1.0, AutoPlanning.Run.PARK_GUARD_TIME_FACTOR, 1e-12);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        assertEquals(AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC, cfg.lateVolleyParkMarginSec, 0.0);
    }

    /** 20 s + 10 s needed against a 30 s clock, a hair either side: exactly 30 s still fits; past it is due. */
    @Test
    public void dueAtTheExactBoundary() {
        assertFalse(ParkGuard.due(20.0, 10.0, CLOCK, 0.0));
        assertFalse(ParkGuard.due(20.0, 10.0 - 1e-9, CLOCK, 0.0));
        assertTrue(ParkGuard.due(20.0, 10.0 + 1e-9, CLOCK, 0.0));
        assertTrue("a margin leaves earlier", ParkGuard.due(20.0, 10.0, CLOCK, 1e-9));
    }

    /** The time factor 2 at every clock hold (the robot at its start 5 s before its time) and at every PARK. */
    @Test
    public void theTimeFactorScalesDrivingAndStepsNotAClockHold() {
        int holds = 0;
        int parks = 0;
        for (Case c : cases()) {
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0 || s.skipped) {
                    continue;
                }
                int held = s.pollenBefore;
                String at = c.name + " step " + (s.index + 1);
                ParkGuard.Tail one = tail(c, s.index, held, ALWAYS_CLEAR, 1.0);
                ParkGuard.Tail two = tail(c, s.index, held, ALWAYS_CLEAR, 2.0);
                if (s.step instanceof Step.Wait && ((Step.Wait) s.step).isUntil()) {
                    double until = ((Step.Wait) s.step).untilSec();
                    double need = ParkGuard.needSecNow(two, s, two.kept(s.index), s.from, 0.0, until - 5.0, 0.0, ALWAYS_CLEAR);
                    assertEquals(at + ": the hold is not scaled", 5.0 + two.afterSec(s.index, until), need, 1e-9);
                    holds++;
                }
                if (s.step.kind() == StepKind.PARK) {
                    double need = ParkGuard.needSecNow(two, s, two.kept(s.index), s.from, 0.0, s.startSec, 0.0, ALWAYS_CLEAR);
                    assertEquals(at + ": PARK", 2.0 * s.durationSec, need, 1e-9);
                    parks++;
                }
                if (!holdAfter(c.plan, s.index)) {
                    assertEquals(at + ": no hold after it", 2.0 * one.afterSec(s.index, s.endSec()), two.afterSec(s.index, s.endSec()), 1e-9);
                }
            }
        }
        assertTrue("clock holds checked", holds > 0);
        assertTrue("PARK steps checked", parks > 0);
    }

    /** True if a WAIT until a clock time comes after step {@code index}. */
    private static boolean holdAfter(RouteAnalysis plan, int index) {
        for (int j = index + 1; j < plan.steps().size(); j++) {
            Step s = plan.step(j).step;
            if (s instanceof Step.Wait && ((Step.Wait) s).isUntil()) {
                return true;
            }
        }
        return false;
    }

    /**
     * Every step of every menu route (both alliances; full, late and no-tip plans), from step 1, the robot holding plenty of POLLEN
     * (every tipping volley can be loaded).
     */
    @Test
    public void keptStepsFollowTheRulesOnEveryPlan() {
        int tipping = 0;
        int cutVolleys = 0;
        int holds = 0;
        for (Case c : cases()) {
            ParkGuard.Tail t = tail(c, 1, PLENTY, ALWAYS_CLEAR, 1.0);
            int last = t.lastCuttable();
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                AutoRoute route = c.plan.route();
                boolean kept = t.kept(s.index);
                String at = c.name + " step " + (s.index + 1) + " " + s.step.kind();
                if (s.index == 0 || t.leftOut(s.index)) {
                    assertFalse(at + ": left out", kept);
                    continue;
                }
                switch (s.step.kind()) {
                    case PARK:
                        assertTrue(at, kept);
                        break;
                    case SHOOT:
                        // a volley for "no tip seen" is a bonus shot: cut too
                        assertEquals(at, ParkGuard.tipping(s, route), kept);
                        tipping += kept ? 1 : 0;
                        cutVolleys += kept ? 0 : 1;
                        break;
                    case INTAKE:
                    case WAIT_FOR_TIP:
                        assertFalse(at, kept);
                        break;
                    case WAIT:
                        assertTrue(at, kept);
                        holds += ((Step.Wait) s.step).isUntil() ? 1 : 0;
                        break;
                    case DRIVE:
                        assertEquals(at, s.index > last, kept);
                        break;
                    default:
                        throw new AssertionError(at);
                }
                if (s.index > last) {
                    assertFalse(at + ": nothing cuttable after the last cuttable step", ParkGuard.cuttable(s, route));
                }
            }
        }
        assertTrue("some tipping volleys", tipping > 0);
        assertTrue("some volleys that may be cut", cutVolleys > 0);
        assertTrue("some clock holds", holds > 0);
    }

    /**
     * Every menu route plan from step 1, the robot holding no POLLEN (every pick-up is cut once the guard fires): no tipping volley is
     * kept: the robot could not load it, so it is cut too (not counted, not run).
     */
    @Test
    public void aTippingVolleyTheRobotCannotLoadIsCut() {
        int checked = 0;
        for (Case c : cases()) {
            ParkGuard.Tail t = tail(c, 1, 0, ALWAYS_CLEAR, 1.0);
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index > 0 && !t.leftOut(s.index) && ParkGuard.tipping(s, c.plan.route())) {
                    assertFalse(c.name + " step " + (s.index + 1), t.kept(s.index));
                    checked++;
                }
            }
        }
        assertTrue("tipping volleys checked", checked > 0);
    }

    /**
     * Every WAIT until a clock time (the partner-safety holds), the robot at its start 5 s before its time: it is kept, and the time to
     * PARK is the 5 s wait plus the time after it.
     */
    @Test
    public void aClockHoldIsKeptAndCountedToItsTime() {
        int holds = 0;
        for (Case c : cases()) {
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0 || s.skipped || !(s.step instanceof Step.Wait) || !((Step.Wait) s.step).isUntil()) {
                    continue;
                }
                double until = ((Step.Wait) s.step).untilSec();
                int held = s.pollenBefore;
                double need = needSecAtStart(c, s.index, s.from, held, until - 5.0, ALWAYS_CLEAR);
                double after = needSec(c, s.index + 1, s.to, held, 0.0, until, ALWAYS_CLEAR);
                assertEquals(c.name + " step " + (s.index + 1), 5.0 + after, need, 1e-9);
                holds++;
            }
        }
        assertTrue("clock holds checked", holds > 0);
    }

    /**
     * The start of every cut DRIVE leg of every menu route plan: while it runs the guard counts the leg running on: its planned time (at
     * least the straight move) plus the time after it, clear or not.
     */
    @Test
    public void aCutDriveLegCountsWhatTheRunnerDoes() {
        int legs = 0;
        int fromHere = 0;
        for (Case c : cases()) {
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0 || s.step.kind() != StepKind.DRIVE) {
                    continue;
                }
                int held = s.pollenBefore;
                ParkGuard.Tail t = tail(c, s.index, held, NEVER_CLEAR, 1.0);
                if (t.kept(s.index) || t.leftOut(s.index)) {
                    continue;
                }
                String at = c.name + " step " + (s.index + 1);
                double leg = ParkGuard.runningKeptSec(s, s.from, 0.0, c.plan.timing(), held > 0);
                double runs = needSecAtStart(c, s.index, s.from, held, s.startSec, NEVER_CLEAR);
                assertEquals(at + ": not clear", leg + needSec(c, s.index + 1, s.to, held, 0.0, s.startSec + leg,
                        NEVER_CLEAR), runs, 1e-9);
                legs++;
                int k = t.nextKept[s.index + 1];
                if (k >= c.plan.steps().size() || c.plan.step(k).step instanceof Step.Wait) {
                    continue;              // no kept step after it (the leg runs), or a clock hold (counted to its time)
                }
                RouteAnalysis.StepInfo next = c.plan.step(k);
                assertEquals(at + ": clear, still running", leg + needSec(c, s.index + 1, s.to, held, 0.0,
                        s.startSec + leg, ALWAYS_CLEAR),
                        needSecAtStart(c, s.index, s.from, held, s.startSec, ALWAYS_CLEAR), 1e-9);
                double straight = needSec(c, s.index, s.from, held, 0.0, s.startSec, ALWAYS_CLEAR);
                if (ParkGuard.legFromHere(s.from, next)) {
                    double kept = Math.max(next.durationSec, c.plan.timing().moveSeconds(s.from, next.to, held > 0));
                    ParkGuard.Tail clear = tail(c, s.index, held, ALWAYS_CLEAR, 1.0);
                    assertEquals(at + ": clear, step " + (k + 1) + " from here", kept + clear.afterSec(k, s.startSec + kept), straight, 1e-9);
                    fromHere++;
                    continue;
                }
                assertTrue(at + ": clear", straight >= c.plan.timing().moveSeconds(s.from, next.from, held > 0) + next.durationSec - 1e-9);
            }
        }
        assertTrue("cut DRIVE legs checked", legs > 0);
        assertTrue("kept legs that drive from here checked", fromHere > 0);
    }

    /**
     * The robot stands where the PARK step starts, and at the route start: at PARK it needs exactly PARK's planned time; at the start it
     * needs no more than the whole plan.
     */
    @Test
    public void theNeededTimeSumsTheKeptSteps() {
        for (Case c : cases()) {
            RouteAnalysis.StepInfo park = parkStep(c.plan);
            if (park == null || park.skipped) {
                continue;
            }
            int held = park.pollenBefore;
            for (ParkGuard.Clearance clear : new ParkGuard.Clearance[] {ALWAYS_CLEAR, NEVER_CLEAR}) {
                assertEquals(c.name, park.durationSec, needSec(c, park.index, park.from, held, 0.0, park.startSec,
                        clear), 1e-9);
                assertEquals(c.name + ": the extra time is added", park.durationSec + 1.5,
                        needSec(c, park.index, park.from, held, 1.5, park.startSec, clear), 1e-9);
                RouteAnalysis.StepInfo first = c.plan.step(1);
                double fromStart = needSec(c, 1, first.from, first.pollenBefore, 0.0, first.startSec, clear);
                assertTrue(c.name + ": " + fromStart + " s", fromStart <= c.plan.totalSeconds() + 1e-9);
            }
        }
    }

    /**
     * A kept step that runs: its planned time minus the time it already ran, at least the straight move to its end: at its start the
     * planned time; after all of it the straight move (0 if the robot is at its end).
     */
    @Test
    public void aRunningKeptStepCountsWhatIsLeft() {
        RouteAnalysis plan = RouteCatalog.all().get(0).analyze();
        RouteAnalysis.StepInfo park = parkStep(plan);
        assertEquals(park.durationSec, ParkGuard.runningKeptSec(park, park.from, 0.0, plan.timing(), false), 1e-9);
        assertEquals(0.0, ParkGuard.runningKeptSec(park, park.to, park.durationSec + 1.0, plan.timing(), false), 1e-9);
    }

    /** THE KEY TEST: a robot on plan is never told to leave early. */
    @Test
    public void onPlanTheGuardNeverFires() {
        StringBuilder report = new StringBuilder();
        for (Case c : cases()) {
            double slack = Double.POSITIVE_INFINITY;
            String where = "";
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0) {
                    continue;                                   // START
                }
                for (ParkGuard.Clearance clear : new ParkGuard.Clearance[] {ALWAYS_CLEAR, NEVER_CLEAR}) {
                    double need = needSecAtStart(c, s.index, s.from, s.pollenBefore, s.startSec, clear);
                    assertFalse(String.format(Locale.ROOT, "%s step %d %s at %.2f s: needs %.2f s to PARK", c.name, s.index + 1,
                                    s.step.kind(), s.startSec, need),
                            ParkGuard.due(s.startSec, need, CLOCK, AutoPlanning.Run.PARK_GUARD_MARGIN_SEC));
                    double left = CLOCK - s.startSec - need;
                    if (left < slack) {
                        slack = left;
                        where = "step " + (s.index + 1) + " " + s.step.kind() + (clear == NEVER_CLEAR ? " (not clear)" : "");
                    }
                }
            }
            report.append(String.format(Locale.ROOT, "%-44s smallest slack %5.2f s at %s%n", c.name, slack, where));
        }
        System.out.print(report);
    }

    /** One plan to check, its name and whether the runner is on the late branch with it. */
    private static final class Case {
        final RouteAnalysis plan;
        final String name;
        final boolean late;

        Case(RouteAnalysis plan, String name, boolean late) {
            this.plan = plan;
            this.name = name;
            this.late = late;
        }
    }

    /** Every menu route, both alliances: the full plan, the late plan and the no-tip plan (as {@code markTipFailed} sets the branch). */
    private static java.util.List<Case> cases() {
        java.util.List<Case> out = new java.util.ArrayList<Case>();
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                RouteAnalysis full = red.forAlliance(a).analyze();
                String name = red.id() + " " + a;
                out.add(new Case(full, name, false));
                if (full.latePlan() != null) {
                    out.add(new Case(full.latePlan(), name + " late", true));
                }
                if (full.giveUpPlan() != null) {
                    out.add(new Case(full.giveUpPlan(), name + " no tip", full.lateBranchWait() != null));
                }
            }
        }
        return out;
    }

    private static RouteAnalysis.StepInfo parkStep(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo s : plan.steps()) {
            if (s.step.kind() == StepKind.PARK) {
                return s;
            }
        }
        return null;
    }
}
