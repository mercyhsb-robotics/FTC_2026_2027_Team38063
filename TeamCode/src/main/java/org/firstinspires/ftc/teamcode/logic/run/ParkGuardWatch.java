package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/**
 * Runs the park guard ({@link ParkGuard}) once per loop: when the robot can only just still reach PARK, the steps that may be cut are
 * cut from then on. On plan it never fires.
 */
final class ParkGuardWatch {
    /** What the running step still does if it is cut now, and the state of the run after it. */
    static final class Cut {
        /** True if the step finishes first. */
        boolean kept;
        /** Time (s) to back out of a FLOWER or the GARDEN first (0 = it leaves at once). */
        double backOutSec;
        int held;
        Side upSide;
        /** POLLEN the UP cell still needs to tip (-1 = the plan's number). */
        int upNeeded;
        RouteAnalysis plan;
        boolean lateBranch;
        boolean tipFailed;
    }

    private final RouteExecutor run;
    /** True once the guard said "leave for PARK now". */
    boolean parkNow;
    private final ParkGuard.Memo memo = new ParkGuard.Memo();
    /** The kept steps from the running step on, and after it. */
    private ParkGuard.Tail keptTail;
    private ParkGuard.Tail needTail;
    private final ParkGuard.Clearance clearPlanned;
    private final ParkGuard.Clearance clearLive;

    ParkGuardWatch(final RouteExecutor run) {
        this.run = run;
        this.clearPlanned = new ParkGuard.Clearance() {
            @Override
            public boolean clear(Pose2 from, Pose2 to) {
                return run.planner.holdIsSafe(from, to);
            }

            @Override
            public boolean legClear(Pose2 from, Pose2 to, boolean constant) {
                return run.planner.legIsSafe(from, to, constant);
            }
        };
        final LastCheck move = new LastCheck();
        final LastCheck linear = new LastCheck();
        final LastCheck constantHeading = new LastCheck();
        this.clearLive = new ParkGuard.Clearance() {
            @Override
            public boolean clear(Pose2 from, Pose2 to) {
                return move.isFor(from, to, run.now) ? move.answer : move.keep(clearPlanned.clear(from, to));
            }

            @Override
            public boolean legClear(Pose2 from, Pose2 to, boolean constant) {
                LastCheck leg = constant ? constantHeading : linear;
                return leg.isFor(from, to, run.now) ? leg.answer : leg.keep(clearPlanned.legClear(from, to, constant));
            }
        };
    }

    /** The last clear check from where the robot stands; kept a moment, so the guard stays quick every loop. */
    private static final class LastCheck {
        private static final double RECHECK_IN = 1.0;
        private static final double RECHECK_DEG = 3.0;
        private static final double RECHECK_SEC = 0.1;
        private Pose2 from;
        private Pose2 to;
        private double sec;
        boolean answer;

        /** True if {@link #answer} still holds; else a new check starts. */
        boolean isFor(Pose2 newFrom, Pose2 newTo, double nowSec) {
            boolean still = from != null && newFrom.distanceTo(from) <= RECHECK_IN
                    && Angles.distance(newFrom.heading, from.heading) <= Math.toRadians(RECHECK_DEG);
            if (newTo == to && (still || nowSec - sec < RECHECK_SEC)) {
                return true;
            }
            from = newFrom;
            to = newTo;
            sec = nowSec;
            return false;
        }

        boolean keep(boolean newAnswer) {
            answer = newAnswer;
            return answer;
        }
    }

    /** True if a late robot still runs step {@code i} (the running step or a later one). */
    boolean keeps(int i) {
        int upNeeded = run.fill.stillNeeded();
        if (keptTail == null || !keptTail.isFor(run.plan, run.index, run.held, run.fill.upSide(), upNeeded, run.lateBranch, run.tipFailed)) {
            keptTail = tail(run.plan, run.index, run.held, run.fill.upSide(), upNeeded, run.lateBranch, run.tipFailed);
        }
        return keptTail.kept(i);
    }

    private ParkGuard.Tail tail(RouteAnalysis plan, int from, int held, Side up, int upNeeded, boolean lateBranch, boolean tipFailed) {
        return ParkGuard.Tail.of(plan, from, held, up, upNeeded, lateBranch, tipFailed, run.giveUpPlan, run.giveUpLate, clearPlanned, memo,
                run.cfg.parkGuardTimeFactor);
    }

    /** One loop: fires if PARK can no longer be reached by the plan's times from where the robot is. */
    void check() {
        if (!run.cfg.parkGuardOn || parkNow || run.finished || run.index <= 0 || run.index >= run.route.size()) {
            return;
        }
        double need = needSec();
        if (ParkGuard.due(run.now, need, run.cfg.clockStopSec, run.cfg.parkGuardMarginSec)) {
            fire(String.format(Locale.ROOT, "%.1f s left, %.1f s needed to PARK", run.cfg.clockStopSec - run.now, need));
        }
    }

    /** Time (s) to PARK from here, keeping only the steps that are never cut. */
    private double needSec() {
        RouteAnalysis.StepInfo s = run.plan.step(run.index);
        if (run.runner == null) {                 // the step has not begun
            boolean kept = keeps(run.index);
            return ParkGuard.needSecNow(keptTail, s, kept, run.pose, 0.0, run.now, 0.0, clearLive);
        }
        boolean drive = s.step.kind() == StepKind.DRIVE;
        Cut c = new Cut();
        c.kept = s.step.kind() == StepKind.WAIT || s.step.kind() == StepKind.PARK;
        c.held = run.held;
        c.upSide = run.fill.upSide();
        c.upNeeded = run.fill.stillNeeded();
        c.plan = run.plan;
        c.lateBranch = run.lateBranch;
        c.tipFailed = run.tipFailed;
        run.runner.ifCutNow(c);
        if (needTail == null || !needTail.isFor(c.plan, run.index + 1, c.held, c.upSide, c.upNeeded, c.lateBranch, c.tipFailed)) {
            needTail = tail(c.plan, run.index + 1, c.held, c.upSide, c.upNeeded, c.lateBranch, c.tipFailed);
        }
        boolean kept = c.kept || (drive && needTail.lastCuttable() < 0);     // a leg is kept if nothing after it is cut
        return ParkGuard.needSecNow(needTail, s, kept, run.pose, run.now - run.stepStartSec, run.now, c.backOutSec, clearLive);
    }

    /** Leave for PARK now. A DRIVE leg that only leads to cut steps is replaced here; the other steps cut themselves. */
    void fire(String why) {
        parkNow = true;
        run.event("park guard: " + why + ": the steps that may be cut are cut, on to PARK");
        if (run.runner instanceof DriveRunner && !keeps(run.index)) {
            StepRunner straight = shortcut();
            if (straight != null) {
                run.stepStartSec = run.now;
                run.runner = straight;
            }
        }
    }

    /**
     * What the robot does instead of the cut DRIVE leg it is at: the next kept leg straight from here, or a straight move to where the
     * next kept step starts. Null if neither is clear of the walls, HIVE and FLOWERs: the leg runs as planned.
     */
    StepRunner shortcut() {
        int k = run.index + 1;
        while (k < run.route.size() && (run.skippedNow(k) || !keeps(k))) {
            k++;
        }
        if (k >= run.route.size()) {
            return null;
        }
        Pose2 here = run.here();
        RouteAnalysis.StepInfo next = run.plan.step(k);
        if (ParkGuard.legFromHere(here, next) && clearPlanned.legClear(here, next.to, ParkGuard.constantHeading(next))) {
            run.event("park guard: DRIVE leg cut: step " + (k + 1) + " drives from where the robot is");
            run.holdPose = here;
            return StepRunner.nothing(run);
        }
        if (!clearPlanned.clear(here, next.from)) {
            run.event("park guard: the straight move to step " + (k + 1) + " is not clear: the DRIVE leg runs");
            return null;
        }
        run.event("park guard: DRIVE leg cut: straight to where step " + (k + 1) + " starts, " + next.from);
        return new MoveRunner(run, next.from, true);
    }
}
