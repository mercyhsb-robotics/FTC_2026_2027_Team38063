package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.vision.TipConfirmation;
import org.firstinspires.ftc.teamcode.logic.vision.TipWait;

/** WAIT_FOR_TIP: holds until the camera sees the next volley's cell come up, or gives up. */
final class TipWaitRunner extends StepRunner {
    private final Side target;
    /** Null = no volley after it: nothing to wait for. */
    private final TipWait wait;

    TipWaitRunner(RouteExecutor run, RouteAnalysis.StepInfo info) {
        super(run);
        this.target = nextVolleySide(info.index);
        if (target == null) {
            this.wait = null;
            return;
        }
        double deadline = run.plan.effectiveGiveUpSec(info);
        this.wait = new TipWait(new TipConfirmation(run.tracker, target, TipConfirmation.Config.fromConstants()), deadline);
        show(RouteExecutor.Phase.WAITING_FOR_TIP,
                String.format(Locale.ROOT, "waiting for the camera to see the %s cell tipped up (gives up at %.1f s)", target, deadline));
    }

    private Side nextVolleySide(int from) {
        for (int j = from + 1; j < run.plan.steps().size(); j++) {
            if (run.plan.step(j).step instanceof Step.Shoot) {
                return run.plan.step(j).targetSide;
            }
        }
        return null;
    }

    /** Latest tip (route s) that still fits the full plan; NaN = no late branch. */
    private double switchSec() {
        return run.plan.lateAfterSec(run.plan.step(run.index));
    }

    @Override
    void ifCutNow(ParkGuardWatch.Cut cut) {
        // it gives up: the same as tick() and markTipFailed()
        cut.lateBranch |= !Double.isNaN(switchSec());
        if (!cut.tipFailed && run.giveUpPlan != null) {
            cut.plan = run.giveUpPlan;
            cut.lateBranch |= run.giveUpLate;
        }
        cut.tipFailed = true;
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        if (wait == null) {
            return true;
        }
        out.drive = DriveCommand.hold(run.holdPose);
        TipWait.Outcome outcome = wait.update(run.now, run.frame, run.views);
        boolean parkNow = run.guard.parkNow;
        // once the park guard fired even a tip seen now is too late: its time counts the no-tip plan
        if (outcome == TipWait.Outcome.CONFIRMED && !parkNow) {
            run.waitConfirmedSide = target;
            run.event("the camera has seen the " + target + " cell up and steady: the HIVE has tipped");
            pickBranch();
            return true;
        }
        if (outcome == TipWait.Outcome.GAVE_UP || parkNow) {
            String why = outcome == TipWait.Outcome.GAVE_UP ? wait.why(run.now) : "the park guard: no time left to wait";
            run.lateBranch |= !Double.isNaN(switchSec());      // the full-plan steps need the tip too
            run.markTipFailed();
            out.flywheelTps = RouteExecutor.IDLE_TPS;
            run.gate.close();
            run.fail("gave up waiting for the HIVE to tip (" + why + "): every volley that needs the tip is skipped, the route goes on to LEAVE and PARK"
                    + (run.plan != run.fullPlan ? " by its no-tip plan" : ""));
            return true;
        }
        double tps = run.preSpinTps(run.index);
        RouteExecutor.spin(out, tps);
        int volley = run.plan.preSpinVolleyIndex(run.index);
        run.gateWhileWaiting(out, tps, run.holdPose, volley >= 0 && run.plan.step(volley).cameraTurnsAfterWait);
        run.doing = String.format(Locale.ROOT, "waiting for the %s cell to come up: %s", target, wait.why(run.now));
        return false;
    }

    /** A tip after the switch time: the late plan, unless a FLOWER collect comes first and decides itself. */
    private void pickBranch() {
        double switchSec = switchSec();
        if (run.lateBranch || !(run.now > switchSec)) {
            return;
        }
        if (run.route.lateDecisionAtFlower(run.index)) {
            run.event(String.format(Locale.ROOT, "the tip was seen after %.1f s: the late decision is deferred to the FLOWER"
                    + " collect (the late branch only if the full plan no longer fits there)", switchSec));
        } else {
            run.lateBranch = true;
            run.plan = run.plan.latePlan();
            run.event(String.format(Locale.ROOT, "the tip was seen after %.1f s: the late branch (the full plan no longer fits)", switchSec));
        }
    }
}
