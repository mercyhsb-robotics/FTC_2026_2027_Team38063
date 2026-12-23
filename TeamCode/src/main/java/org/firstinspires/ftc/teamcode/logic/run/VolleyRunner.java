package org.firstinspires.ftc.teamcode.logic.run;

import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.TipConfirmation;
import org.firstinspires.ftc.teamcode.logic.vision.TipWait;

/**
 * SHOOT: one volley. Drives to the shooting pose, waits for the camera to confirm a tip if the volley needs one, then the
 * {@link AutoShootController} aims and fires. No camera, no shot at a cell the plan has seen tip (G417).
 */
final class VolleyRunner extends StepRunner {
    private enum Stage { MOVE, CONFIRM, FIRE }

    /** The camera's range may differ from the odometry's by this much (in) before the volley logs a check-the-camera line. */
    private static final double CAMERA_RANGE_CHECK_IN = 3.0;

    private final Step.Shoot step;
    private final RouteAnalysis.StepInfo info;
    private final Side target;
    private final double startSec;
    /** Route time (s) the volley must end so the rest of the route still fits. */
    private final double endBySec;
    /** POLLEN to fire. */
    private final int volley;
    /** A bonus volley only for "no tip seen": it fires only at a cell the camera itself sees UP (the partner may have tipped it, G417). */
    private final boolean noTipVolley;
    /** True if it fires only with a working camera. */
    private final boolean needsCamera;
    /** True for a volley the plan says tips the HIVE: never cut for time before its tip POLLEN are out. */
    private final boolean mustTip;
    /** POLLEN it fires before the park guard may cut it: what the cell still needs by our count, else the plan's number. */
    private final int guardTipShots;
    /** True if POLLEN from a collect came in since the last volley: longer empty times, and the intake pushes while it feeds. */
    private final boolean afterCollect;
    private final int tipsAtStart;
    /** Why there is no volley ("" = there is one). */
    private String skipReason;
    private Stage stage = Stage.FIRE;
    private Mover mover;
    /** Where the robot stands for the volley (null = the planner picks). */
    private Pose2 standPose;
    private boolean confirmNeeded;
    private TipWait wait;
    private AutoShootController controller;
    /** True after the controller's first loop: it must see the button up once before a press. */
    private boolean primed;
    private List<double[]> followWaypoints;
    private LegMotion followMotion;
    private boolean rangeChecked;
    /** The pre-spin speed (ticks/s) kept until the controller sets its own; NaN = no pre-spin. */
    private double keepTps = Double.NaN;
    /** True while the intake pushes POLLEN toward the feeder. */
    private boolean pushing;

    VolleyRunner(RouteExecutor run, Step.Shoot step, RouteAnalysis.StepInfo info) {
        super(run);
        this.step = step;
        this.info = info;
        this.target = info.targetSide;
        this.startSec = run.now;
        this.endBySec = Math.min(startSec + cfg.shootStepTimeoutSec, latestEndSec());
        this.volley = Math.min(step.count(), run.held);
        this.noTipVolley = run.route.giveUpOnly(info.index);
        this.needsCamera = info.tipDependent || noTipVolley;
        this.mustTip = info.tipped && !noTipVolley;
        int needed = run.fill.stillNeeded();
        this.guardTipShots = target == run.fill.upSide() && needed >= 0 ? Math.max(1, needed) : info.tipNeeded;
        this.afterCollect = run.collectPollenAboard && cfg.afterFlowerFirstBallExtraSec > 0.0;
        this.tipsAtStart = run.tracker.changeCount();
        run.phase = RouteExecutor.Phase.SHOOTING;
        this.skipReason = whySkipped();
        if (skipReason.isEmpty()) {
            startMove();
        }
        if (!skipReason.isEmpty()) {
            return;
        }
        boolean tipJustSeen = run.waitConfirmedSide == target && run.tracker.upSide() == target;
        confirmNeeded = noTipVolley || (info.tipDependent && !tipJustSeen);
        if (run.plan.preSpinVolleyIndex(info.index - 1) == info.index) {
            keepTps = run.preSpinTps(info.index - 1);
        }
    }

    /** The latest end (route s) that leaves time for the planned rest of the route, without the pick-ups that may be dropped. */
    private double latestEndSec() {
        double spare = Math.max(0.0, cfg.clockStopSec - run.plan.totalSeconds() - cfg.lateVolleyParkMarginSec);
        double latest = info.endSec() + spare + LateTimes.droppableAfterVolley(run.plan, info.index) + LateTimes.optionalAfter(run.plan, info.index);
        return step.hasEndBy() ? Math.min(latest, step.endBySec()) : latest;
    }

    /** Why this volley must not fire ("" = it may). */
    private String whySkipped() {
        String cameraDown = "the camera is not working (" + run.frame.status + "), so ";
        if (volley <= 0) {
            return "the robot holds no POLLEN, so there is nothing to shoot";
        }
        if (noTipVolley && run.cameraDead()) {
            return cameraDown + "the robot cannot see whether the " + target + " cell is still up "
                    + "(the partner may have tipped it): not firing on the start belief (no camera, no shot)";
        }
        if (info.tipDependent) {
            if (run.tipFailed) {
                return "the HIVE tip this volley needs was never confirmed by the camera (no camera, no shot)";
            }
            if (run.cameraDead()) {
                run.markTipFailed();
                return cameraDown + "the tip this volley needs cannot be confirmed (no camera, no shot)";
            }
            return "";
        }
        if (run.tracker.upSide() != target) {
            return "the robot believes the " + run.tracker.upSide() + " cell is up now, not the " + target + " cell the route shoots at: not firing at a cell that may face down (G417)";
        }
        if (!info.targetWasUp) {
            // a top-up: our own earlier volley tipped this cell down, so the camera must have seen it up again
            if (run.cameraDead()) {
                return cameraDown + "the robot cannot know whether the " + target + " cell is still up: not firing at a cell the plan says has tipped (no camera, no shot)";
            }
            if (!run.tracker.cameraConfirmed()) {
                return "the camera has not seen the " + target + " cell up, and the plan says it has tipped: not firing at it (G417)";
            }
        }
        return "";
    }

    /** Drives to the step's pose; without one, a volley after a tip drives to the planner's spot. Else it fires from here. */
    private void startMove() {
        Mover.Arrival closeEnough = new Mover.Arrival(run, AutoShoot.APPROACH_HANDOFF_IN, AutoShoot.APPROACH_HANDOFF_DEG,
                AutoShoot.APPROACH_HANDOFF_SPEED_IN_S, Run.ARRIVE_LOOSE_IN);
        if (step.poseOrNull() != null) {
            standPose = step.poseOrNull();
            mover = new Mover(run, standPose, closeEnough);
            show(RouteExecutor.Phase.MOVING, "driving to the shooting pose " + standPose);
        } else if (info.tipDependent) {
            ScoringPlanner.Solution sol = run.planner.solve(run.pose, run.field.cell(run.alliance, target));
            if (!sol.ok()) {
                skipReason = "the planner found no place to shoot the " + target + " cell from";
                return;
            }
            standPose = sol.pose;
            DriveCommand cmd = DriveCommand.waypoints(sol.waypoints, sol.pose, sol.turnHoldIn, sol.turnSettleIn,
                    run.motion(DrivePath.straight(run.here(), sol.pose), 1.0));
            mover = new Mover(run, sol.pose, cmd, closeEnough);
            show(RouteExecutor.Phase.MOVING, "driving to the " + target + " cell");
        } else {
            run.doing = "aiming";
            return;
        }
        stage = Stage.MOVE;
    }

    private int shotsFired() {
        return controller == null ? 0 : controller.shotsFired();
    }

    /** True if a park guard cut now lets it go on: it holds the POLLEN the tip needs and has not fired them all. */
    private boolean goesOnWhenCut() {
        return skipReason.isEmpty() && mustTip && run.held >= guardTipShots && shotsFired() < guardTipShots;
    }

    @Override
    void ifCutNow(ParkGuardWatch.Cut cut) {
        cut.held = Math.max(0, run.held - shotsFired());
        cut.kept = goesOnWhenCut();
        if (cut.kept) {
            cut.held -= Math.min(cut.held, guardTipShots - shotsFired());
            cut.upSide = target == null ? cut.upSide : target.opposite();     // then the other cell is up, with the plan's numbers
            cut.upNeeded = -1;
        }
    }

    /** True while the volley feeds, is done, or holds a "stay here" pose: an odometry reset now would move the robot. */
    boolean resetUnsafe() {
        if (controller == null) {
            return false;
        }
        AutoShootController.State s = controller.state();
        return s == AutoShootController.State.FEED || s == AutoShootController.State.DONE || controller.holdingInPlace();
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        if (!skipReason.isEmpty()) {
            run.gate.close();
            run.event("volley skipped: " + skipReason);
            if (needsCamera) {
                run.failures.add("step " + (run.index + 1) + ": volley skipped: " + skipReason);
            }
            return endHere();
        }
        if (cutForTime()) {
            return endVolley(shotsFired());
        }
        RouteExecutor.spin(out, keepTps);
        if (stage == Stage.MOVE) {
            if (!mover.tick(out)) {
                run.gate.close();
                return false;
            }
            endAt(standPose, mover.timedOut, "did not reach the shooting pose in time: the shooting sequence plans from where the robot is");
            if (mover.timedOut) {
                standPose = null;
            }
            if (confirmNeeded) {
                startConfirm();
            } else {
                stage = Stage.FIRE;
                run.doing = "aiming";
            }
        }
        if (stage == Stage.CONFIRM) {
            out.drive = DriveCommand.hold(run.holdPose);
            TipWait.Outcome outcome = wait.update(run.now, run.frame, run.views);
            if (outcome == TipWait.Outcome.WAITING) {
                run.gateWhileWaiting(out, keepTps, run.holdPose, info.cameraTurnsAfterWait);
                show(RouteExecutor.Phase.CONFIRMING_TIP,
                        String.format(Locale.ROOT, "waiting for the camera to see the %s cell up and steady: %s", target, wait.why(run.now)));
                return false;
            }
            if (outcome == TipWait.Outcome.GAVE_UP) {
                run.markTipFailed();
                run.gate.close();
                run.fail("the camera never confirmed the " + target + " cell up in time (" + wait.why(run.now) + "): the volley is skipped");
                return endHere();
            }
            run.event("the camera has seen the " + target + " cell up and steady");
            stage = Stage.FIRE;
        }
        return fire(out);
    }

    /** True (with a problem line) if the step timed out, runs too late for the rest of the route, or the park guard cuts it. */
    private boolean cutForTime() {
        int shots = shotsFired();
        if (run.now - startSec > cfg.shootStepTimeoutSec) {
            run.fail("the shoot step took longer than " + cfg.shootStepTimeoutSec + " s: given up after " + shots + " shot(s)");
        } else if (run.now > endBySec && !(mustTip && shots < info.tipNeeded)) {
            run.fail(String.format(Locale.ROOT, step.hasEndBy() && endBySec >= step.endBySec() - 1e-9
                            ? "the volley ran past %.1f s, the latest this route allows for it: given up after %d shot(s)"
                            : "the volley ran past %.1f s, the latest that still leaves time for LEAVE and PARK: given up after %d shot(s)",
                    endBySec, shots));
        } else if (run.guard.parkNow && !goesOnWhenCut()) {
            run.fail("the park guard cut the volley after " + shots + " shot(s) so the robot still parks");
        } else {
            return false;
        }
        return true;
    }

    private void startConfirm() {
        // the latest time the camera may confirm and still leave time for the volley and the rest (an optional collect is skipped if late)
        double deadline = cfg.timeBudgetSec - run.plan.totalSeconds() + info.launchSec + LateTimes.optionalAfter(run.plan, info.index);
        wait = new TipWait(new TipConfirmation(run.tracker, target, TipConfirmation.Config.fromConstants()), deadline);
        show(RouteExecutor.Phase.CONFIRMING_TIP, "waiting for the camera to see the " + target + " cell up and steady");
        stage = Stage.CONFIRM;
    }

    private AutoShootController newController() {
        AutoShootController.Config c = AutoShootController.Config.fromConstants();
        c.maxShots = volley;
        // The route decides where to stand; the camera only turns the robot onto the cell, never drives it.
        c.cameraServo = BioBuzzConstants.CameraServo.ENABLED;
        c.cameraOnly = false;
        c.servoMove = false;
        c.standPose = standPose;
        c.headingTrimMaxDeg = Math.min(c.headingTrimMaxDeg, c.servoLeashTurnDeg);
        c.maxUnseenFlips = 0;      // no driver: it never guesses the other cell
        // the first volley at the cell that starts UP may go on if the camera sees no tags
        c.trustStartBeliefIfBlind = !needsCamera && info.targetWasUp && !run.anyShotFired && run.tracker.changeCount() == 0;
        if (afterCollect) {
            c.firstBallMoreSec = cfg.afterFlowerFirstBallExtraSec;
            c.emptyBetweenBallsSec = cfg.afterCollectEmptyAfterShotSec;
            run.event(String.format(Locale.ROOT, "POLLEN from a collect: the first ball gets %.1f s more and the next ones %.1f s"
                    + " before the hopper counts as empty, and the intake pushes until %d shot(s) are counted",
                    cfg.afterFlowerFirstBallExtraSec, cfg.afterCollectEmptyAfterShotSec, run.held));
        }
        return new AutoShootController(run.alliance, run.field, run.planner, run.table, run.tracker, c);
    }

    private AutoShootController.Inputs controllerInputs() {
        AutoShootController.Inputs in = new AutoShootController.Inputs();
        in.nowSec = run.now;
        in.shootHeld = primed;
        in.pose = run.pose;
        in.speedInS = run.cur.speedInS;
        in.omegaRadS = run.cur.omegaRadS;
        in.motionKnown = run.motionKnown();
        in.poseTrusted = true;
        in.flywheelTps = run.cur.flywheelTps;
        in.frame = run.frame;
        in.views = run.views;
        return in;
    }

    private boolean fire(RouteExecutor.Outputs out) {
        run.phase = RouteExecutor.Phase.SHOOTING;
        if (controller == null) {
            controller = newController();
        }
        AutoShootController.Outputs co = controller.update(controllerInputs());
        run.shooterLine = String.format(Locale.ROOT, "%.0f / %.0f tps, at speed %s, gate %s", run.cur.flywheelTps, co.flywheelTargetTps,
                co.flywheelAtSpeed ? "yes" : "no", gateText(co));
        checkCameraRange(co);
        if (!primed) {
            // from now on the controller uses the run's gate, which may already be open from the wait
            primed = true;
            controller.shareGate(run.gate);
            out.drive = DriveCommand.hold(run.holdPose);
            RouteExecutor.spin(out, keepTps);
            run.gateWhileWaiting(out, keepTps, run.holdPose, info.cameraTurnsAfterWait);
            return false;
        }
        if (needsCamera && run.cameraDead()) {
            run.fail("the camera stopped working during a volley that " + (noTipVolley ? "needs it to see the cell up" : "depends on a tip")
                    + ": the volley is stopped (no camera, no shot)");
            return endVolley(co.shotsFired);
        }
        if (co.targetSide != null && co.targetSide != target) {
            run.event(run.tracker.cameraConfirmed()
                    ? "the camera saw the HIVE tip: the volley ends after " + co.shotsFired + " shot(s) (the other cell is up now)"
                    : "the robot changed its mind about which cell is up (the camera did not confirm it): the volley ends after "
                            + co.shotsFired + " shot(s)");
            return endVolley(co.shotsFired);
        }
        if (co.state == AutoShootController.State.FAULT) {
            run.fail("the shooting sequence stopped: " + controller.faultText());
            return endVolley(co.shotsFired);
        }
        if (co.state == AutoShootController.State.DONE) {
            return volleyDone(co.shotsFired);
        }
        run.doing = co.message + (!Double.isNaN(co.rangeIn) ? String.format(Locale.ROOT, " (%d/%d shots, range %.1f in)", co.shotsFired, volley, co.rangeIn) : "");
        out.drive = driveCommand(co);
        out.flywheelTps = co.flywheelTargetTps;
        boolean aiming = co.state == AutoShootController.State.PLAN || co.state == AutoShootController.State.APPROACH
                || co.state == AutoShootController.State.ALIGN;
        if (aiming && co.flywheelTargetTps <= RouteExecutor.IDLE_TPS) {
            RouteExecutor.spin(out, keepTps);
        }
        // no camera, no shot: a bad frame pauses the feeder
        out.feederOn = co.feederOn && !(needsCamera && !run.frame.usable()) && (!noTipVolley || targetSeenUp());
        // after a collect the intake pushes POLLEN toward the feeder until all it held are counted (then off: G407)
        pushing = (afterCollect && out.feederOn || run.carryToVolley) && co.shotsFired < run.held;
        out.intakeOn |= pushing;
        out.gateOpen = co.gateOpen;
        run.gateKept = true;
        return false;
    }

    private DriveCommand driveCommand(AutoShootController.Outputs co) {
        switch (co.driveMode) {
            case FOLLOW:
                if (co.waypoints != followWaypoints) {
                    // a new approach: its speed limits, worked out once
                    followWaypoints = co.waypoints;
                    followMotion = run.pose.distanceTo(co.holdPose) > 1e-6 ? run.motion(DrivePath.straight(run.here(), co.holdPose), 1.0) : null;
                }
                return DriveCommand.waypoints(co.waypoints, co.holdPose, co.turnHoldIn, co.turnSettleIn, followMotion);
            case HOLD:
                return DriveCommand.hold(co.holdPose);
            case ROBOT:
                return DriveCommand.robot(run.pose, co.cmdForward, co.cmdStrafe, co.cmdTurn);
            default:
                return DriveCommand.hold(run.holdPose);
        }
    }

    /** True if this frame shows tags of the target cell and it does not face down. */
    private boolean targetSeenUp() {
        for (ClusterView v : run.views) {
            if (v.cell.alliance == run.alliance && v.cell.side == target && v.orientation != ClusterView.Orientation.DOWN) {
                return true;
            }
        }
        return false;
    }

    private String gateText(AutoShootController.Outputs co) {
        if (co.state != AutoShootController.State.FEED) {
            return "- (" + co.state + ")";
        }
        if (!controller.gateChecked()) {
            return "- (starting)";
        }
        return co.refusal == AutoShootController.Refusal.NONE ? "open" : String.valueOf(co.refusal);
    }

    /** Once per volley: logs a camera range far from the odometry range at the same spot (camera mount or tag size problem). */
    private void checkCameraRange(AutoShootController.Outputs co) {
        if (rangeChecked || co.state != AutoShootController.State.FEED) {
            return;
        }
        double camera = controller.cameraRangeAtFeed();
        double odometry = controller.odometryRangeAtFeed();
        rangeChecked = !Double.isNaN(camera) && !Double.isNaN(odometry);
        if (rangeChecked && Math.abs(camera - odometry) > CAMERA_RANGE_CHECK_IN) {
            run.cameraRangeNote = String.format(Locale.ROOT, "camera range %.1f in vs odometry range %.1f in at the same spot: check the camera "
                    + "mount (CAMERA_*) and the Limelight tag size", camera, odometry);
            run.event(run.cameraRangeNote);
        }
    }

    /** The controller is done: the hopper ran empty, or every POLLEN is fired. */
    private boolean volleyDone(int shots) {
        if (shots == 0) {
            AutoShootController.Refusal why = controller.lastRefusal();
            run.fail(why == AutoShootController.Refusal.NONE
                    ? "the volley ended with 0 shots although the gate was open: hopper empty, or the shot counter missed the balls"
                    : "the volley ended with 0 shots (last gate refusal: " + why + ")");
        } else {
            run.event("volley done: " + shots + " shot(s)");
        }
        boolean empty = controller.endedEmpty() && shots < run.held;
        int uncounted = run.held - shots;
        if (empty) {
            run.fill.fired(target, uncounted);      // the balls the counter missed are in the HIVE too
        }
        endVolley(shots);
        if (empty) {
            run.event("the hopper ran empty after " + shots + " counted shot(s): the robot holds 0, not " + uncounted
                    + String.format(Locale.ROOT, " (feeder %.2f s, %.2f s since the last counted shot; intake %s)", controller.feederSeconds(),
                    controller.feederSecondsSinceLastShot(), pushing ? "pushing IN" : "off"));
            run.held = 0;
        }
        return true;
    }

    private boolean endVolley(int shots) {
        run.gate.close();
        run.shooterLine = "";
        run.held = Math.max(0, run.held - shots);
        run.anyShotFired |= shots > 0;
        run.collectPollenAboard = false;
        run.carryToVolley = false;
        run.fill.fired(target, shots);
        if (run.tracker.changeCount() == tipsAtStart && shots > 0 && info.tipped != run.fill.full()) {
            run.event("HIVE count: " + run.fill + (info.tipped ? ": the plan tips here but our count is short"
                    : ": our count says it should tip, the plan does not"));
        }
        if (run.tracker.upSide() != run.waitConfirmedSide) {
            run.waitConfirmedSide = null;
        }
        return endHere();
    }
}
