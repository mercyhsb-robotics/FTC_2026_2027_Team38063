package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;

/**
 * INTAKE from a FLOWER with the shovel, the same moves as the TeleOp assist ({@link FlowerCollect}): seat on the spot in front of it,
 * shovel out, drive straight in, wait and jog, wiggle, back straight out until clear, side-to-side wiggle, stow.
 * Skipped if the robot still holds POLLEN (G407: a FLOWER holds 4) or it no longer fits before the clock stops; shortened when late.
 * The shovel is never dragged sideways through the FLOWER: stuck backing out, it keeps backing out and the next step waits.
 */
final class FlowerCollectRunner extends StepRunner {
    private enum Stage { MOVE, SEAT, EXTEND, DRIVE_IN, COLLECT, WIGGLE_OUT, WIGGLE_IN, BACK_OUT, SIDE_WIGGLE, STOW_WAIT }

    /** A wiggle's push in counts as back at the wall within this (in). */
    private static final double WIGGLE_WALL_TOL_IN = 0.25;
    /** Deepest point more than this (in) short of the planned end: the log says probably fewer POLLEN. */
    private static final double SHORT_OF_PLAN_IN = 0.5;

    /** The shovel numbers, the same as the TeleOp collect. */
    private final FlowerAssist.Config c;
    private final AllianceField field;
    /** Null = the collect is skipped. */
    private final FlowerCollectPlan collect;
    /** POLLEN this collect takes, by the plan. */
    private final int take;
    /** Planned time (s) of everything after this collect, with the park margin. */
    private double afterSec;
    /** A late collect that still fits: one wiggle, one jog, no side-to-side wiggle. */
    private boolean shortCollect;
    private Mover move;
    private final FlowerSeat seat = FlowerSeat.seat();
    private Stage stage = Stage.MOVE;
    private double stageSec;
    private int wigglesLeft;
    private Pose2 extendPose;
    private FlowerCollect.Stall stall;
    /** Depth (in) where the straight move under way started. */
    private double startDepthIn;
    /** Depth (in) where the drive in cut the power; NaN once the roll past it is logged. */
    private double driveInEndDepthIn = Double.NaN;
    private double deepestIn = Double.POSITIVE_INFINITY;
    /** When (s) the shovel started out while seating; NaN = not yet. */
    private double earlyOutSec = Double.NaN;
    /** True once the robot backs out early (late, park guard, or not on the spot). */
    private boolean cutShort;
    /** True if it was cut before the drive in: nothing taken, the shovel stows as soon as it is clear. */
    private boolean stowAtOnce;
    private boolean stuckLogged;
    /** The side-to-side move under way: 0 left, 1 right, 2 back to center, 3 done. */
    private int sideMove;

    FlowerCollectRunner(RouteExecutor run, RouteAnalysis.StepInfo info) {
        super(run);
        this.c = cfg.collect;
        this.field = run.plan.field();
        this.collect = fits(info) ? info.collect : null;
        this.take = Math.max(0, Math.min(GameRules.POLLEN_CAPACITY - run.held, info.pollenAfter - info.pollenBefore));
        if (collect != null) {
            // stopped 4 in off also counts: the SEAT slides it onto the spot, and there is no drive in unless it got there
            move = new Mover(run, spot(),
                    new Mover.Arrival(run, Run.FLOWER_LINEUP_TOL_IN, Run.TURN_DONE_DEG, Run.ARRIVE_SPEED_IN_S, Run.ARRIVE_LOOSE_IN));
            show(RouteExecutor.Phase.FLOWER_LINE_UP, "moving to the spot centered in front of " + flower());
        }
    }

    /** True if the collect can run: the full one, the full one on the late plan, or a SHORT one. */
    private boolean fits(RouteAnalysis.StepInfo info) {
        afterSec = LateTimes.toParkAfter(run.plan, run.lateBranch, info.index) + cfg.lateVolleyParkMarginSec;
        if (info.collect == null) {
            run.fail("no FLOWER is near the target point of this step: nothing is collected");
            return false;
        }
        if (run.held > 0) {
            run.fail("the robot still holds " + run.held + " POLLEN: a FLOWER collect needs an empty robot (G407, a FLOWER holds 4), so it is skipped");
            return false;
        }
        if (inTime(info.durationSec)) {
            return true;
        }
        double shortSec = info.durationSec - run.plan.timing().collectShortSavingSec(info.collect);
        if (!inTime(shortSec) && switchesToLatePlan(info)) {
            shortSec = info.durationSec - run.plan.timing().collectShortSavingSec(info.collect);
            if (inTime(info.durationSec)) {
                return true;
            }
        }
        if (inTime(shortSec)) {
            shortCollect = true;
            run.event(String.format(Locale.ROOT, "only %.1f s left: a SHORT FLOWER collect (%.1f s, one wiggle and one jog,"
                    + " no side-to-side wiggle) instead of the full one (%.1f s)", cfg.clockStopSec - run.now, shortSec, info.durationSec));
            return true;
        }
        run.fail(String.format(Locale.ROOT, "only %.1f s left, the FLOWER collect (%.1f s, short %.1f s) and the rest (%.1f s) do not fit:"
                + " the collect is skipped so the robot still parks", cfg.clockStopSec - run.now, info.durationSec, shortSec, afterSec));
        return false;
    }

    /** True if {@code sec} (s) more and the rest of the route fit before the clock stops. */
    private boolean inTime(double sec) {
        return run.now + sec + afterSec <= cfg.clockStopSec;
    }

    /**
     * The full plan no longer fits: after a tip wait with a late branch, follows the late plan if the collect (at least a SHORT one)
     * fits there, so the robot parks holding the POLLEN rather than none.
     */
    private boolean switchesToLatePlan(RouteAnalysis.StepInfo info) {
        RouteAnalysis late = run.lateBranch ? null : run.plan.latePlan();
        RouteAnalysis.StepInfo wait = late == null ? null : run.plan.lateBranchWait();
        if (wait == null || wait.index >= info.index) {
            return false;
        }
        double after = LateTimes.toParkAfter(late, true, info.index) + cfg.lateVolleyParkMarginSec;
        RouteAnalysis.StepInfo li = late.step(info.index);
        if (run.now + (li.durationSec - late.timing().collectShortSavingSec(li.collect)) + after > cfg.clockStopSec) {
            return false;
        }
        run.lateBranch = true;
        run.plan = late;
        afterSec = after;
        run.event(String.format(Locale.ROOT, "%.1f s left: the late branch (the full plan no longer fits): the FLOWER is collected"
                + " and the robot parks holding its POLLEN", cfg.clockStopSec - run.now));
        return true;
    }

    @Override
    void ifCutNow(ParkGuardWatch.Cut cut) {
        if (collect == null || run.shovel.flower < 0) {
            return;                               // the shovel is in: it leaves at once
        }
        // the shovel is out: it backs out until clear first
        double length = collect.backOut.length();
        cut.backOutSec = length > 1e-6
                ? run.plan.timing().collectBackOutSeconds(collect) * Math.min(1.0, Math.max(0.0, c.clearIn - gap()) / length) : 0.0;
        if (!cutShort && (stage == Stage.COLLECT || stage == Stage.WIGGLE_OUT || stage == Stage.WIGGLE_IN)) {
            cut.held += take;
        }
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        if (collect == null) {
            return true;
        }
        if (run.guard.parkNow && !cutShort) {
            if ((stage == Stage.MOVE || stage == Stage.SEAT) && run.shovel.flower < 0) {
                run.event("park guard: the FLOWER collect is cut before the shovel went out");
                return endHere();
            }
            if (stage == Stage.SEAT || stage == Stage.EXTEND) {
                run.event("park guard: the FLOWER collect is cut before the drive in: the shovel stows once clear");
                stowAtOnce = true;
                return cutOut(out, "park guard: backing out until clear, then the shovel stows");
            }
            if (stage == Stage.DRIVE_IN) {
                run.event("park guard: " + flower() + " backs out before the back wall: no POLLEN counted");
                return cutOut(out, "backing straight out slowly with the intake on");
            }
            if (stage == Stage.WIGGLE_OUT || stage == Stage.WIGGLE_IN) {
                return backOutEarly(out);
            }
        }
        switch (stage) {
            case MOVE:
                if (!move.tick(out)) {
                    return false;
                }
                if (move.timedOut) {
                    run.fail("could not reach the FLOWER collect spot in time: the collect is skipped");
                    return endHere();
                }
                next(Stage.SEAT, "seating on the collect spot, slowly");
                return tick(out);
            case SEAT:
                return seat(out);
            case EXTEND:
                // a swing begun in the SEAT counts
                if (run.now - (Double.isNaN(earlyOutSec) ? stageSec : Math.min(stageSec, earlyOutSec)) < c.extendSec) {
                    out.drive = DriveCommand.hold(extendPose);
                    return false;
                }
                startStraight(Stage.DRIVE_IN, "driving straight in slowly with the intake on");
                run.phase = RouteExecutor.Phase.FLOWER_DRIVE_IN;
                return tick(out);
            case DRIVE_IN:
                return driveIn(out);
            case COLLECT:
                return waitAtTheWall(out);
            case WIGGLE_OUT:
                if (depth() - startDepthIn >= c.wiggleIn || stall.stalled(run.now, depth(), 1.0)) {
                    startStraight(Stage.WIGGLE_IN, "wiggling: pushing in again with the intake on");
                    return tick(out);
                }
                return straight(out, -c.drivePower);
            case WIGGLE_IN:
                return wiggleIn(out);
            case SIDE_WIGGLE:
                return sideWiggle(out);
            case STOW_WAIT:
                if (run.now - stageSec < c.extendSec) {
                    out.drive = DriveCommand.hold(run.holdPose);
                    return false;
                }
                return clearOfFlower(out);
            default:
                return backOut(out);
        }
    }

    /** SEAT: slides slowly onto the spot; the shovel starts out as soon as its swing stays clear of the plate. */
    private boolean seat(RouteExecutor.Outputs out) {
        double[] a = seat.power(run.now, run.pose, spot(), Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN);
        double offIn = run.pose.distanceTo(spot());
        boolean square = Angles.distance(run.pose.heading, spot().heading) <= Math.toRadians(Run.TURN_DONE_DEG);
        if (Double.isNaN(earlyOutSec) && offIn <= FlowerCollect.earlyOutIn(c.standoffIn, c.frontExtentIn) && square) {
            earlyOutSec = run.now;
            run.shovel.putOut(collect.flower);
        }
        if (!seat.seated() && run.now - stageSec < Run.FLOWER_SEAT_MAX_SEC) {
            out.drive = DriveCommand.robot(run.pose, a[0], a[1], a[2]);
            return false;
        }
        if (offIn > Run.FLOWER_LINEUP_TOL_IN || !square) {
            boolean shovelStarted = !Double.isNaN(earlyOutSec);
            run.fail(String.format(Locale.ROOT, "not on the FLOWER collect spot after seating (%.1f in off): the collect is skipped%s",
                    offIn, shovelStarted ? ", the robot backs straight out until clear, then the shovel stows" : ""));
            if (!shovelStarted) {
                return endHere();
            }
            stowAtOnce = true;
            return cutOut(out, "not on the spot: backing out until clear, then the shovel stows");
        }
        extendPose = run.here();
        run.shovel.putOut(collect.flower);
        next(Stage.EXTEND, "putting the shovel out, standing still");
        run.phase = RouteExecutor.Phase.FLOWER_EXTEND;
        return tick(out);
    }

    /** DRIVE_IN: ends at the longest drive in or the planned end (the power is cut early: the robot rolls on), or stopped at the wall. */
    private boolean driveIn(RouteExecutor.Outputs out) {
        double depth = depth();
        boolean distance = startDepthIn - depth >= c.driveInMaxIn - c.rollIn;
        boolean planned = gap() <= c.standoffIn - c.driveInMaxIn + c.rollIn;
        boolean stalled = !distance && !planned && stall.stalled(run.now, depth, -1.0);
        if (!distance && !planned && !stalled) {
            return straight(out, c.driveInPower);
        }
        driveInEndDepthIn = depth;
        run.event(String.format(Locale.ROOT, "%s: drive in ended by %s at depth %.2f in (%.2f in driven,"
                + " planned end %.2f in, roll allowance %.2f in)", flower(),
                stalled ? "a STALL" : planned ? "the PLANNED END" : "the DISTANCE LIMIT", depth, startDepthIn - depth, plannedEndDepth(), c.rollIn));
        next(Stage.COLLECT, "waiting at the back wall with the intake on");
        run.phase = RouteExecutor.Phase.FLOWER_COLLECT;
        return tick(out);
    }

    /** COLLECT: stands at the back wall, intake on, and jogs the shovel up and down to shake the POLLEN loose. */
    private boolean waitAtTheWall(RouteExecutor.Outputs out) {
        if (timeShort(0.0)) {
            return backOutEarly(out);
        }
        int jogs = shortCollect ? Math.min(1, c.jogCount) : c.jogCount;
        if (run.now - stageSec < Math.max(c.collectSec, FlowerCollect.jogSec(jogs, c.jogHalfSec))) {
            out.drive = DriveCommand.stop(run.pose);
            out.intakeOn = true;
            run.shovel.lift = FlowerCollect.jogLifted(run.now - stageSec, jogs, c.jogHalfSec);
            return false;
        }
        if (!Double.isNaN(driveInEndDepthIn)) {
            double atIn = depth();
            run.event(String.format(Locale.ROOT, "%s: rolled %.2f in past the drive-in stop (now %.2f in, deepest %.2f in)",
                    flower(), driveInEndDepthIn - atIn, atIn, deepestIn));
            driveInEndDepthIn = Double.NaN;
        }
        if (c.wiggleIn <= 0.0) {
            return collected(out);
        }
        if (timeShort(run.plan.timing().collectWiggleSeconds(collect, false))) {
            return backOutEarly(out);
        }
        wigglesLeft = shortCollect ? 0 : Math.max(1, c.wiggleCount) - 1;
        startStraight(Stage.WIGGLE_OUT, "wiggling: backing up a little with the intake on");
        return tick(out);
    }

    private boolean wiggleIn(RouteExecutor.Outputs out) {
        if (depth() > startDepthIn) {
            restartStall();                       // still coasting out: measure from the farthest point
        }
        if (depth() > plannedEndDepth() + c.rollIn + WIGGLE_WALL_TOL_IN && !stall.stalled(run.now, depth(), -1.0)) {
            return straight(out, c.drivePower);
        }
        if (wigglesLeft == 0) {
            return collected(out);
        }
        if (timeShort(run.plan.timing().collectWiggleSeconds(collect, false))) {
            return backOutEarly(out);
        }
        wigglesLeft--;
        startStraight(Stage.WIGGLE_OUT, "wiggling again: backing up a little with the intake on");
        return tick(out);
    }

    private boolean backOut(RouteExecutor.Outputs out) {
        if (gap() >= c.clearIn) {
            if (!cutShort && !run.guard.parkNow && !shortCollect && sideMove == 0 && c.sideWiggleIn > 0.0
                    && inTime(run.plan.timing().collectSideWiggleSeconds(collect))) {
                next(Stage.SIDE_WIGGLE, String.format(Locale.ROOT, "side-to-side wiggle %.1f in, shovel out and intake on", c.sideWiggleIn));
                run.phase = RouteExecutor.Phase.FLOWER_SIDE_WIGGLE;
                return tick(out);
            }
            return clearOfFlower(out);
        }
        if (depth() < startDepthIn) {
            restartStall();                       // still rolling in: measure from the deepest point
        }
        if (stall.stalled(run.now, depth(), 1.0) && !stuckLogged) {
            stuckLogged = true;
            run.fail("stuck backing out of " + flower() + ": it keeps backing out, the next step waits until it is clear");
        }
        return straight(out, -c.drivePower);
    }

    /** SIDE_WIGGLE: strafes left of the line, right of it and back to center, shovel out, intake on. */
    private boolean sideWiggle(RouteExecutor.Outputs out) {
        boolean parkNow = run.guard.parkNow;
        if (!parkNow && (Math.abs(FlowerCollect.leftOfLineIn(field, collect.flower, run.pose, sideLineIn())) <= FlowerCollect.SIDE_DONE_IN
                || run.now - stageSec >= FlowerCollect.SIDE_MOVE_TIMEOUT_SEC)) {
            sideMove++;
            stageSec = run.now;
        }
        if (parkNow || sideMove > 2 || run.shovel.stowedEarly) {
            if (gap() >= c.clearIn) {
                return clearOfFlower(out);
            }
            sideMove = 3;                         // pushed back in: back out first
            startStraight(Stage.BACK_OUT, "back under the clearance after the side-to-side wiggle: backing out until clear, then the shovel stows");
            run.phase = RouteExecutor.Phase.FLOWER_BACK_OUT;
            return tick(out);
        }
        double[] p = FlowerCollect.sidePower(field, collect.flower, run.pose, sideLineIn(), c.drivePower, c.headingKpPerDeg);
        out.drive = DriveCommand.robot(run.pose, p[0], p[1], p[2]);
        out.intakeOn = true;
        return false;
    }

    /** Clear of the FLOWER: the next step starts now, or first the shovel swings in standing still if the plan says so. */
    private boolean clearOfFlower(RouteExecutor.Outputs out) {
        run.shovel.flower = -1;
        run.holdPose = run.here();
        FlowerCollectPlan planned = run.plan.step(run.index).collect;    // the late plan may have taken over
        boolean stowFirst = (planned != null ? planned : collect).stowFirst;
        if (stowFirst && stage != Stage.STOW_WAIT) {
            run.shovel.downUntilSec = run.now;
            next(Stage.STOW_WAIT, "the shovel swings in standing still: on the next step's way it would reach a wall, the HIVE or a FLOWER");
            return tick(out);
        }
        run.shovel.downUntilSec = run.now + (stowAtOnce || stowFirst || run.shovel.stowedEarly ? 0.0 : cfg.shovelStowDelaySec);
        return true;
    }

    /** True in the side-to-side wiggle while clear of the plate: the wall guard watches the shovel. */
    boolean clearAndWiggling() {
        return stage == Stage.SIDE_WIGGLE && gap() >= c.clearIn;
    }

    /** The POLLEN are in (assumed; an empty hopper corrects the count later): counts them and backs out. */
    private boolean collected(RouteExecutor.Outputs out) {
        run.held += take;
        run.collectPollenAboard |= take > 0;
        if (take > 0 && cfg.intakeCarryToVolley && run.volleyAhead()) {
            run.carryToVolley = true;
            run.event("intake stays on to the volley (Shooter.AUTO_INTAKE_CARRY_TO_VOLLEY)");
        }
        double shortIn = deepestIn - plannedEndDepth();
        run.event(String.format(Locale.ROOT, "collected %d POLLEN from %s (assumed): holds %d; deepest %.1f in, %s", take, flower(), run.held,
                deepestIn, shortIn > SHORT_OF_PLAN_IN
                        ? String.format(Locale.ROOT, "%.1f in SHORT of the planned end: probably fewer POLLEN", shortIn) : "reached the planned end"));
        startStraight(Stage.BACK_OUT, "backing straight out slowly with the intake on");
        run.phase = RouteExecutor.Phase.FLOWER_BACK_OUT;
        return tick(out);
    }

    /** Backs out at once, nothing counted. */
    private boolean cutOut(RouteExecutor.Outputs out, String what) {
        cutShort = true;
        startStraight(Stage.BACK_OUT, what);
        run.phase = RouteExecutor.Phase.FLOWER_BACK_OUT;
        return tick(out);
    }

    /** Backs out at once; the POLLEN collected so far count. */
    private boolean backOutEarly(RouteExecutor.Outputs out) {
        cutShort = true;
        run.event(String.format(Locale.ROOT, "%.1f s left: %s backs out now (no more wait or wiggles) so the robot still parks",
                cfg.clockStopSec - run.now, flower()));
        return collected(out);
    }

    /** True if {@code moreSec} (s) more, the back-out and the rest of the route no longer fit before the clock stops. */
    private boolean timeShort(double moreSec) {
        return !cutShort && (run.guard.parkNow || run.now + moreSec + run.plan.timing().collectBackOutSeconds(collect) + afterSec > cfg.clockStopSec);
    }

    private void next(Stage nextStage, String what) {
        stage = nextStage;
        stageSec = run.now;
        run.doing = what;
        run.event(String.format(Locale.ROOT, "%s: %s (depth %.1f in, %.1f in to the robot's left of center)", flower(), what, depth(),
                -field.flowerLateral(collect.flower, new Point2(run.pose.x, run.pose.y))));
    }

    /** Starts a straight move in or out. From a stop against the FLOWER it takes longer before it counts as stuck. */
    private void startStraight(Stage nextStage, String what) {
        next(nextStage, what);
        stall = new FlowerCollect.Stall(c.progressIn, nextStage == Stage.DRIVE_IN ? c.stallSec : c.wiggleStallSec);
        restartStall();
    }

    private void restartStall() {
        startDepthIn = depth();
        stall.start(startDepthIn, run.now);
    }

    /** Straight in (+) or out (-) at {@code forward} power, kept centered and square, intake on. Always false: not over yet. */
    private boolean straight(RouteExecutor.Outputs out, double forward) {
        double[] p = FlowerCollect.straightPower(field, collect.flower, run.pose, forward, c.centerKpPerIn, c.headingKpPerDeg, rightTrimIn(),
                c.centerMinPower);
        out.drive = DriveCommand.robot(run.pose, p[0], p[1], p[2]);
        out.intakeOn = true;
        return false;
    }

    private String flower() {
        return "FLOWER " + (collect.flower + 1);
    }

    /** Sideways trim (in, + = the robot's right) against odometry drift; RED has FLOWERs 0 and 1, BLUE 2 and 3. */
    private double rightTrimIn() {
        return collect.flower % 2 == 0 ? Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN : Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN;
    }

    /** SIDE_WIGGLE: the line (in, + = the robot's right of the FLOWER's center) of the move under way. */
    private double sideLineIn() {
        return rightTrimIn() + (sideMove == 0 ? -c.sideWiggleIn : sideMove == 1 ? c.sideWiggleIn : 0.0);
    }

    /** The collect spot moved sideways by the trim. */
    private Pose2 spot() {
        return FlowerCollect.onLine(field, collect.flower, collect.spot, rightTrimIn());
    }

    /** From the robot's front to the FLOWER's plate (in). */
    private double gap() {
        return FlowerCollect.gapIn(field, collect.flower, run.pose, c.frontExtentIn, c.plateEdgeFromWallIn);
    }

    /** Robot center out from the FLOWER's wall (in); also keeps the deepest point. */
    private double depth() {
        double d = FlowerCollect.depthIn(field, collect.flower, run.pose);
        deepestIn = Math.min(deepestIn, d);
        return d;
    }

    private double plannedEndDepth() {
        return FlowerCollect.plannedEndDepthIn(c.frontExtentIn, c.plateEdgeFromWallIn, c.standoffIn, c.driveInMaxIn);
    }
}
