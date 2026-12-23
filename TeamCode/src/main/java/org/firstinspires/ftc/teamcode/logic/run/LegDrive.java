package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/** Follows one {@link DrivePath}: a turn on the spot if the leg needs one, then the leg. */
final class LegDrive {
    /** A first leg shorter than this (in) only settles the robot off the start (M^2). */
    private static final double SETTLE_LEG_MAX_IN = 6.0;
    /** A settle leg has arrived only within this share (0-1) of its length, or it would count as arrived before it moves. */
    private static final double SETTLE_LEG_TOL_SHARE = 0.25;

    private final RouteExecutor run;
    private final Step.Drive step;
    private final double speedFraction;
    private final double posTolIn;
    private final double looseIn;
    /** Give-up time of the leg (s); NaN = from its length. */
    private final double fixedTimeoutSec;
    /** Stopped near the end this long (s) also ends the leg (it pushes on a wall); NaN = off. */
    private final double stallSec;
    /** Such a stop counts only this close (in) to the end of the leg. */
    private final double stallWithinIn;
    private final SteadyTimer stalled = new SteadyTimer();
    /** The planned turn of a LINEAR leg (rad), so the robot turns the same way as the plan; NaN = the short way. */
    private final double plannedTurnRad;
    private Mover.Arrival arrival;
    private DriveCommand command;
    private Pose2 turnHold;
    private double turnStartSec;
    private double legStartSec;
    private double legTimeoutSec;
    /** The leg; null while the first turn still runs. */
    DrivePath leg;
    boolean turning;
    boolean timedOut;
    boolean turnTimedOut;
    /** True if the leg ends with a gentle stop: it never flows into the next leg. */
    boolean gentleStop;

    /** A DRIVE step, from the measured pose. */
    LegDrive(RouteExecutor run, Step.Drive step) {
        this.run = run;
        this.step = step;
        this.speedFraction = step.speedFraction();
        this.posTolIn = Run.ARRIVE_POS_TOL_IN;
        this.looseIn = Run.ARRIVE_LOOSE_IN;
        this.fixedTimeoutSec = Double.NaN;
        this.stallSec = Double.NaN;
        this.stallWithinIn = Run.ARRIVE_LOOSE_IN;
        DrivePath planned = run.plan.step(run.index).path;
        this.plannedTurnRad = planned != null ? planned.linearTurnRadians() : Double.NaN;
        DrivePath first = DrivePath.of(run.here(), step, plannedTurnRad);
        if (Math.abs(first.preTurnSignedRadians()) > Math.toRadians(Run.PRE_TURN_MIN_DEG)) {
            turning = true;
            turnHold = new Pose2(run.pose.x, run.pose.y, first.headingAt(0.0));
            turnStartSec = run.now;
        } else {
            startLeg(first);
        }
    }

    /** A ready-made path at a fraction of the cruise speed. */
    LegDrive(RouteExecutor run, DrivePath path, double speedFraction) {
        this(run, path, speedFraction, Run.ARRIVE_POS_TOL_IN, Run.ARRIVE_LOOSE_IN, Double.NaN, Double.NaN, Run.ARRIVE_LOOSE_IN);
    }

    /** A GARDEN move that ends only this close (in), stopped on the wall, or after {@code timeoutSec} (s; NaN = from the length). */
    static LegDrive toWall(RouteExecutor run, DrivePath path, double speedFraction, double tolIn, double timeoutSec) {
        return new LegDrive(run, path, speedFraction, tolIn, tolIn, timeoutSec, Auto.GARDEN_WALL_STALL_SEC, Run.ARRIVE_LOOSE_IN);
    }

    /** A move that aims past the wall and ends only when the robot is stopped, or after {@code timeoutSec} (s). */
    static LegDrive pushToWall(RouteExecutor run, DrivePath path, double speedFraction, double timeoutSec) {
        return new LegDrive(run, path, speedFraction, -1.0, -1.0, timeoutSec, Auto.GARDEN_WALL_STALL_SEC, Double.POSITIVE_INFINITY);
    }

    private LegDrive(RouteExecutor run, DrivePath path, double speedFraction, double posTolIn, double looseIn, double timeoutSec, double stallSec,
                     double stallWithinIn) {
        this.run = run;
        this.step = null;
        this.speedFraction = speedFraction;
        this.posTolIn = posTolIn;
        this.looseIn = looseIn;
        this.fixedTimeoutSec = timeoutSec;
        this.stallSec = stallSec;
        this.stallWithinIn = stallWithinIn;
        this.plannedTurnRad = Double.NaN;
        startLeg(path);
    }

    private void startLeg(DrivePath path) {
        leg = path;
        LegMotion m = run.motion(path, speedFraction);
        gentleStop = m != null && m.gentleStop;
        command = DriveCommand.leg(path, speedFraction, m);
        boolean settle = step != null && run.index > 0 && run.plan.step(run.index - 1).step instanceof Step.Start
                && path.length() > 1e-6 && path.length() < SETTLE_LEG_MAX_IN;
        double settleTol = Math.min(posTolIn, SETTLE_LEG_TOL_SHARE * path.length());
        arrival = new Mover.Arrival(run, settle ? settleTol : posTolIn, Double.POSITIVE_INFINITY, Run.ARRIVE_SPEED_IN_S,
                settle ? settleTol : looseIn);
        arrival.slowDownFor(m);
        legStartSec = run.now;
        double turnSec = Math.toDegrees(path.totalTurnRadians()) > Run.TURN_DONE_DEG ? Run.TURN_TIMEOUT_SEC : 0.0;
        legTimeoutSec = !Double.isNaN(fixedTimeoutSec) ? fixedTimeoutSec
                : path.length() / (Run.MOVE_TIMEOUT_SPEED_IN_S * speedFraction) + run.cfg.moveTimeoutExtraSec + turnSec;
    }

    /** True once the robot stands still near the end after it has driven at least 1 in (or a quarter of a short leg). */
    private boolean stalled() {
        if (Double.isNaN(stallSec)) {
            return false;
        }
        double left = run.pose.distanceTo(leg.end());
        boolean moved = leg.length() - left >= Math.min(1.0, leg.length() / 4);
        return stalled.held(moved && left <= stallWithinIn && run.cur.speedInS <= run.cfg.gardenWallStallSpeedInS, run.now, stallSec);
    }

    /** True when the leg is over (arrived, stopped on the wall, or {@link #timedOut}). */
    boolean tick(RouteExecutor.Outputs out) {
        if (turning) {
            out.drive = DriveCommand.hold(turnHold);
            boolean there = Angles.distance(run.pose.heading, turnHold.heading) <= Math.toRadians(Run.TURN_DONE_DEG);
            if (!there && run.now - turnStartSec <= Run.TURN_TIMEOUT_SEC) {
                return false;
            }
            turnTimedOut = !there;
            turning = false;
            startLeg(DrivePath.of(run.here(), step, plannedTurnRad));      // from where the turn ended
        }
        out.drive = command;
        if (arrival.arrived(leg.end()) || stalled()) {
            return true;
        }
        timedOut = run.now - legStartSec > legTimeoutSec;
        return timedOut;
    }
}
