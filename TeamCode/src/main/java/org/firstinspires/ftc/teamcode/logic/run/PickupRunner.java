package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * INTAKE from the GARDEN or the floor ({@link StraightPickup}): line up, drive straight in slowly with the intake on, back straight out.
 * Floor: stands for the dwell before the back-out. GARDEN: first slides sideways onto the side wall (the seat, which also resets the
 * odometry), then waits at the wall and wiggles out and in Auto.GARDEN_WIGGLE_COUNT times.
 * The robot never moves sideways into the POLLEN.
 */
final class PickupRunner extends StepRunner {
    private enum Stage { LINE_UP, SEAT, DRIVE_IN, WIGGLE, WALL_WAIT, DWELL, BACK_OUT }

    /** A wiggle leg gives up after this many times its planned time. */
    private static final double WIGGLE_LEG_TIMEOUT_FACTOR = 2.0;
    /** A GARDEN drive in has reached the wall within this (in) of the pick-up pose. */
    private static final double WALL_TOL_IN = 0.5;
    /** A drive in that pushes onto the wall gives up this long (s) after its planned time. */
    private static final double PUSH_TIMEOUT_EXTRA_SEC = 1.0;
    /** Center to center of two POLLEN of the GARDEN row (in). */
    private static final double GARDEN_POLLEN_PITCH_IN = FieldGeometry.RED_GARDEN_POLLEN_X_IN[1] - FieldGeometry.RED_GARDEN_POLLEN_X_IN[0];
    /** The GARDEN row, from the first POLLEN's outer edge to the last's (in). */
    private static final double GARDEN_ROW_SPAN_IN = FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]
            - FieldGeometry.RED_GARDEN_POLLEN_X_IN[0] + FieldGeometry.POLLEN_DIAMETER_IN;
    /** Most (in) the robot may stand beside the line and still drive in, on a parallel line. */
    private static final double DRIVE_IN_TOL_IN = Math.max(Run.INTAKE_LINEUP_TOL_IN, Run.ARRIVE_POS_TOL_IN);

    private final Step.Intake step;
    private final StraightPickup pickup;
    /** Fraction of the cruise speed in and out. */
    private final double speed;
    /** The line driven in on: the pick-up's own, or a parallel one through where the robot stopped. */
    private StraightPickup line;
    private final int take;
    /** Most seconds the intake may run (G407); infinity = the robot has room for all of them. */
    private final double intakeLimitSec;
    /** When the G407 clock started (s); NaN = no POLLEN can have come in yet. */
    private double intakeOnSec;
    /** GARDEN SWEEP with room for fewer than 4: the last POLLEN that fits is in, the intake stays off. */
    private boolean sweepFull;
    private Stage stage = Stage.LINE_UP;
    private Mover lineUp;
    /** The drive in, wiggle or back-out under way. */
    private LegDrive leg;
    private double seatStartSec;
    private final SteadyTimer seatStopped = new SteadyTimer();
    private Pose2 seatHold;
    private FlowerSeat seatPower;
    /** After the seat every move aims this far (in) into the side wall, so the bumper stays on it. */
    private double pressIn;
    private double wallPauseUntilSec;
    private boolean backUpAfterPause;
    private double dwellStartSec;
    /** When the wiggle started (s; NaN = not yet), and its planned time (s): it stops when that is up. */
    private double wiggleStartSec = Double.NaN;
    private double wiggleBudgetSec;
    private double wiggleLegTimeoutSec;
    private int wigglesDone;
    private boolean wiggleBacked;
    /** The planned back-out from the pick-up pose (s); NaN = not worked out yet. */
    private double backOutLegSec = Double.NaN;
    /** True if there is no time for the pick-up (its problem line is already given). */
    private boolean skippedLate;

    PickupRunner(RouteExecutor run, Step.Intake step, RouteAnalysis.StepInfo info) {
        super(run);
        this.step = step;
        int room = Math.max(0, GameRules.POLLEN_CAPACITY - run.held);
        boolean garden = step.source() == IntakeSource.GARDEN;
        double after = LateTimes.toParkAfter(run.plan, run.lateBranch, info.index) + cfg.lateVolleyParkMarginSec;
        if (garden && room > 0 && run.now + info.durationSec + after > cfg.clockStopSec) {
            run.fail(String.format(Locale.ROOT, "only %.1f s left, the GARDEN pick-up (%.1f s) and the rest (%.1f s) do not fit:"
                    + " the pick-up is skipped so the robot still parks", cfg.clockStopSec - run.now, info.durationSec, after));
            room = 0;
            skippedLate = true;
        }
        int offered = garden ? Math.min(step.expectedCount(), Auto.GARDEN_REACHABLE_POLLEN) : step.expectedCount();
        this.take = Math.min(offered, room);
        this.pickup = StraightPickup.of(step);
        this.speed = pickup.sweep ? Auto.GARDEN_SIDE_SPEED_FRACTION : cfg.intakeSpeedFraction;
        // G407: with room for all of them only the pick-up ends the intake. Else it stops once the last one that fits can be in:
        // a GARDEN's 4 come in over half the drive in, a floor's over the dwell. (A GARDEN SWEEP goes by position, see intakeTimeUp.)
        double fillSec = garden && !pickup.dwells
                ? 0.5 * run.plan.timing().legTravelSeconds(pickup.approach, speed, run.held > 0) : step.dwellSec();
        this.intakeLimitSec = garden && take >= Auto.GARDEN_REACHABLE_POLLEN ? Double.POSITIVE_INFINITY
                : fillSec * take / (garden ? Auto.GARDEN_REACHABLE_POLLEN : step.expectedCount());
        if (take <= 0) {
            show(RouteExecutor.Phase.INTAKING, skippedLate ? "no time for the pick-up: nothing is taken" : "no room for more POLLEN: nothing is taken");
        } else if (onLine()) {
            seatOrDriveIn(pickup.startingAt(run.pose));
        } else {
            lineUp = new Mover(run, pickup.lineUp,
                    new Mover.Arrival(run, Run.INTAKE_LINEUP_TOL_IN, Run.TURN_DONE_DEG, Run.ARRIVE_SPEED_IN_S, DRIVE_IN_TOL_IN));
            show(RouteExecutor.Phase.INTAKE_LINE_UP, "lining up in front of the " + step.source() + " POLLEN");
        }
    }

    private boolean onLine() {
        return pickup.onLine(run.pose, Run.INTAKE_LINEUP_TOL_IN, Math.toRadians(Run.TURN_DONE_DEG));
    }

    /** True if the robot is close enough to the line, and square enough, to drive in from where it stands. */
    private boolean nearLine() {
        double along = pickup.alongIn(run.pose);
        return pickup.offLineIn(run.pose) <= DRIVE_IN_TOL_IN && along >= -Run.ARRIVE_LOOSE_IN
                && along <= pickup.standoffIn + Run.INTAKE_LINEUP_TOL_IN
                && Angles.distance(run.pose.heading, pickup.pickUp.heading) <= Math.toRadians(Run.TURN_DONE_DEG);
    }

    /** A GARDEN by a side wall seats on that wall first; any other pick-up drives in along {@code from}. */
    private void seatOrDriveIn(StraightPickup from) {
        if (pickup.seats() && cfg.gardenSeatTimeoutSec > 0.0) {
            seatStartSec = run.now;
            seatHold = new Pose2(run.pose.x, run.pose.y, pickup.pickUp.heading);
            seatPower = FlowerSeat.seat();
            stage = Stage.SEAT;
            show(RouteExecutor.Phase.INTAKE_SEAT, "GARDEN: sliding sideways onto the side wall");
        } else {
            startDriveIn(from);
        }
    }

    private void startDriveIn(StraightPickup from) {
        line = from;
        DrivePath in = pressIn > 0.0 ? DrivePath.straight(pressed(line.approach.start()), pressed(line.pickUp)) : line.approach;
        leg = line.dwells ? new LegDrive(run, in, speed) : driveToWall(in, Double.NaN);
        intakeOnSec = line.dwells ? run.now : Double.NaN;
        stage = Stage.DRIVE_IN;
        show(RouteExecutor.Phase.INTAKE_APPROACH, "driving straight in slowly with the intake on");
    }

    /** GARDEN: the drive in to the wall. A SWEEP aims past it and ends stopped on it: its odometry x can be off by inches. */
    private LegDrive driveToWall(DrivePath in, double timeoutSec) {
        if (!pushes()) {
            return LegDrive.toWall(run, in, speed, WALL_TOL_IN, timeoutSec);
        }
        DrivePath past = DrivePath.straight(in.start(), StraightPickup.pointBehind(in.end(), -Auto.GARDEN_SWEEP_PUSH_IN));
        return LegDrive.pushToWall(run, past, speed, run.plan.timing().legSeconds(past, speed) + PUSH_TIMEOUT_EXTRA_SEC);
    }

    private boolean pushes() {
        return pickup.sweep && Auto.GARDEN_SWEEP_PUSH_IN > 0.0;
    }

    /** After the seat: {@code p} put on the line in and {@link #pressIn} into the side wall. */
    private Pose2 pressed(Pose2 p) {
        return pressIn > 0.0 ? line.towardSeatWall(line.pointOnLine(p), pressIn) : p;
    }

    /** SEAT: the slide onto the side wall, until the robot stops against it or the time is up. */
    private boolean seat(RouteExecutor.Outputs out) {
        double[] hold = seatPower.power(run.now, run.pose, seatHold, WALL_TOL_IN);
        out.drive = DriveCommand.robot(run.here(), hold[0], pickup.seatStrafeSign() * Auto.GARDEN_SEAT_STRAFE_POWER, hold[2]);
        double sec = run.now - seatStartSec;
        // it starts from rest, so a stop does not count at first; with no speed reading (NaN) it times out
        boolean stopped = seatStopped.held(sec >= Auto.GARDEN_SEAT_SPINUP_SEC && run.cur.speedInS <= cfg.gardenWallStallSpeedInS,
                run.now, Auto.GARDEN_WALL_STALL_SEC);
        if (!stopped && sec < cfg.gardenSeatTimeoutSec) {
            return false;
        }
        if (stopped) {
            resetOnTheWall(out);
        } else {
            run.event(String.format(Locale.ROOT, "GARDEN: not stopped against the side wall after %.1f s: the odometry is kept,"
                    + " it drives in from here", cfg.gardenSeatTimeoutSec));
        }
        pressIn = Auto.GARDEN_SIDE_PRESS_IN;
        startDriveIn(pickup.alongside(run.pose));
        return tick(out);
    }

    /** The bumper is on the wall: sets that odometry axis (x at a side wall, y at the end wall) to it, unless it is too far off. */
    private void resetOnTheWall(RouteExecutor.Outputs out) {
        resetOnTheWall(out, pickup.onSeatWall(run.pose), pickup.seatsOnEndWall(), "side wall", cfg.gardenSeatMaxCorrectionIn);
    }

    private void resetOnTheWall(RouteExecutor.Outputs out, Pose2 wall, boolean endWall, String name, double maxIn) {
        double correction = endWall ? wall.y - run.pose.y : wall.x - run.pose.x;
        boolean notReady = out.setPose != null || run.odometry.faultedNow();
        boolean tooFar = Math.abs(correction) > maxIn;
        run.resets.noteWall(notReady ? "skipped-not-ready" : tooFar ? "skipped-too-far" : "wall", Math.abs(correction), wall);
        if (notReady) {
            run.event("GARDEN: against the " + name + ", but the odometry is not READY: the odometry is kept");
        } else if (tooFar) {
            run.event(String.format(Locale.ROOT, "GARDEN: against the %s, but the odometry puts the robot %.1f in off it:"
                    + " too far (more than %.1f in), the odometry is kept", name, Math.abs(correction), maxIn));
        } else {
            run.event(String.format(Locale.ROOT, "GARDEN: against the %s: odometry %s reset by %+.1f in (%s %.1f)", name, endWall ? "y" : "x",
                    correction, endWall ? "y" : "x", endWall ? wall.y : wall.x));
            run.resets.apply(out, wall);
        }
    }

    /** SWEEP, the last drive in stopped on the wall ahead: sets the odometry there too. Only the last: a POLLEN may jam in the first. */
    private void resetOnTheFrontWall(RouteExecutor.Outputs out) {
        if (pushes() && !leg.timedOut && wigglesDone >= line.wiggles) {
            resetOnTheWall(out, pickup.onFrontWall(run.pose), !pickup.seatsOnEndWall(), "wall ahead", Auto.GARDEN_SWEEP_RESET_MAX_IN);
        }
    }

    /** True once the intake must stop (G407). A GARDEN SWEEP goes by how many POLLEN the wedge tips have passed, not by time. */
    private boolean intakeTimeUp() {
        if (pickup.sweep && !Double.isInfinite(intakeLimitSec)) {
            sweepFull |= sweptIn() >= (take - 1) * GARDEN_POLLEN_PITCH_IN + FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
            return sweepFull;
        }
        return !Double.isNaN(intakeOnSec) && run.now - intakeOnSec >= intakeLimitSec;
    }

    /** GARDEN: how far (in) the wedge tips are past the first edge of the POLLEN row (negative = not there yet). */
    private double sweptIn() {
        Point2 row = step.target();
        double along = pickup.sweep ? GARDEN_ROW_SPAN_IN / 2.0 - FieldGeometry.POLLEN_DIAMETER_IN / 2.0 : 0.0;
        return BioBuzzConstants.Robot.FRONT_EXTENT_IN + FieldGeometry.POLLEN_DIAMETER_IN / 2.0 + along - run.pose.forwardOf(row.x, row.y);
    }

    @Override
    void ifCutNow(ParkGuardWatch.Cut cut) {
        if (take <= 0 || stage == Stage.LINE_UP || stage == Stage.SEAT) {
            return;                                       // it leaves at once
        }
        TimingModel t = run.plan.timing();
        int adds = stage == Stage.BACK_OUT ? 0 : take;    // in at the POLLEN: they count as it backs out
        if (stage == Stage.DRIVE_IN) {
            double in = run.pose.distanceTo(line.pickUp) > 1e-6
                    ? t.legTravelSeconds(DrivePath.straight(run.here(), line.pickUp), speed, run.held > 0) : 0.0;
            if (Double.isNaN(backOutLegSec)) {
                backOutLegSec = t.legSeconds(DrivePath.straight(line.pickUp, line.lineUp), speed, true);
            }
            cut.backOutSec = in + backOutLegSec;
        } else {
            cut.backOutSec = run.pose.distanceTo(line.lineUp) > 1e-6
                    ? t.legSeconds(DrivePath.straight(run.here(), line.lineUp), speed, run.held + adds > 0) : 0.0;
        }
        cut.held += adds;
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        if (take <= 0) {
            if (!skippedLate) {
                run.fail("the robot already holds " + run.held + " POLLEN: nothing is taken (G407, at most " + GameRules.POLLEN_CAPACITY + ")");
            }
            return true;
        }
        if (run.guard.parkNow && (stage == Stage.LINE_UP || stage == Stage.SEAT)) {
            run.event("park guard: the pick-up is cut before the drive in");
            return endHere();
        }
        if (run.guard.parkNow && (stage == Stage.DWELL || stage == Stage.WIGGLE || stage == Stage.WALL_WAIT)) {
            run.event("park guard: the pick-up backs out now");
            return backOut(out);
        }
        switch (stage) {
            case LINE_UP:
                if (!lineUp.tick(out)) {
                    return false;
                }
                if (!onLine() && !nearLine()) {
                    // from farther beside the line it would knock the POLLEN away
                    run.fail("could not line up in front of the " + step.source() + " POLLEN in time: the pick-up is skipped, so the POLLEN are not knocked away");
                    return endHere();
                }
                // a GARDEN goes back onto the planned line: 1-1.5 in beside it a wedge would pin the corner POLLEN on the wall
                seatOrDriveIn(onLine() || step.source() == IntakeSource.GARDEN ? pickup.startingAt(run.pose) : pickup.alongside(run.pose));
                return tick(out);
            case SEAT:
                return seat(out);
            case DRIVE_IN:
                return driveIn(out);
            case WALL_WAIT:
                out.drive = DriveCommand.hold(run.holdPose);
                out.intakeOn = !intakeTimeUp();
                if (run.now < wallPauseUntilSec) {
                    return false;
                }
                if (!backUpAfterPause) {
                    return backOut(out);
                }
                startWiggle();
                return tick(out);
            case WIGGLE:
                return wiggle(out);
            case DWELL:
                show(RouteExecutor.Phase.INTAKING, String.format(Locale.ROOT, "taking POLLEN from the %s (%d to take)", step.source(), take));
                out.drive = DriveCommand.hold(run.holdPose);
                if (run.now - dwellStartSec >= step.dwellSec() || intakeTimeUp()) {
                    return backOut(out);
                }
                out.intakeOn = true;
                return false;
            default:
                return leg.tick(out) && endAt(line.lineUp, leg.timedOut,
                        "the straight back-out from the " + step.source() + " did not arrive in time");
        }
    }

    private boolean driveIn(RouteExecutor.Outputs out) {
        boolean done = leg.tick(out);
        if (Double.isNaN(intakeOnSec) && (done || sweptIn() >= 0.0)) {
            intakeOnSec = run.now;                  // GARDEN: the first POLLEN can come in now
        }
        if (intakeTimeUp() && line.dwells) {
            run.holdPose = run.here();
            return backOut(out);                    // floor: the last POLLEN that fits can be in
        }
        out.intakeOn = !intakeTimeUp();
        if (!done) {
            return false;
        }
        endAt(line.pickUp, leg.timedOut, "did not reach the " + step.source() + " pick-up pose in time: it takes POLLEN where it is");
        if (line.dwells) {
            dwellStartSec = run.now;
            stage = Stage.DWELL;
        } else {
            if (line.wiggles == 0) {
                resetOnTheFrontWall(out);
            }
            startWallPause(line.wiggles > 0);
        }
        return tick(out);
    }

    /** GARDEN: waits at the wall, then backs up for a wiggle ({@code backUp}) or backs out. */
    private void startWallPause(boolean backUp) {
        // a push ends past the pick-up pose by the odometry's error: hold there, not back at the pick-up pose
        run.holdPose = pushes() ? line.towardSeatWall(StraightPickup.pointBehind(line.pickUp, line.standoffIn - line.alongIn(run.pose)), pressIn)
                : pressed(run.here());
        // a push ends only after the stall time on the wall: that counts as waiting
        double onWallSec = pushes() && !leg.timedOut ? Auto.GARDEN_WALL_STALL_SEC : 0.0;
        wallPauseUntilSec = run.now + Auto.GARDEN_WALL_PAUSE_SEC - onWallSec;
        backUpAfterPause = backUp;
        stage = Stage.WALL_WAIT;
        show(RouteExecutor.Phase.INTAKE_WIGGLE,
                String.format(Locale.ROOT, "GARDEN: at the wall, waiting %.1f s with the intake on", Auto.GARDEN_WALL_PAUSE_SEC));
    }

    /** Starts one wiggle: backs up straight from where the robot stands, never behind the line-up pose. */
    private void startWiggle() {
        if (Double.isNaN(wiggleStartSec)) {
            TimingModel t = run.plan.timing();
            wiggleStartSec = run.now;
            wiggleBudgetSec = t.gardenWiggleSeconds(line, run.held > 0) + line.wiggles * Auto.GARDEN_WALL_PAUSE_SEC;
            wiggleLegTimeoutSec = WIGGLE_LEG_TIMEOUT_FACTOR * t.legSeconds(line.wiggleOut, speed);
        }
        stage = Stage.WIGGLE;
        wiggleBacked = false;
        Pose2 at = new Pose2(run.pose.x, run.pose.y, line.pickUp.heading);
        double back = Math.min(line.wiggleBackIn, Math.max(0.0, line.alongIn(at)));
        double tol = Math.min(Run.INTAKE_LINEUP_TOL_IN, line.wiggleBackIn / 4);
        leg = LegDrive.toWall(run, DrivePath.straight(run.here(), pressed(StraightPickup.pointBehind(at, back))), speed, tol, wiggleLegTimeoutSec);
        run.doing = String.format(Locale.ROOT, "GARDEN wiggle %d of %d: at the wall, backing up %.1f in with the intake on", wigglesDone + 1, line.wiggles, back);
    }

    private boolean wiggle(RouteExecutor.Outputs out) {
        boolean done = leg.tick(out);
        out.intakeOn = !intakeTimeUp();
        if (run.now - wiggleStartSec >= wiggleBudgetSec) {
            return backOut(out);                    // the planned time is used up: never late because of a slow wiggle
        }
        if (!done) {
            return false;
        }
        if (!wiggleBacked) {
            wiggleBacked = true;
            leg = driveToWall(DrivePath.straight(run.here(), pressed(line.pickUp)), wiggleLegTimeoutSec);
            run.doing = String.format(Locale.ROOT, "GARDEN wiggle %d of %d: driving in again to the wall, intake on", wigglesDone + 1, line.wiggles);
        } else {
            wigglesDone++;
            resetOnTheFrontWall(out);
            startWallPause(wigglesDone < line.wiggles);
        }
        return tick(out);
    }

    /** The intake goes off, the POLLEN are counted, and the robot backs straight out to the line-up pose. */
    private boolean backOut(RouteExecutor.Outputs out) {
        run.held += take;
        run.collectPollenAboard = true;
        run.event("took " + take + " POLLEN from the " + step.source() + ": holds " + run.held);
        leg = new LegDrive(run, DrivePath.straight(run.here(), line.lineUp), speed);
        stage = Stage.BACK_OUT;
        show(RouteExecutor.Phase.INTAKE_RETREAT, "backing straight out with the intake off");
        out.intakeOn = false;
        return tick(out);
    }
}
