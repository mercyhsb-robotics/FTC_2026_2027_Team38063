package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Collections;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;

/** A move to a pose: gives the same command until the robot has arrived or the time is up. */
final class Mover {
    private final RouteExecutor run;
    private final Pose2 target;
    private final DriveCommand command;
    private final Arrival arrival;
    private final double timeoutSec;
    private final double startSec;
    boolean timedOut;

    Mover(RouteExecutor run, Pose2 target, DriveCommand command, Arrival arrival) {
        this.run = run;
        this.target = target;
        this.command = command;
        this.arrival = arrival;
        arrival.slowDownFor(command.motion);
        this.startSec = run.now;
        this.timeoutSec = run.pose.distanceTo(target) / Run.MOVE_TIMEOUT_SPEED_IN_S + run.cfg.moveTimeoutExtraSec
                + (Angles.distance(run.pose.heading, target.heading) > arrival.headingTolRad ? Run.TURN_TIMEOUT_SEC : 0.0);
    }

    /** A straight move through one waypoint, turning evenly. */
    Mover(RouteExecutor run, Pose2 target, Arrival arrival) {
        this(run, target, straightTo(run, target), arrival);
    }

    /** A straight move with the normal arrive limits. */
    Mover(RouteExecutor run, Pose2 target) {
        this(run, target, new Arrival(run, Run.ARRIVE_POS_TOL_IN, Run.TURN_DONE_DEG, Run.ARRIVE_SPEED_IN_S, Run.ARRIVE_LOOSE_IN));
    }

    private static DriveCommand straightTo(RouteExecutor run, Pose2 target) {
        LegMotion m = run.pose.distanceTo(target) > 1e-6 ? run.motion(DrivePath.straight(run.here(), target), 1.0) : null;
        return DriveCommand.waypoints(Collections.singletonList(new double[] {target.x, target.y}), target, 0.0, 0.0, m);
    }

    /** True when the move is over (arrived, or {@link #timedOut}). */
    boolean tick(RouteExecutor.Outputs out) {
        out.drive = command;
        if (arrival.arrived(target)) {
            return true;
        }
        timedOut = run.now - startSec > timeoutSec;
        return timedOut;
    }

    /** Decides when a move is finished: slow and within the tolerance, or stopped close by for a moment. */
    static final class Arrival {
        private final RouteExecutor run;
        private final double posTolIn;
        private final double headingTolRad;
        private double speedTolInS;
        private final double looseIn;
        private final SteadyTimer still = new SteadyTimer();

        /**
         * @param headingTolDeg infinity = the heading does not matter
         * @param looseIn       stopped within this (in) for Run.ARRIVE_LOOSE_STILL_SEC also counts
         */
        Arrival(RouteExecutor run, double posTolIn, double headingTolDeg, double speedTolInS, double looseIn) {
            this.run = run;
            this.posTolIn = posTolIn;
            this.headingTolRad = Math.toRadians(headingTolDeg);
            this.speedTolInS = speedTolInS;
            this.looseIn = looseIn;
        }

        /** After a gentle stop the robot must be nearly stopped before the next move. */
        void slowDownFor(LegMotion motion) {
            if (motion != null && motion.gentleStop) {
                speedTolInS = Math.min(speedTolInS, Run.ARRIVE_SPEED_GENTLE_IN_S);
            }
        }

        boolean arrived(Pose2 target) {
            double d = run.pose.distanceTo(target);
            boolean slowAndSquare = run.cur.speedInS <= speedTolInS && Angles.distance(run.pose.heading, target.heading) <= headingTolRad;
            if (slowAndSquare && d <= posTolIn) {
                return true;
            }
            return still.held(slowAndSquare && d <= looseIn, run.now, Run.ARRIVE_LOOSE_STILL_SEC);
        }
    }
}
