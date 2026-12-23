package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.PathPlan;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/** DRIVE: one leg with its event markers; it flows into a DRIVE step after it without stopping. */
final class DriveRunner extends StepRunner {
    private final Step.Drive step;
    private final LegDrive drive;
    /** The furthest share (0-1) of the leg reached so far. */
    private double reached;
    private final boolean passThrough;

    DriveRunner(RouteExecutor run, Step.Drive step) {
        super(run);
        this.step = step;
        this.drive = new LegDrive(run, step);
        this.passThrough = flowsIntoNext();
        showLeg();
    }

    /** True if the next step is a DRIVE that starts without a turn on the spot (that would brake hard). */
    private boolean flowsIntoNext() {
        int next = run.index + 1;
        return next < run.route.size() && run.route.step(next) instanceof Step.Drive && !run.skippedNow(next) && drive.leg != null
                && Math.abs(DrivePath.of(drive.leg.end(), (Step.Drive) run.route.step(next)).preTurnSignedRadians())
                <= Math.toRadians(Run.PRE_TURN_MIN_DEG);
    }

    private void showLeg() {
        if (drive.turning) {
            show(RouteExecutor.Phase.TURNING, "turning to the heading the leg starts with");
        } else {
            show(RouteExecutor.Phase.DRIVING, "following " + step.describe());
        }
    }

    /** Does what the event markers the robot has passed say. */
    private void markers(RouteExecutor.Outputs out) {
        DrivePath leg = drive.leg;
        if (leg == null || drive.turning || leg.plan().eventMarkers().isEmpty()) {
            return;
        }
        reached = Math.max(reached, leg.shareAt(leg.nearestArc(new Point2(run.pose.x, run.pose.y))));
        boolean spinUp = false;
        boolean intake = false;
        for (PathPlan.EventMarker m : leg.plan().eventMarkers()) {
            if (m.at > reached + 1e-9) {
                break;
            }
            if (m.event == PathPlan.Event.SPIN_UP) {
                spinUp = true;
            } else {
                intake = m.event == PathPlan.Event.INTAKE_ON;
            }
        }
        if (spinUp) {
            RouteExecutor.spin(out, run.nextVolleyTps(run.index));
        }
        out.intakeOn |= intake && run.held < GameRules.POLLEN_CAPACITY;      // G407
    }

    private boolean closeEnoughToFlowOn() {
        return passThrough && !drive.turning && !drive.gentleStop && run.pose.distanceTo(drive.leg.end()) <= Run.PASS_THROUGH_IN
                && Angles.distance(run.pose.heading, drive.leg.end().heading) <= Math.toRadians(Run.PASS_THROUGH_DEG);
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        boolean done = drive.tick(out) || closeEnoughToFlowOn();
        markers(out);
        RouteExecutor.spin(out, run.preSpinTps(run.index));
        showLeg();
        if (!done) {
            return false;
        }
        if (drive.turnTimedOut) {
            run.fail("the turn on the spot before the leg did not reach its heading in " + Run.TURN_TIMEOUT_SEC + " s; went on anyway");
        }
        return endAt(drive.leg.end(), drive.timedOut,
                "the leg " + step.describe() + " did not arrive in time: given up, the route goes on from where the robot is");
    }
}
