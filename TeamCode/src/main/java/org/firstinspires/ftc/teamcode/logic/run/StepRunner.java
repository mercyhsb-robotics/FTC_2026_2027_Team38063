package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** Runs one step of the route. Made when the step begins; it works on the shared state of the {@link RouteExecutor}. */
abstract class StepRunner {
    final RouteExecutor run;
    final RouteExecutor.Config cfg;

    StepRunner(RouteExecutor run) {
        this.run = run;
        this.cfg = run.cfg;
    }

    /** Runs one loop of the step; true when it is over (finished, skipped or given up). */
    abstract boolean tick(RouteExecutor.Outputs out);

    /** Tells the park guard what this step still does if it is cut now ({@link ParkGuardWatch.Cut}). */
    void ifCutNow(ParkGuardWatch.Cut cut) {
    }

    /** A step that is over at once. */
    static StepRunner nothing(RouteExecutor run) {
        return new StepRunner(run) {
            @Override
            boolean tick(RouteExecutor.Outputs out) {
                return true;
            }
        };
    }

    /** Shows what the robot does now. */
    final void show(RouteExecutor.Phase phase, String doing) {
        run.phase = phase;
        run.doing = doing;
    }

    /** The step ends with the robot holding where it stands. */
    final boolean endHere() {
        run.holdPose = run.here();
        return true;
    }

    /** The step ends holding {@code planned}, or where the robot stands if the move there timed out ({@code problem} is logged). */
    final boolean endAt(Pose2 planned, boolean timedOut, String problem) {
        if (timedOut) {
            run.fail(problem);
        }
        run.holdPose = timedOut ? run.here() : planned;
        return true;
    }
}
