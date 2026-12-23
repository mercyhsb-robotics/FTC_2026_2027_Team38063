package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** A straight move to one pose: PARK, or the park guard's shortcut past a cut DRIVE leg. */
final class MoveRunner extends StepRunner {
    /** True for the park guard's shortcut (it never goes under the HIVE). */
    final boolean shortcut;
    private final Pose2 target;
    private final Mover mover;

    MoveRunner(RouteExecutor run, Pose2 target, boolean shortcut) {
        super(run);
        this.shortcut = shortcut;
        this.target = target;
        this.mover = new Mover(run, target);
        if (shortcut) {
            show(RouteExecutor.Phase.DRIVING, "park guard: straight to " + target);
        } else {
            show(RouteExecutor.Phase.PARKING, "driving to the park pose " + target);
        }
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        return mover.tick(out) && endAt(target, mover.timedOut, shortcut
                ? "park guard: the straight move did not arrive in time: the route goes on from where the robot is"
                : "did not reach the park pose in time: it parks where it is");
    }
}
