package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.routes.Step;

/** WAIT: holds the pose for some seconds, or until a route clock time. */
final class WaitRunner extends StepRunner {
    private final double untilSec;

    WaitRunner(RouteExecutor run, Step.Wait step) {
        super(run);
        this.untilSec = step.isUntil() ? step.untilSec() : run.now + step.seconds();
        show(RouteExecutor.Phase.WAITING, step.isUntil() ? String.format(Locale.ROOT, "waiting until %.1f s", step.untilSec())
                : String.format(Locale.ROOT, "waiting %.1f s", step.seconds()));
    }

    @Override
    boolean tick(RouteExecutor.Outputs out) {
        out.drive = DriveCommand.hold(run.holdPose);
        return run.now >= untilSec;
    }
}
