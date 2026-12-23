package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.driving.ShovelWallGuard;
import org.firstinspires.ftc.teamcode.logic.routes.ShovelClearance;

/**
 * The shovel during AUTO: once out it stays out until the front is clear of the FLOWER (even if the clock stops the collect), and it
 * stows early if it would come too close to a wall, the HIVE or a FLOWER.
 */
final class ShovelWatch {
    private final RouteExecutor run;
    private final ShovelWallGuard wallGuard;
    /** The FLOWER the shovel is out at (-1 = clear of it). */
    int flower = -1;
    /** Route time (s) until which it stays down after the back-out, intake on. */
    double downUntilSec = Double.NEGATIVE_INFINITY;
    /** True this loop to lift the shovel a little (the jogs). */
    boolean lift;
    /** True once the wall guard stowed it; it stays in until the next collect. */
    boolean stowedEarly;

    ShovelWatch(RouteExecutor run) {
        this.run = run;
        this.wallGuard = new ShovelWallGuard(run.plan.field());
    }

    void putOut(int atFlower) {
        flower = atFlower;
        stowedEarly = false;
    }

    /** Sets the shovel output of this loop, and the intake while the shovel pulls the last POLLEN in. */
    void update(RouteExecutor.Outputs out) {
        FlowerCollectRunner collect = run.runner instanceof FlowerCollectRunner ? (FlowerCollectRunner) run.runner : null;
        boolean poseOk = run.pose != null && !run.odometry.failed;
        if (flower >= 0 && collect == null && poseOk && FlowerCollect.gapIn(run.plan.field(), flower, run.pose,
                run.cfg.collect.frontExtentIn, run.cfg.collect.plateEdgeFromWallIn) >= run.cfg.collect.clearIn) {
            flower = -1;
        }
        boolean running = run.stoppedBy.isEmpty();
        boolean pullingIn = run.now < downUntilSec && flower < 0 && running && !run.finished;
        out.shovelOut = (flower >= 0 || pullingIn) && !stowedEarly;
        // the wall guard watches only after backing clear: in the stay-down and the side-to-side wiggle
        boolean guarded = poseOk && running;
        wallGuard.observe(run.now, guarded ? run.pose : null);
        if (guarded && out.shovelOut && (pullingIn || (collect != null && collect.clearAndWiggling()))) {
            ShovelClearance.Gap g = wallGuard.check(run.pose, pullingIn ? -1 : flower, run.cfg.collect.extendSec, run.cfg.collect.wallGuardMarginIn);
            if (g != null) {
                stowedEarly = true;
                downUntilSec = run.now;
                out.shovelOut = false;
                run.event(ShovelWallGuard.logLine(g));
            }
        }
        out.intakeOn |= pullingIn && !stowedEarly;      // these POLLEN are already counted, so G407 still holds
    }
}
