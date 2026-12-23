package org.firstinspires.ftc.teamcode.opmodes.diagnostics.pathtests;

import static com.pedropathing.api.Paths.line;

import java.util.Locale;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * A Pedro path test: drives from (0, 0) to (x, y) and back, facing +y (+x is the robot's right) wherever it is put down.
 * If it drifts or does not return to the start, retune {@code pedro/Constants.java}.
 */
abstract class PathTest extends OpMode {
    // Safety stop: a leg takes about 2 s; 60 in is 12 in past the turn-around.
    private static final double LEG_TIMEOUT_SEC = 6.0;
    private static final double MAX_FROM_START_IN = 60.0;
    private static final int STOPPED = 9;

    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(0, 0, 90);
    private final Pose turnAround;

    private Follower follower;
    private Path outbound;
    private Path inbound;
    // 0 = ready, 1 = driving out, 2 = driving back, STOPPED
    private int pathState;
    private long legStartNanos;
    private String stopReason = "";

    /** @param xIn and @param yIn the turn-around point (in) */
    PathTest(double xIn, double yIn) {
        turnAround = poses.of(xIn, yIn, 90);
    }

    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_DRIVE);
        pathState = 0;
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        outbound = line(start, turnAround).linear(start, turnAround);
        inbound = line(turnAround, start).linear(turnAround, start);
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();
        if (pathState == STOPPED) {
            follower.update();            // update() is what sends zero power to the wheels
            telemetry.addLine("SAFETY STOP: " + stopReason);
            telemetry.addLine("Press STOP on the Driver Station.");
            telemetry.update();
            return;
        }
        follower.update();
        Pose current = follower.pose();
        DashboardHooks.pose(new Pose2(current.x(), current.y(), current.heading()), Double.NaN, Double.NaN, Double.NaN, 0);
        double movedIn = Math.hypot(current.x() - start.x(), current.y() - start.y());
        double legSec = (System.nanoTime() - legStartNanos) / 1.0e9;
        if ((pathState == 1 || pathState == 2) && follower.isBusy() && (legSec > LEG_TIMEOUT_SEC || movedIn > MAX_FROM_START_IN)) {
            stopReason = String.format(Locale.US, "leg %.1f s, %.0f in from start", legSec, movedIn);
            follower.stop();
            pathState = STOPPED;
            return;
        }
        // compare with a tape measure
        telemetry.addData("Pose x, y (in)", String.format(Locale.US, "%.1f, %.1f", current.x(), current.y()));
        telemetry.addData("Leg time (s)", String.format(Locale.US, "%.1f", legSec));
        telemetry.update();
        if (pathState < 2 && !follower.isBusy()) {
            follower.follow(pathState == 0 ? outbound : inbound);
            legStartNanos = System.nanoTime();
            pathState++;
        }
    }
}
