package org.firstinspires.ftc.teamcode.autonomous.pathtests;

import static com.pedropathing.api.Paths.line;

//import com.bylazar.configurables.annotations.Configurable;
//import com.bylazar.telemetry.PanelsTelemetry;
//import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Pedro path test: drives 48 in straight FORWARD, then 48 in back to the start. It starts at (0, 0) facing +y wherever you put it.
 * Keep 4 ft clear in FRONT. If it drifts or does not return to the start, retune {@code pedro/Constants.java}.
 */
@Autonomous(name = "PedroPathingAuto_Forward", group = "Autonomous")
//@Configurable
public class Test_Forward extends OpMode {
//    private TelemetryManager panelsTelemetry;
    // Pedro's Follower: drives the robot along paths and tracks its position.
    private Follower follower;
    // Step: 0 = ready to drive out, 1 = driving out, 2 = drive back started.
    private int pathState;

    // Safety stop: one leg takes about 2 s, so 6 s means the robot is not stopping; 60 in is 12 in past the turn-around.
    private static final double LEG_TIMEOUT_SEC = 6.0;
    private static final double MAX_FROM_START_IN = 60.0;
    // pathState value after a safety stop.
    private static final int STOPPED = 9;
    // When the current leg started (nanoseconds), and why the robot was stopped ("" = it was not).
    private long legStartNanos;
    private String stopReason = "";

    // Builds Poses from x and y in inches and a heading in DEGREES.
    private final PoseFactory poses = PoseFactory.degrees();
    // Start (0, 0) and turn-around point (0, 48), in inches, both facing +y (heading 90 degrees).
    private final Pose pose1 = poses.of(0, 0, 90);
    private final Pose pose2 = poses.of(0, 48, 90);
    // The two paths: out to pose2 and back to pose1.
    private Path outbound;
    private Path inbound;

    // Runs once at INIT: builds the Follower, sets its start pose and builds the two paths.
    @Override
    public void init() {
//        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        pathState = 0;
        follower = Constants.create(hardwareMap);
        follower.setPose(pose1);
        // The heading goes from the first pose's to the second's (both 90), so the robot keeps facing +y.
        outbound = line(pose1, pose2).linear(pose1, pose2);
        inbound = line(pose2, pose1).linear(pose2, pose1);
//        panelsTelemetry.debug("Status", "Initialized");
//        panelsTelemetry.update(telemetry);
    }

    // Runs after PLAY: when the follower is no longer busy, start the next path.
    @Override
    public void loop() {
        if (pathState == STOPPED) {
            telemetry.addLine("SAFETY STOP: " + stopReason);
            telemetry.addLine("Press STOP on the Driver Station.");
            telemetry.update();
            return;
        }
        // Must run every loop, or Pedro does nothing.
        follower.update();
        // Safety: stop at once if a leg runs too long or the robot is far past the turn-around point.
        double movedIn = Math.hypot(follower.pose().x() - pose1.x(), follower.pose().y() - pose1.y());
        double legSec = (System.nanoTime() - legStartNanos) / 1.0e9;
        if ((pathState == 1 || pathState == 2) && follower.isBusy() && (legSec > LEG_TIMEOUT_SEC || movedIn > MAX_FROM_START_IN)) {
            stopReason = String.format(java.util.Locale.US, "leg ran %.1f s and the position says %.0f in from the start", legSec, movedIn);
            follower.stop();
            pathState = STOPPED;
            return;
        }
        // Show where Pedro thinks the robot is: compare it with a tape measure (x and y in inches).
        telemetry.addData("Pose x, y (in)", String.format(java.util.Locale.US, "%.1f, %.1f", follower.pose().x(), follower.pose().y()));
        telemetry.addData("Leg time (s)", String.format(java.util.Locale.US, "%.1f", legSec));
        telemetry.update();
        switch (pathState) {
            case 0:
                // The follower is idle at first: drive out.
                if (!follower.isBusy()) {
                    follower.follow(outbound);
                    legStartNanos = System.nanoTime();
                    pathState = 1;
                }
                break;
            case 1:
                // Outbound is done: drive back.
                if (!follower.isBusy()) {
                    follower.follow(inbound);
                    legStartNanos = System.nanoTime();
                    pathState = 2;
                }
                break;
            default:
                break;
        }
//        panelsTelemetry.debug("Path State", pathState);
//        panelsTelemetry.debug("X", follower.pose().x());
//        panelsTelemetry.debug("Y", follower.pose().y());
//        panelsTelemetry.debug("Heading", follower.pose().heading());
//        panelsTelemetry.update(telemetry);
    }
}
