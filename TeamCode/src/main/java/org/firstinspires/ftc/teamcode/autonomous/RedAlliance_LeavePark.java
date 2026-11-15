package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Simplest RED autonomous: two short straight lines from the start beside the red wall. No shooting, intake or camera; no pose saved.
 * Field frame: inches, +x toward blue, +y away from the audience; heading in degrees, 0 = +x, counter-clockwise positive.
 */
@Autonomous(name = "RedAlliance_LeavePark", group = "Autonomous")
public class RedAlliance_LeavePark extends LinearOpMode {

    // Pedro's Follower: drives the robot along paths and tracks its position.
    private Follower follower;

    // Builds Poses from x and y in inches and a heading in DEGREES.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start pose and corner points (heading 180 = facing the red wall). path1 here is a POSE (end of line 1);
    // the method path1() builds the line. point2Start is the same point, as the start of line 2.
    private final Pose start = poseFactory.of(9.2112, 70.2702, 180);
    private final Pose path1 = poseFactory.of(24.8608, 83.6152, 135);
    private final Pose point2Start = poseFactory.of(24.8608, 83.6152, 135);
    private final Pose point2 = poseFactory.of(16, 91.50, 135);

    // The two lines in turn. A follow step ends at the END of its path, so line 2 starts at once.
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    @Override
    public void runOpMode() {
        // Clear old commands, build the Follower and tell it the start pose (place the robot there first).
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Everything above is INIT; wait here for PLAY.
        waitForStart();
        schedule(autoRoutine());

        // Every loop: update Pedro (odometry and motors) and advance the command sequence.
        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // x and y in inches, heading in radians.
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            // Only while following a path: inches left to go, and the path number.
            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    // Line 1: start to path1. linear() turns the heading steadily from 180 to 135 degrees along the line.
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    // Line 2: point2Start to point2, heading stays at 135 degrees.
    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }
}
