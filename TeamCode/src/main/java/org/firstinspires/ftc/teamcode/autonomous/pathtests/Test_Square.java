package org.firstinspires.ftc.teamcode.autonomous.pathtests;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Pedro path test: a square about 91 in per side, all BACKWARDS, ending about 1 in from the start.
 * Start pose: about 27 in from the red wall and the audience wall, facing +y. If it ends far away, retune {@code pedro/Constants.java}.
 */
@Autonomous(name = "AutoPath", group = "Autonomous")
public class Test_Square extends LinearOpMode {

    // Pedro's Follower: drives the robot along paths and tracks its position.
    private Follower follower;

    // Builds Poses from x and y in inches and a heading in DEGREES.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start and four corners: x, y in inches (+x toward blue, +y away from the audience), heading in degrees (0 = +x, counter-clockwise).
    // Only point1's heading is used (path1() holds it); reverseTangent() sets the heading on the other paths.
    private final Pose start = poseFactory.of(26.7238, 27.3536, 90);
    private final Pose point1 = poseFactory.of(26.9781, 115.2414, 270);
    private final Pose point2 = poseFactory.of(117.9191, 115.629, -179.7558);
    private final Pose point3 = poseFactory.of(118.0488, 24.9658, 90.082);
    private final Pose point4 = poseFactory.of(27.2517, 26.3298, -0.8607);

    // The four sides in turn. A follow step ends at the END of its path, so the next side starts at once.
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4())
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

    // Side 1: straight line from start to point1, heading held at point1's heading (270 degrees).
    public Path path1() {
        return line(start, point1).constant(point1);
    }

    // Side 2: point1 to point2, driven backwards.
    public Path path2() {
        return line(point1, point2).reverseTangent();
    }

    // Side 3: point2 to point3, backwards.
    public Path path3() {
        return line(point2, point3).reverseTangent();
    }

    // Side 4: point3 to point4, backwards.
    public Path path4() {
        return line(point3, point4).reverseTangent();
    }
}
