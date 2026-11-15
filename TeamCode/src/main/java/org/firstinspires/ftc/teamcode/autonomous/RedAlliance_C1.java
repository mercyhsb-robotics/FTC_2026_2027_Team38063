package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED alliance, tile C1: shoot the starting POLLEN, then drive backwards to the far end of the field. No camera; no pose is saved.
 * Field frame: inches, +x toward blue, +y away from the audience; heading in degrees, 0 = +x, counter-clockwise positive.
 */
@Autonomous(name = "RedAlliance_C1", group = "Autonomous")
public class
RedAlliance_C1 extends LinearOpMode {
    // Shooter: flywheel and feeder.
    Launcher launcher;

    // Pedro's Follower: drives the robot along paths and tracks its position.
    private Follower follower;

    // Builds Poses from x and y in inches and a heading in DEGREES.
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start pose and three waypoints (x, y in inches; heading in degrees, -90 = front toward the audience wall).
    // The waypoint headings are ignored (reverseTangent() sets them); the start heading is used.
    private final Pose start = poseFactory.of(58.0, 9.2, -90);
    private final Pose point1 = poseFactory.of(62.0, 118.1, -90);
    private final Pose point2 = poseFactory.of(58.0, 118.1, -90);
    private final Pose point3 = poseFactory.of(12, 118.1, -90);

    // Line from start to point1, driven BACKWARDS (back end leads).
    public Path path1() {
        return line(start, point1).reverseTangent();
    }

    // Line from point1 to point2, also driven backwards.
    public Path path2() {return line(point1, point2).reverseTangent();}

    // Line from point2 to point3, also driven backwards.
    public Path path3() {return line(point2, point3).reverseTangent();}

    // The whole routine as a sequence of steps; runOpMode() hands it to the Scheduler.
    public Command autoRoutine() {
        return sequential(
                // Hold the start position and heading (no turn) so the back (shooter) points up the field.
                // hold() finishes at once, so the next step starts right away.
                hold(follower, poseFactory.of(
                        start.x(),
                        start.y(),
                        -90
                )),

                // Spin up and launch the POLLEN at one fixed flywheel speed (no HIVE-side detection).
                aimAndLaunch(),

                // Wait 4500 ms while the feeder keeps running.
                waitMs(4500),

                // Stop the flywheel and feeder before driving.
                instant(() -> {
                    launcher.stop();
                }),

                // Drive the three lines in turn. A follow step ends at the END of its path, so the next one starts at once.
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3())
        );
    }

    @Override
    public void runOpMode() {
        // This routine does not use the intake.
        launcher = new Launcher();
        launcher.init(hardwareMap, telemetry);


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

    /** Launches POLLEN at a fixed flywheel speed (no aiming, shot counting or camera). */
    public Command aimAndLaunch() {

        return sequential(

                // Spin up the flywheel to the manual speed (ticks/s; increaseRpm takes ticks/s despite its name).
                // TODO: set the speed from the AprilTag distance instead of a fixed velocity.
                instant(() -> launcher.increaseRpm(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS)),

                // Wait until the flywheel is at speed (or the spin-up timeout passes, so this never waits forever).
                waitUntil(() -> launcher.isAtTargetRpm()),

                // launch(true) keeps the manual speed; feederForward() makes sure the feeder runs.
                instant(() -> {
                    telemetry.addLine("Launching game piece...");
                    telemetry.update();
                    launcher.launch(true);
                    launcher.feederForward();
                }),

                // Wait 5000 ms for the volley (ideally detect when four POLLEN have launched).
                waitMs(5000)

        );
    }

}
