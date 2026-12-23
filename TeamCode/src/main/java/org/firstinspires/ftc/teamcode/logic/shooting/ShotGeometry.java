package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Geometry between a robot pose and a cell's aim point, seen from above (in, rad). The shooter fires out the back:
 * {@code launchForwardIn} (ball exit from the rotation center) is negative; {@code launchLeftIn}: + = left.
 */
public final class ShotGeometry {
    private ShotGeometry() {
    }

    /** Field x of the ball exit. */
    public static double launchX(Pose2 robot, double launchForwardIn, double launchLeftIn) {
        return robot.fieldX(launchForwardIn, launchLeftIn);
    }

    /** Field y of the ball exit. */
    public static double launchY(Pose2 robot, double launchForwardIn, double launchLeftIn) {
        return robot.fieldY(launchForwardIn, launchLeftIn);
    }

    /** Distance (in) from the ball exit to a point: the "range" of the {@link ShotTable}. */
    public static double rangeTo(Pose2 robot, double launchForwardIn, double launchLeftIn,
                                 double targetX, double targetY) {
        return Math.hypot(targetX - launchX(robot, launchForwardIn, launchLeftIn),
                targetY - launchY(robot, launchForwardIn, launchLeftIn));
    }

    /** Heading (rad) at which the shooter points straight at the target, with the ball exit staying where it is. */
    public static double aimHeading(Pose2 robot, double launchForwardIn, double launchLeftIn,
                                    double targetX, double targetY) {
        double lx = launchX(robot, launchForwardIn, launchLeftIn);
        double ly = launchY(robot, launchForwardIn, launchLeftIn);
        return Angles.opposite(Math.atan2(targetY - ly, targetX - lx));
    }

    /** Turn needed (rad, counter-clockwise positive) to point the shooter at the target. */
    public static double aimError(Pose2 robot, double launchForwardIn, double launchLeftIn,
                                  double targetX, double targetY) {
        return Angles.error(robot.heading, aimHeading(robot, launchForwardIn, launchLeftIn, targetX, targetY));
    }

    /** How far (rad, counter-clockwise positive around the aim point) the ball exit is off the opening's center line. */
    public static double azimuthOffAxis(Pose2 robot, double launchForwardIn, double launchLeftIn, CellSpec cell) {
        double lx = launchX(robot, launchForwardIn, launchLeftIn);
        double ly = launchY(robot, launchForwardIn, launchLeftIn);
        double fromAim = Math.atan2(ly - cell.originY, lx - cell.originX);
        return Angles.error(cell.facingHeading, fromAim);
    }

    /** The pose whose ball exit is at (launchX, launchY) with the shooter pointed at (aimX, aimY). */
    public static Pose2 poseForLaunchPoint(double launchX, double launchY, double aimX, double aimY,
                                           double launchForwardIn, double launchLeftIn) {
        double heading = Angles.opposite(Math.atan2(aimY - launchY, aimX - launchX));
        double cx = launchX - (launchForwardIn * Math.cos(heading) - launchLeftIn * Math.sin(heading));
        double cy = launchY - (launchForwardIn * Math.sin(heading) + launchLeftIn * Math.cos(heading));
        return new Pose2(cx, cy, heading);
    }

    /** The axis-aligned box around the robot's perimeter at a pose. */
    public static Rect footprint(Pose2 pose, RobotShape robot) {
        return Footprint.of(pose, robot).bounds();
    }
}
