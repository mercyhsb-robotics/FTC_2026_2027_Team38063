package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Geometry between a robot pose and a cell's aim point. The ball leaves at the LAUNCH POINT, behind the center (the shooter fires back).
 * Distances are horizontal, in inches. {@code launchForwardIn} is negative (behind the center); {@code launchLeftIn}: + = left.
 */
public final class ShotGeometry {
    private ShotGeometry() {
    }

    /** Field x of the ball exit for a robot pose, in inches. */
    public static double launchX(Pose2 robot, double launchForwardIn, double launchLeftIn) {
        return robot.fieldX(launchForwardIn, launchLeftIn);
    }

    /** Field y of the ball exit for a robot pose, in inches. */
    public static double launchY(Pose2 robot, double launchForwardIn, double launchLeftIn) {
        return robot.fieldY(launchForwardIn, launchLeftIn);
    }

    /** Horizontal distance (in) from the ball exit to a point: the "range" the {@link ShotTable} is indexed by. */
    public static double rangeTo(Pose2 robot, double launchForwardIn, double launchLeftIn,
                                 double targetX, double targetY) {
        return Math.hypot(targetX - launchX(robot, launchForwardIn, launchLeftIn),
                targetY - launchY(robot, launchForwardIn, launchLeftIn));
    }

    /**
     * Heading (rad, in (-PI, PI]) at which the shooter points straight at the target, with the ball exit staying where
     * it is. It is the bearing to the target plus 180 degrees, because the shooter fires out the back.
     */
    public static double aimHeading(Pose2 robot, double launchForwardIn, double launchLeftIn,
                                    double targetX, double targetY) {
        double lx = launchX(robot, launchForwardIn, launchLeftIn);
        double ly = launchY(robot, launchForwardIn, launchLeftIn);
        return Angles.opposite(Math.atan2(targetY - ly, targetX - lx));
    }

    /** Turn needed (rad, counter-clockwise positive, shortest way) to point the shooter at the target. Zero = aimed. */
    public static double aimError(Pose2 robot, double launchForwardIn, double launchLeftIn,
                                  double targetX, double targetY) {
        return Angles.error(robot.heading, aimHeading(robot, launchForwardIn, launchLeftIn, targetX, targetY));
    }

    /**
     * How far (rad, signed) the ball exit is off the opening's center axis. Zero = exactly in front of the opening.
     * Positive = counter-clockwise of the axis around the aim point, seen from above (for an AUDIENCE cell: toward +x).
     */
    public static double azimuthOffAxis(Pose2 robot, double launchForwardIn, double launchLeftIn, CellSpec cell) {
        double lx = launchX(robot, launchForwardIn, launchLeftIn);
        double ly = launchY(robot, launchForwardIn, launchLeftIn);
        double fromAim = Math.atan2(ly - cell.originY, lx - cell.originX);
        return Angles.error(cell.facingHeading, fromAim);
    }

    /** The pose (field inches, radians) whose ball exit is at (launchX, launchY) with the shooter pointed at (aimX, aimY). */
    public static Pose2 poseForLaunchPoint(double launchX, double launchY, double aimX, double aimY,
                                           double launchForwardIn, double launchLeftIn) {
        double heading = Angles.opposite(Math.atan2(aimY - launchY, aimX - launchX));
        // Walk back from the exit to the rotation center.
        double cx = launchX - (launchForwardIn * Math.cos(heading) - launchLeftIn * Math.sin(heading));
        double cy = launchY - (launchForwardIn * Math.sin(heading) + launchLeftIn * Math.cos(heading));
        return new Pose2(cx, cy, heading);
    }

    /**
     * The axis-aligned box ({@link Rect}) around the robot's perimeter at a pose. The perimeter is NOT centered on the
     * pose (see {@link RobotShape}), so neither is the box.
     */
    public static Rect footprint(Pose2 pose, RobotShape robot) {
        return Footprint.of(pose, robot).bounds();
    }
}
