package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Where a shot leaves the robot, relative to a HIVE cell. The shooter fires out the BACK, so the launch point
 * is behind the rotation center ({@link BioBuzzConstants.Robot#LAUNCH_POINT_FORWARD_IN}).
 */
public final class RouteShotGeometry {
    private RouteShotGeometry() {
    }

    /** Field position where the POLLEN leaves the shooter. */
    public static Point2 launchPoint(Pose2 pose) {
        return new Point2(pose.fieldX(BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN),
                pose.fieldY(BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                        BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN));
    }

    /** The floor point to aim at: the center of the cell opening. */
    public static Point2 aimPoint(CellSpec cell) {
        return new Point2(cell.originX, cell.originY);
    }

    /** Distance in inches from the launch point to the aim point, on the floor plane. */
    public static double standoff(Pose2 pose, CellSpec cell) {
        return launchPoint(pose).distanceTo(aimPoint(cell));
    }

    /** How far the BACK is turned away from the aim point, in radians (0 = pointing straight at it). */
    public static double aimError(Pose2 pose, CellSpec cell) {
        Point2 l = launchPoint(pose);
        double bearing = Math.atan2(cell.originY - l.y, cell.originX - l.x);
        double backDirection = Angles.opposite(pose.heading);
        return Math.abs(Angles.error(backDirection, bearing));
    }

    /** True if the launch point is on the side the cell opening faces (outside the HIVE). */
    public static boolean onOpeningSide(Pose2 pose, CellSpec cell) {
        Point2 l = launchPoint(pose);
        return (l.y - cell.originY) * cell.side.ySign() >= 0.0;
    }

    /** Nominal shooting pose: launch point {@code SHOOT_STANDOFF_NOMINAL_IN} (in) from the aim point, back toward the cell. */
    public static Pose2 nominalPose(CellSpec cell) {
        double heading = cell.facingHeading;      // the cell faces away from the HIVE; the robot faces the same way (back to the cell)
        double exitX = cell.originX;
        double exitY = cell.originY + cell.side.ySign() * AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN;
        double f = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
        double l = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
        double cx = exitX - (f * Math.cos(heading) - l * Math.sin(heading));
        double cy = exitY - (f * Math.sin(heading) + l * Math.cos(heading));
        return new Pose2(cx, cy, heading);
    }
}
