package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** Where a shot leaves the robot (out the BACK), relative to a HIVE cell. */
public final class RouteShotGeometry {
    private RouteShotGeometry() {
    }

    public static Point2 launchPoint(Pose2 pose) {
        return new Point2(pose.fieldX(BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN),
                pose.fieldY(BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                        BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN));
    }

    public static Point2 aimPoint(CellSpec cell) {
        return new Point2(cell.originX, cell.originY);
    }

    /** Launch point to aim point on the floor plane (in). */
    public static double standoff(Pose2 pose, CellSpec cell) {
        return launchPoint(pose).distanceTo(aimPoint(cell));
    }

    /** How far (rad) the BACK is turned away from the aim point. */
    public static double aimError(Pose2 pose, CellSpec cell) {
        Point2 l = launchPoint(pose);
        double bearing = Math.atan2(cell.originY - l.y, cell.originX - l.x);
        double backDirection = Angles.opposite(pose.heading);
        return Math.abs(Angles.error(backDirection, bearing));
    }

    /** True if the launch point is on the side the cell opening faces. */
    public static boolean onOpeningSide(Pose2 pose, CellSpec cell) {
        Point2 l = launchPoint(pose);
        return (l.y - cell.originY) * cell.side.ySign() >= 0.0;
    }

    /**
     * Launch point {@code SHOOT_STANDOFF_NOMINAL_IN} from the aim point, facing away from the cell.
     */
    public static Pose2 nominalPose(CellSpec cell) {
        double heading = cell.facingHeading;
        double exitX = cell.originX;
        double exitY = cell.originY + cell.side.ySign() * AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN;
        double f = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
        double l = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
        double cx = exitX - (f * Math.cos(heading) - l * Math.sin(heading));
        double cy = exitY - (f * Math.sin(heading) + l * Math.cos(heading));
        return new Pose2(cx, cy, heading);
    }
}
