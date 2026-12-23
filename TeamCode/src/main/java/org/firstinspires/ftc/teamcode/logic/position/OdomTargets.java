package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * Turns a FIELD drive command into the odometry (Pinpoint) frame, with the correction T = {tx, ty, theta}: field = R(theta) * odom + (tx,
 * ty). A converted route or hold is handed out again unchanged until T moves it past a limit, so the drive does not restart every loop.
 * Past the bigger route limit the owner plans again ({@link #routeShifted}). One per user (auto-aim, park, FLOWER).
 */
public final class OdomTargets {
    // Route limits (in, rad): any route point moved.
    private final double routeShiftIn;
    private final double routeShiftRad;
    // Smaller target limits (in, rad): a HOLD spot or a route's end moved.
    private final double targetShiftIn;
    private final double targetShiftRad;

    // FOLLOW: the field route last converted (same list object), its end, the odometry copy and the T used.
    private List<double[]> srcRoute;
    private Pose2 srcRouteEnd;
    private List<double[]> odomRoute;
    private Pose2 odomRouteEnd;
    private double[] routeT;
    // HOLD: the same.
    private Pose2 srcHold;
    private Pose2 odomHold;
    private double[] holdT;
    private AutoShootController.DriveMode lastMode = AutoShootController.DriveMode.MANUAL;
    private boolean changed;

    public OdomTargets(double routeShiftIn, double routeShiftDeg, double targetShiftIn, double targetShiftDeg) {
        this.routeShiftIn = routeShiftIn;
        this.routeShiftRad = Math.toRadians(routeShiftDeg);
        this.targetShiftIn = targetShiftIn;
        this.targetShiftRad = Math.toRadians(targetShiftDeg);
    }

    public static OdomTargets fromConstants() {
        return new OdomTargets(AutoAimSettings.Positioning.ROUTE_REBUILD_SHIFT_IN, AutoAimSettings.Positioning.ROUTE_REBUILD_SHIFT_DEG,
                AutoAimSettings.Positioning.TARGET_REBUILD_SHIFT_IN, AutoAimSettings.Positioning.TARGET_REBUILD_SHIFT_DEG);
    }

    /** A field pose in the odometry frame of {@code t}. */
    public static Pose2 toOdom(Pose2 field, double[] t) {
        double[] xy = toOdomXY(field.x, field.y, t);
        return new Pose2(xy[0], xy[1], field.heading - t[2]);
    }

    /** An odometry pose in the field frame of {@code t}. */
    public static Pose2 toField(Pose2 odom, double[] t) {
        double c = Math.cos(t[2]);
        double s = Math.sin(t[2]);
        return new Pose2(c * odom.x - s * odom.y + t[0], s * odom.x + c * odom.y + t[1], odom.heading + t[2]);
    }

    public static double[] toOdomXY(double x, double y, double[] t) {
        double dx = x - t[0];
        double dy = y - t[1];
        double c = Math.cos(t[2]);
        double s = Math.sin(t[2]);
        return new double[]{c * dx + s * dy, -s * dx + c * dy};
    }

    /** The drive command with its FOLLOW or HOLD target in the odometry frame; MANUAL and ROBOT pass through. */
    public AutoShootController.Outputs convert(AutoShootController.Outputs field, double[] t) {
        AutoShootController.Outputs out = new AutoShootController.Outputs();
        out.driveMode = field.driveMode;
        out.cmdForward = field.cmdForward;
        out.cmdStrafe = field.cmdStrafe;
        out.cmdTurn = field.cmdTurn;
        changed = false;
        if (field.driveMode == AutoShootController.DriveMode.FOLLOW && field.holdPose != null) {
            boolean same = field.waypoints == srcRoute && samePose(field.holdPose, srcRouteEnd)
                    && !moved(routeShift(t), t, routeT, routeShiftIn, routeShiftRad)
                    && shiftOf(srcRouteEnd.x, srcRouteEnd.y, routeT, t) <= targetShiftIn;
            if (!same) {
                srcRoute = field.waypoints;
                srcRouteEnd = field.holdPose;
                routeT = t.clone();
                odomRoute = convertRoute(field.waypoints, t);
                odomRouteEnd = toOdom(field.holdPose, t);
                changed = true;
            }
            out.waypoints = odomRoute;
            out.holdPose = odomRouteEnd;
            out.turnHoldIn = field.turnHoldIn;
            out.turnSettleIn = field.turnSettleIn;
        } else if (field.driveMode == AutoShootController.DriveMode.HOLD && field.holdPose != null) {
            // A "stay here" hold keeps its odometry spot, whatever T does.
            boolean same = samePose(field.holdPose, srcHold)
                    && (field.holdInPlace || !moved(holdShift(t), t, holdT, targetShiftIn, targetShiftRad));
            if (!same) {
                srcHold = field.holdPose;
                holdT = t.clone();
                odomHold = toOdom(field.holdPose, t);
                changed = true;
            }
            out.holdPose = odomHold;
        }
        lastMode = field.driveMode;
        return out;
    }

    /** True if the last command was a route and T moved a route point past the route limit: plan again. */
    public boolean routeShifted(double[] t) {
        return lastMode == AutoShootController.DriveMode.FOLLOW && srcRoute != null
                && moved(routeShift(t), t, routeT, routeShiftIn, routeShiftRad);
    }

    /** True if the last {@link #convert} made a new target. */
    public boolean changed() {
        return changed;
    }

    /** Forgets every kept target. */
    public void reset() {
        srcRoute = null;
        srcRouteEnd = null;
        odomRoute = null;
        odomRouteEnd = null;
        routeT = null;
        srcHold = null;
        odomHold = null;
        holdT = null;
        lastMode = AutoShootController.DriveMode.MANUAL;
        changed = false;
    }

    /** Largest move (in) of the kept route's points since it was converted. */
    private double routeShift(double[] t) {
        if (srcRoute == null || routeT == null) {
            return 0.0;
        }
        double worst = shiftOf(srcRouteEnd.x, srcRouteEnd.y, routeT, t);
        for (double[] p : srcRoute) {
            worst = Math.max(worst, shiftOf(p[0], p[1], routeT, t));
        }
        return worst;
    }

    /** How far (in) the kept hold point moved since it was converted. */
    private double holdShift(double[] t) {
        if (srcHold == null || holdT == null) {
            return 0.0;
        }
        return shiftOf(srcHold.x, srcHold.y, holdT, t);
    }

    /** True if a target moved more than {@code limitIn} (in) or T turned more than {@code limitRad} since {@code oldT}. */
    private static boolean moved(double shiftIn, double[] t, double[] oldT, double limitIn, double limitRad) {
        if (oldT == null) {
            return false;
        }
        return shiftIn > limitIn || Angles.distance(t[2], oldT[2]) > limitRad;
    }

    /** Distance (in) between a field point's odometry positions under two corrections. */
    private static double shiftOf(double x, double y, double[] a, double[] b) {
        double[] pa = toOdomXY(x, y, a);
        double[] pb = toOdomXY(x, y, b);
        return Math.hypot(pa[0] - pb[0], pa[1] - pb[1]);
    }

    private static List<double[]> convertRoute(List<double[]> route, double[] t) {
        if (route == null || route.isEmpty()) {
            return Collections.emptyList();
        }
        List<double[]> out = new ArrayList<double[]>(route.size());
        for (double[] p : route) {
            out.add(toOdomXY(p[0], p[1], t));
        }
        return out;
    }

    private static boolean samePose(Pose2 a, Pose2 b) {
        return a != null && b != null && a.x == b.x && a.y == b.y && a.heading == b.heading;
    }
}
