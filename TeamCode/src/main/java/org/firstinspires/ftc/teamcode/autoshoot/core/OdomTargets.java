package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Turns a drive command from the FIELD frame into the odometry frame, for the drive (the camera never writes odometry, so field
 * targets must be moved into the Pinpoint's own frame). Uses the estimator's correction T = {tx, ty, theta}:
 * field = R(theta) * odom + (tx, ty). A route or hold is converted once and the SAME result is handed out again while the source
 * is the same and T moved it less than the limits, so the drive does not restart every loop. One per user (auto-aim, park).
 * Two limits: the route limit (any route point moved: the owner plans the route again) and the much smaller target limit (a HOLD
 * spot or a route's END moved: convert the same route or spot again, no new plan), so the robot never stops short of its spot.
 * A "stay here" hold ({@code holdInPlace}, where the camera aligned the robot) is never moved by T.
 */
public final class OdomTargets {
    // Route limits: inches any route point moved in the odometry frame, radians T turned.
    private final double routeShiftIn;
    private final double routeShiftRad;
    // Target limits (smaller): inches a HOLD spot or a route's end moved, radians T turned.
    private final double targetShiftIn;
    private final double targetShiftRad;

    // FOLLOW: the field route last converted (same list object), its end pose, the odometry copy and the T used.
    private List<double[]> srcRoute;
    private Pose2 srcRouteEnd;
    private List<double[]> odomRoute;
    private Pose2 odomRouteEnd;
    private double[] routeT;
    // HOLD: the field pose last converted, its odometry copy and the T used.
    private Pose2 srcHold;
    private Pose2 odomHold;
    private double[] holdT;
    // What the last convert() handed out, and whether it was a new target.
    private AutoShootController.DriveMode lastMode = AutoShootController.DriveMode.MANUAL;
    private boolean changed;

    /** Route limits {@code routeShiftIn} (in), {@code routeShiftDeg} (deg); target limits {@code targetShiftIn} (in), {@code targetShiftDeg} (deg). */
    public OdomTargets(double routeShiftIn, double routeShiftDeg, double targetShiftIn, double targetShiftDeg) {
        this.routeShiftIn = routeShiftIn;
        this.routeShiftRad = Math.toRadians(routeShiftDeg);
        this.targetShiftIn = targetShiftIn;
        this.targetShiftRad = Math.toRadians(targetShiftDeg);
    }

    /** Limits from {@code Positioning.ROUTE_REBUILD_SHIFT_IN / _DEG} and {@code Positioning.TARGET_REBUILD_SHIFT_IN / _DEG}. */
    public static OdomTargets fromConstants() {
        return new OdomTargets(BioBuzzConstants.Positioning.ROUTE_REBUILD_SHIFT_IN, BioBuzzConstants.Positioning.ROUTE_REBUILD_SHIFT_DEG,
                BioBuzzConstants.Positioning.TARGET_REBUILD_SHIFT_IN, BioBuzzConstants.Positioning.TARGET_REBUILD_SHIFT_DEG);
    }

    /** A field pose in the odometry frame of correction {@code t} = {tx, ty, theta}. */
    public static Pose2 toOdom(Pose2 field, double[] t) {
        double[] xy = toOdomXY(field.x, field.y, t);
        return new Pose2(xy[0], xy[1], field.heading - t[2]);
    }

    /** A field point {x, y} (in) in the odometry frame of correction {@code t}. */
    public static double[] toOdomXY(double x, double y, double[] t) {
        double dx = x - t[0];
        double dy = y - t[1];
        double c = Math.cos(t[2]);
        double s = Math.sin(t[2]);
        return new double[]{c * dx + s * dy, -s * dx + c * dy};
    }

    /**
     * The drive command of {@code field} with its FOLLOW or HOLD target in the odometry frame of {@code t}. MANUAL and ROBOT
     * (robot-centric power) pass through. Only the drive fields are filled: give the result to {@code PedroDrive.apply}.
     * A route's odometry copy is kept until a route point moved past the route limit or its END moved past the target limit (a new
     * list restarts the drive's path from the robot). A HOLD spot is converted again past the target limit, unless it is "stay here".
     */
    public AutoShootController.Outputs convert(AutoShootController.Outputs field, double[] t) {
        AutoShootController.Outputs out = new AutoShootController.Outputs();
        out.driveMode = field.driveMode;
        out.cmdForward = field.cmdForward;
        out.cmdStrafe = field.cmdStrafe;
        out.cmdTurn = field.cmdTurn;
        changed = false;
        if (field.driveMode == AutoShootController.DriveMode.FOLLOW && field.holdPose != null) {
            // The END is judged by how far it moved (a turn of T about a nearby robot barely moves it).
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
            // A "stay here" hold keeps its odometry spot: the robot is already where the camera put it, whatever T does now.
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

    /**
     * True if the last command was a route and T moved a route point past the route limit since it was converted. Then the owner
     * should plan again from the new field pose (a route planned from a wrong position may not be safe). A smaller END drift is not a
     * re-plan: {@link #convert} refreshes the same route, so camera noise never restarts the planner or its timers.
     */
    public boolean routeShifted(double[] t) {
        return lastMode == AutoShootController.DriveMode.FOLLOW && srcRoute != null
                && moved(routeShift(t), t, routeT, routeShiftIn, routeShiftRad);
    }

    /** True if the last {@link #convert} made a new odometry target (a new route or hold). */
    public boolean changed() {
        return changed;
    }

    /** Forgets every kept target (call while the field pose is not known: commands are then already in the odometry frame). */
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

    /** Largest move (in) of the kept route's points between the T it was converted with and {@code t}. */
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

    /** How far (in) the kept hold point moved between the T it was converted with and {@code t}. */
    private double holdShift(double[] t) {
        if (srcHold == null || holdT == null) {
            return 0.0;
        }
        return shiftOf(srcHold.x, srcHold.y, holdT, t);
    }

    /**
     * True if a target moved {@code shiftIn} (in) more than {@code limitIn}, or T turned more than {@code limitRad} since {@code oldT}.
     * Nothing kept = not moved.
     */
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

    /** Every waypoint {x, y} of a field route in the odometry frame (a new list). */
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

    /** True if both poses exist and are exactly equal (a new target object with the same numbers is the same target). */
    private static boolean samePose(Pose2 a, Pose2 b) {
        return a != null && b != null && a.x == b.x && a.y == b.y && a.heading == b.heading;
    }
}
