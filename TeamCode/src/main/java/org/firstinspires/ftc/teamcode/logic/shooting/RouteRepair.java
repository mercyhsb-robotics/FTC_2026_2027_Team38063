package org.firstinspires.ftc.teamcode.logic.shooting;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.driving.RouteSweep;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Turns a route planned for a dot into one the real turning robot can drive without touching a wall or obstacle.
 * Routes are lists of {x, y} (in) without the start.
 */
final class RouteRepair {
    private final RouteSweep sweep;
    /** Route finder and area for the robot's center where the robot can face any way. */
    private final PathPlanner turnSafe;
    private final Rect turnSafeBounds;
    /** Field center, x and y (in). */
    private final double centerIn;
    private final double maxTurnDegPerIn;

    RouteRepair(RouteSweep sweep, PathPlanner turnSafe, Rect turnSafeBounds, double centerIn, double maxTurnDegPerIn) {
        this.sweep = sweep;
        this.turnSafe = turnSafe;
        this.turnSafeBounds = turnSafeBounds;
        this.centerIn = centerIn;
        this.maxTurnDegPerIn = maxTurnDegPerIn;
    }

    /** Tries the route as it is, then turning only where there is room, then a detour to where the robot can turn. Null if none. */
    ScoringPlanner.Route makeSafe(Pose2 robot, Pose2 pose, List<double[]> route) {
        if (sweep.isSafe(HeadingProfile.build(robot, route, pose.heading))) {
            return new ScoringPlanner.Route(robot, route, 0.0, 0.0);
        }
        ScoringPlanner.Route turned = turnWhereThereIsRoom(robot, pose, route);
        return turned != null ? turned : detour(robot, pose);
    }

    /** Keeps the route but turns inside a stretch where any heading is safe, longest stretch first. */
    private ScoringPlanner.Route turnWhereThereIsRoom(Pose2 robot, Pose2 pose, List<double[]> route) {
        HeadingProfile plain = HeadingProfile.build(robot, route, pose.heading);
        if (turnDeg(robot, pose) <= 1e-9 || plain.isEmpty()) {
            return null;
        }
        List<double[]> stretches = new ArrayList<double[]>();       // {from, to} distances along the route
        double[] current = null;
        double length = plain.length();
        int steps = (int) Math.ceil(length / AutoShoot.PATH_SWEEP_STEP_IN);
        for (int k = 0; k <= steps; k++) {
            double s = Math.min(length, k * AutoShoot.PATH_SWEEP_STEP_IN);
            Pose2 at = plain.poseAt(s);
            if (!sweep.anyHeadingIsSafeAt(at.x, at.y)) {
                current = null;
            } else if (current == null) {
                current = new double[]{s, s};
                stretches.add(current);
            } else {
                current[1] = s;
            }
        }
        while (!stretches.isEmpty()) {
            double[] longest = stretches.get(0);
            for (double[] s : stretches) {
                if (s[1] - s[0] > longest[1] - longest[0]) {
                    longest = s;
                }
            }
            stretches.remove(longest);
            ScoringPlanner.Route tried = turnWithin(robot, pose, route, longest[0], longest[1]);
            if (tried != null) {
                return tried;
            }
        }
        return null;
    }

    /** The route with its whole turn between two distances (in) along it; null if there is no room or the wall check fails. */
    private ScoringPlanner.Route turnWithin(Pose2 robot, Pose2 pose, List<double[]> route, double fromIn, double toIn) {
        HeadingProfile plain = HeadingProfile.build(robot, route, pose.heading);
        if (turnDeg(robot, pose) <= 1e-9) {
            return sweep.isSafe(plain) ? new ScoringPlanner.Route(robot, route, 0.0, 0.0) : null;
        }
        double turnEndIn = toIn - AutoShoot.PATH_TURN_SETTLE_IN;
        if (turnEndIn <= fromIn) {
            return null;
        }
        double settleIn = plain.length() - turnEndIn;
        HeadingProfile windowed = HeadingProfile.build(robot, route, pose.heading, fromIn, settleIn);
        boolean ok = windowed.maxTurnRateDegPerIn() <= maxTurnDegPerIn && sweep.isSafe(windowed);
        return ok ? new ScoringPlanner.Route(robot, route, fromIn, settleIn) : null;
    }

    /** Straight to the nearest spot with room to turn, turn on the way to the matching spot near the pose, then move in. */
    private ScoringPlanner.Route detour(Pose2 robot, Pose2 pose) {
        double[] leaveAt = nearestTurnSafePoint(robot);
        double[] arriveAt = nearestTurnSafePoint(pose);
        List<double[]> middle = turnSafe.plan(leaveAt[0], leaveAt[1], arriveAt[0], arriveAt[1]);
        if (middle == null) {
            return null;
        }
        // room for the turn, the settle distance and one short leg at each end (HeadingProfile may move a turn edge onto a corner)
        double needIn = turnDeg(robot, pose) / maxTurnDegPerIn + AutoShoot.PATH_TURN_SETTLE_IN
                + 2.0 * AutoShoot.PATH_MIN_LEG_IN;
        double haveIn = PathPlanner.length(leaveAt[0], leaveAt[1], middle);
        List<double[]> route = new ArrayList<double[]>();
        route.add(leaveAt);
        route.addAll(middle);
        if (haveIn < needIn && !addBend(route, needIn - haveIn)) {
            return null;
        }
        double[] last = route.get(route.size() - 1);
        if (Math.hypot(pose.x - last[0], pose.y - last[1]) > 1e-9) {
            route.add(new double[]{pose.x, pose.y});
        }
        double fromIn = Math.hypot(leaveAt[0] - robot.x, leaveAt[1] - robot.y);
        double toIn = HeadingProfile.build(robot, route, pose.heading).length()
                - Math.hypot(pose.x - arriveAt[0], pose.y - arriveAt[1]);
        return turnWithin(robot, pose, route, fromIn, toIn);
    }

    /** Makes the route about {@code extraIn} (in) longer with one bend in its longest leg, on the side of the field center. */
    private boolean addBend(List<double[]> route, double extraIn) {
        int leg = 0;
        double longest = -1.0;
        for (int i = 0; i + 1 < route.size(); i++) {
            double len = distance(route.get(i), route.get(i + 1));
            if (len > longest) {
                longest = len;
                leg = i;
            }
        }
        double[] a = route.get(leg);
        double[] b = route.get(leg + 1);
        double chord = distance(a, b);
        // Bend points with the wanted length lie on an ellipse around the leg.
        double ux = chord > 1e-9 ? (b[0] - a[0]) / chord : 1.0;
        double uy = chord > 1e-9 ? (b[1] - a[1]) / chord : 0.0;
        double midX = 0.5 * (a[0] + b[0]);
        double midY = 0.5 * (a[1] + b[1]);
        double major = 0.5 * (chord + extraIn);
        double halfChord = 0.5 * chord;
        double minor = Math.sqrt(Math.max(0.0, major * major - halfChord * halfChord));
        double[] bend = null;
        double bendFromCenter = Double.POSITIVE_INFINITY;
        double step = Math.toRadians(AutoShoot.PATH_DETOUR_ANGLE_STEP_DEG);
        for (double phi = 0.0; phi < 2.0 * Math.PI - 1e-9; phi += step) {
            double along = major * Math.cos(phi);
            double across = minor * Math.sin(phi);
            double[] p = {midX + ux * along - uy * across, midY + uy * along + ux * across};
            double fromCenter = Math.hypot(p[0] - centerIn, p[1] - centerIn);
            if (fromCenter < bendFromCenter && turnSafeBounds.contains(p[0], p[1])
                    && turnSafe.segmentClear(a[0], a[1], p[0], p[1])
                    && turnSafe.segmentClear(p[0], p[1], b[0], b[1])) {
                bend = p;
                bendFromCenter = fromCenter;
            }
        }
        if (bend != null) {
            route.add(leg + 1, bend);
        }
        return bend != null;
    }

    private double[] nearestTurnSafePoint(Pose2 p) {
        return new double[]{Math.max(turnSafeBounds.minX, Math.min(turnSafeBounds.maxX, p.x)),
                Math.max(turnSafeBounds.minY, Math.min(turnSafeBounds.maxY, p.y))};
    }

    private static double turnDeg(Pose2 from, Pose2 to) {
        return Math.toDegrees(Angles.distance(from.heading, to.heading));
    }

    private static double distance(double[] a, double[] b) {
        return Math.hypot(b[0] - a[0], b[1] - a[1]);
    }
}
