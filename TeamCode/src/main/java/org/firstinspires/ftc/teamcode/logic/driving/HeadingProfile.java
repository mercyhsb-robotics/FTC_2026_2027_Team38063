package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Which way the robot faces at every point of a route. {@code PedroDrive} drives it and {@code RouteSweep} checks it.
 * Field frame: inches, radians, 0 = facing +x, counter-clockwise positive. One turn, the short way round, spread evenly over the route.
 */
public final class HeadingProfile {
    // Route corners and the distance along the route (inches) of each.
    private final double[] xs;
    private final double[] ys;
    private final double[] along;
    // Heading at each corner, radians. NOT wrapped into (-PI, PI]: that keeps the blend between two corners a straight line.
    private final double[] headings;
    // What was ASKED for (an EMPTY profile would lose it): the end heading and the point the robot is sent to.
    private final double requestedEndHeading;
    private final double holdX;
    private final double holdY;

    private HeadingProfile(double[] xs, double[] ys, double[] along, double[] headings, double requestedEndHeading,
                           double holdX, double holdY) {
        this.xs = xs;
        this.ys = ys;
        this.along = along;
        this.headings = headings;
        this.requestedEndHeading = requestedEndHeading;
        this.holdX = holdX;
        this.holdY = holdY;
    }

    /**
     * Route {@code start -> waypoints} ending at {@code endHeadingRad}. A waypoint closer than
     * {@link AutoAimSettings.AutoShoot#PATH_MIN_LEG_IN} to the previous one is dropped.
     *
     * @param start         where the robot is now (field inches, radians)
     * @param waypoints     points to drive through, each {@code {x, y}} in inches; the start is NOT in the list
     * @param endHeadingRad the heading at the last waypoint (radians)
     */
    public static HeadingProfile build(Pose2 start, List<double[]> waypoints, double endHeadingRad) {
        return build(start, waypoints, endHeadingRad, 0.0, 0.0);
    }

    /**
     * Same, with a turn window: keep the start heading for the first {@code holdIn} inches, and be at the final heading for the last
     * {@code settleIn} inches. A window edge becomes a corner.
     *
     * @param holdIn   inches at the start with no heading change (clamped to the route)
     * @param settleIn inches at the end already at the final heading (clamped to what is left)
     */
    public static HeadingProfile build(Pose2 start, List<double[]> waypoints, double endHeadingRad,
                                       double holdIn, double settleIn) {
        return buildWithMinLeg(start, waypoints, endHeadingRad, holdIn, settleIn,
                AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN);
    }

    /** Same, with the short-leg limit given in inches. Tests use it; an infinite limit gives a HOLD (no legs). */
    public static HeadingProfile buildWithMinLeg(Pose2 start, List<double[]> waypoints, double endHeadingRad,
                                                 double holdIn, double settleIn, double minLegIn) {
        // Points to keep: the start, then each waypoint at least minLegIn past the last kept one. Entry = {x, y, inches along route}.
        List<double[]> pts = new ArrayList<double[]>();
        pts.add(new double[]{start.x, start.y, 0.0});
        for (double[] w : waypoints) {
            double[] last = pts.get(pts.size() - 1);
            double leg = Math.hypot(w[0] - last[0], w[1] - last[1]);
            // "leg > 0" also drops a zero-length leg when the limit is 0.
            if (leg >= minLegIn && leg > 0) {
                pts.add(new double[]{w[0], w[1], last[2] + leg});
            }
        }
        double total = pts.get(pts.size() - 1)[2];
        // Turn window [turnFrom, turnTo], in inches along the route (the whole route with no hold and no settle).
        double hold = Math.max(0.0, Math.min(total, holdIn));
        double settle = Math.max(0.0, Math.min(total - hold, settleIn));
        double turnFrom = hold;
        double turnTo = total - settle;
        if (pts.size() >= 2) {
            turnFrom = cornerAt(pts, turnFrom, minLegIn);
            turnTo = cornerAt(pts, turnTo, minLegIn);
            if (turnTo < turnFrom) {
                turnTo = turnFrom;
            }
        }
        int n = pts.size();
        double[] xs = new double[n];
        double[] ys = new double[n];
        double[] along = new double[n];
        double[] headings = new double[n];
        // Shortest signed turn, radians: never the long way round across the +/-PI wrap.
        double turn = Angles.error(start.heading, endHeadingRad);
        double window = turnTo - turnFrom;
        for (int i = 0; i < n; i++) {
            xs[i] = pts.get(i)[0];
            ys[i] = pts.get(i)[1];
            along[i] = pts.get(i)[2];
            // Share of the turn done at this corner: 0 before the window, 1 after it, proportional inside.
            double share;
            if (window > 0) {
                share = Math.max(0.0, Math.min(1.0, (along[i] - turnFrom) / window));
            } else {
                share = along[i] >= turnTo ? 1.0 : 0.0;
            }
            headings[i] = start.heading + (total > 0 ? turn * share : 0.0);
        }
        double[] lastAsked = waypoints.isEmpty() ? new double[]{start.x, start.y} : waypoints.get(waypoints.size() - 1);
        return new HeadingProfile(xs, ys, along, headings, endHeadingRad, lastAsked[0], lastAsked[1]);
    }

    /** Makes {@code s} (inches along the route) a corner and returns its distance; snaps to a corner closer than {@code minLegIn}. */
    private static double cornerAt(List<double[]> pts, double s, double minLegIn) {
        for (int i = 0; i < pts.size(); i++) {
            if (Math.abs(pts.get(i)[2] - s) < minLegIn || pts.get(i)[2] == s) {
                return pts.get(i)[2];
            }
        }
        for (int i = 0; i < pts.size() - 1; i++) {
            double[] a = pts.get(i);
            double[] b = pts.get(i + 1);
            if (s > a[2] && s < b[2]) {
                double t = (s - a[2]) / (b[2] - a[2]);
                pts.add(i + 1, new double[]{a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, s});
                return s;
            }
        }
        return s;
    }

    /**
     * True if no waypoint was far enough from the start. Empty does NOT mean "stay still": the robot still goes to {@link #holdX},
     * {@link #holdY} and turns {@link #turnInPlaceRad}, and a corner can swing into a wall.
     */
    public boolean isEmpty() {
        return xs.length < 2;
    }

    /** Turn made when the profile is EMPTY: shortest way round, radians, positive = counter-clockwise (0 if there is a route to follow). */
    public double turnInPlaceRad() {
        return isEmpty() ? Angles.error(headings[0], requestedEndHeading) : 0.0;
    }

    /** Field x, inches, of the point an EMPTY profile sends the robot to: the last waypoint asked for (the start if none). */
    public double holdX() {
        return holdX;
    }

    /** Field y, inches, of the point an EMPTY profile sends the robot to; see {@link #holdX}. */
    public double holdY() {
        return holdY;
    }

    /** Number of corners, the start included (so the route has {@code vertexCount() - 1} straight legs). */
    public int vertexCount() {
        return xs.length;
    }

    /** Field x of corner {@code i}, in inches. */
    public double x(int i) {
        return xs[i];
    }

    /** Field y of corner {@code i}, in inches. */
    public double y(int i) {
        return ys[i];
    }

    /** Inches driven from the start to corner {@code i}. */
    public double distanceAtVertex(int i) {
        return along[i];
    }

    /** Heading at corner {@code i}, radians; NOT wrapped, so compare with {@link Angles}. */
    public double headingAtVertex(int i) {
        return headings[i];
    }

    /** Fastest turning on the route, in degrees per inch driven (0 if the heading never changes). */
    public double maxTurnRateDegPerIn() {
        double fastest = 0.0;
        for (int i = 0; i + 1 < xs.length; i++) {
            double turn = Math.abs(headings[i + 1] - headings[i]);
            fastest = Math.max(fastest, Math.toDegrees(turn) / (along[i + 1] - along[i]));
        }
        return fastest;
    }

    /** The whole route's length, in inches (0 when empty). */
    public double length() {
        return along[along.length - 1];
    }

    /** The heading the route starts with, radians. */
    public double startHeading() {
        return headings[0];
    }

    /** The heading at the end of the route, radians (not wrapped). */
    public double endHeading() {
        return headings[headings.length - 1];
    }

    /** The robot's pose at a distance along the route (inches, clamped): position on the straight leg, heading blended between its ends. */
    public Pose2 poseAt(double distanceIn) {
        int last = xs.length - 1;
        if (last == 0) {
            return new Pose2(xs[0], ys[0], headings[0]);
        }
        double s = Math.max(0.0, Math.min(along[last], distanceIn));
        int i = 0;
        while (i < last - 1 && s > along[i + 1]) {
            i++;
        }
        double legLength = along[i + 1] - along[i];
        double t = legLength > 0 ? (s - along[i]) / legLength : 0.0;
        return new Pose2(xs[i] + (xs[i + 1] - xs[i]) * t,
                ys[i] + (ys[i + 1] - ys[i]) * t,
                headings[i] + (headings[i + 1] - headings[i]) * t);
    }

    /** The heading at a distance along the route, wrapped into (-PI, PI]; see {@link #poseAt}. */
    public double headingAt(double distanceIn) {
        return poseAt(distanceIn).heading;
    }
}
