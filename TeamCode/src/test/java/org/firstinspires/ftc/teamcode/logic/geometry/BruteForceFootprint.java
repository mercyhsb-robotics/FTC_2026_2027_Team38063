package org.firstinspires.ftc.teamcode.logic.geometry;

import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.RouteSweep;

/**
 * Slow, simple "does the robot rectangle hit anything?" checker; the tests use it as the referee for {@link RouteSweep}.
 * It shares no code with RouteSweep. Headings along a route still come from {@link HeadingProfile}. {@code tol} is in inches.
 */
public final class BruteForceFootprint {
    private BruteForceFootprint() {
    }

    /** The four robot corners (x, y) at a pose, counter-clockwise from front-left. The pose is the center of rotation, NOT the middle. */
    public static double[][] corners(Pose2 pose, RobotShape robot) {
        double front = robot.frontIn();
        double rear = robot.rearIn();
        double left = robot.leftIn();
        double right = robot.rightIn();
        double[][] local = {{front, left}, {-rear, left}, {-rear, -right}, {front, -right}};
        double c = Math.cos(pose.heading);
        double s = Math.sin(pose.heading);
        double[][] out = new double[4][2];
        for (int i = 0; i < 4; i++) {
            out[i][0] = pose.x + local[i][0] * c - local[i][1] * s;
            out[i][1] = pose.y + local[i][0] * s + local[i][1] * c;
        }
        return out;
    }

    /** How far a robot corner sticks out of the field box at a pose, in (0 if inside). */
    public static double wallPoke(Pose2 pose, RobotShape robot, Rect field) {
        double poke = 0.0;
        for (double[] p : corners(pose, robot)) {
            poke = Math.max(poke, field.minX - p[0]);
            poke = Math.max(poke, p[0] - field.maxX);
            poke = Math.max(poke, field.minY - p[1]);
            poke = Math.max(poke, p[1] - field.maxY);
        }
        return poke;
    }

    /** True if the robot overlaps the box by more than {@code tol} (in): the box is first shrunk by tol per side, at most a quarter. */
    public static boolean overlaps(Pose2 pose, RobotShape shape, Rect box, double tol) {
        // Quick exit: the box is farther than the robot's farthest corner.
        double dx = Math.max(Math.max(box.minX - pose.x, pose.x - box.maxX), 0.0);
        double dy = Math.max(Math.max(box.minY - pose.y, pose.y - box.maxY), 0.0);
        if (Math.hypot(dx, dy) > Math.hypot(Math.max(shape.frontIn(), shape.rearIn()), Math.max(shape.leftIn(), shape.rightIn())) + 1e-9) {
            return false;
        }
        double tx = Math.min(tol, 0.25 * (box.maxX - box.minX));
        double ty = Math.min(tol, 0.25 * (box.maxY - box.minY));
        double x0 = box.minX + tx;
        double x1 = box.maxX - tx;
        double y0 = box.minY + ty;
        double y1 = box.maxY - ty;
        double[][] robot = corners(pose, shape);
        double[][] rect = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
        // 1. A robot corner inside the box.
        for (double[] p : robot) {
            if (p[0] > x0 && p[0] < x1 && p[1] > y0 && p[1] < y1) {
                return true;
            }
        }
        // 2. A box corner or the box middle inside the robot.
        for (double[] p : rect) {
            if (insideConvex(robot, p[0], p[1])) {
                return true;
            }
        }
        if (insideConvex(robot, 0.5 * (x0 + x1), 0.5 * (y0 + y1))) {
            return true;
        }
        // 3. A robot edge crossing a box edge, or the robot center inside the box.
        if (pose.x > x0 && pose.x < x1 && pose.y > y0 && pose.y < y1) {
            return true;
        }
        for (int i = 0; i < 4; i++) {
            double[] a = robot[i];
            double[] b = robot[(i + 1) % 4];
            for (int j = 0; j < 4; j++) {
                if (cross(a, b, rect[j], rect[(j + 1) % 4])) {
                    return true;
                }
            }
        }
        return false;
    }

    /** True if the point is strictly inside the convex counter-clockwise polygon. */
    private static boolean insideConvex(double[][] poly, double x, double y) {
        for (int i = 0; i < poly.length; i++) {
            double[] a = poly[i];
            double[] b = poly[(i + 1) % poly.length];
            double side = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
            if (side <= 1e-12) {
                return false;
            }
        }
        return true;
    }

    /** True if segment a-b crosses segment c-d at a point inside both. */
    private static boolean cross(double[] a, double[] b, double[] c, double[] d) {
        double d1 = orient(c, d, a);
        double d2 = orient(c, d, b);
        double d3 = orient(a, b, c);
        double d4 = orient(a, b, d);
        return d1 * d2 < 0 && d3 * d4 < 0;
    }

    /** Which side of line p-q the point r is on: positive = left, negative = right, 0 = on it. */
    private static double orient(double[] p, double[] q, double[] r) {
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    }

    /**
     * Walks the route in tiny steps; returns a sentence about the first overlap or wall poke over {@code tol}, else null.
     *
     * @param boxes the HIVE frame and FLOWER plates, with no margin added
     * @param tol   overlap forgiven, in
     */
    public static String firstClip(HeadingProfile profile, RobotShape robot, Rect field, List<Rect> boxes, double tol) {
        return firstClip(profile, robot, field, boxes, tol, 0.02, 0.1);
    }

    /** Same, with one look every {@code stepIn} in and every {@code stepDeg} deg. */
    static String firstClip(HeadingProfile profile, RobotShape robot, Rect field, List<Rect> boxes,
                            double tol, double stepIn, double stepDeg) {
        if (profile.isEmpty()) {
            return firstClipOfSpin(profile, robot, field, boxes, tol, stepIn, stepDeg);
        }
        for (int leg = 0; leg < profile.vertexCount() - 1; leg++) {
            double sA = profile.distanceAtVertex(leg);
            double sB = profile.distanceAtVertex(leg + 1);
            double turnDeg = Math.abs(Math.toDegrees(profile.headingAtVertex(leg + 1) - profile.headingAtVertex(leg)));
            // Use whichever gives more steps: inches or degrees.
            int n = (int) Math.max(1.0, Math.max(Math.ceil((sB - sA) / stepIn), Math.ceil(turnDeg / stepDeg)));
            for (int k = 0; k <= n; k++) {
                double s = sA + (sB - sA) * k / n;
                Pose2 pose = profile.poseAt(s);
                double poke = wallPoke(pose, robot, field);
                if (poke > tol) {
                    return String.format(Locale.ROOT, "pokes %.2f in through a wall at %s (%.2f in along the route)",
                            poke, pose, s);
                }
                for (Rect b : boxes) {
                    if (overlaps(pose, robot, b, tol)) {
                        return String.format(Locale.ROOT, "overlaps %s at %s (%.2f in along the route)", b, pose, s);
                    }
                }
            }
        }
        return null;
    }

    /**
     * Walks the move the drive makes for an EMPTY profile (no waypoint far enough from the start): PedroDrive holds the
     * pose it was asked for, so the robot slides to the hold point and turns to the wanted heading at the same time.
     */
    private static String firstClipOfSpin(HeadingProfile profile, RobotShape robot, Rect field, List<Rect> boxes,
                                          double tol, double stepIn, double stepDeg) {
        double x0 = profile.x(0);
        double y0 = profile.y(0);
        double h0 = profile.startHeading();
        double turn = profile.turnInPlaceRad();
        double moveIn = Math.hypot(profile.holdX() - x0, profile.holdY() - y0);
        int n = (int) Math.max(1.0, Math.max(Math.ceil(moveIn / stepIn), Math.ceil(Math.abs(Math.toDegrees(turn)) / stepDeg)));
        for (int k = 0; k <= n; k++) {
            double u = (double) k / n;
            Pose2 pose = new Pose2(x0 + (profile.holdX() - x0) * u, y0 + (profile.holdY() - y0) * u, h0 + turn * u);
            double poke = wallPoke(pose, robot, field);
            if (poke > tol) {
                return String.format(Locale.ROOT, "pokes %.2f in through a wall at %s while turning in place (%.0f%% of the turn)",
                        poke, pose, 100.0 * u);
            }
            for (Rect b : boxes) {
                if (overlaps(pose, robot, b, tol)) {
                    return String.format(Locale.ROOT, "overlaps %s at %s while turning in place", b, pose);
                }
            }
        }
        return null;
    }
}
