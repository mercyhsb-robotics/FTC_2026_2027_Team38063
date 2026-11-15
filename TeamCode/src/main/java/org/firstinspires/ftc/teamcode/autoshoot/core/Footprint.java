package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Robot floor footprint at a pose: a rectangle turned about the pose point (the center of rotation, NOT the rectangle's center).
 * PERIMETER {@link #of}; BODY {@link #chassis} (a FLOWER must never touch it); WHEEL {@link #wheelDisc} (only part allowed in a FLOWER).
 */
public final class Footprint {
    private static final double EPS = 1e-9;
    /** The real robot's edges, read once from the constants. */
    private static final RobotShape ROBOT = RobotShape.fromConstants();

    private final Pose2 pose;
    /** The rectangle in the robot frame: how far it reaches forward / backward / left / right of the pose point (inches). */
    private final double forwardMax;
    private final double forwardMin;
    private final double leftMax;
    private final double leftMin;
    private final double[] xs = new double[4];
    private final double[] ys = new double[4];

    private Footprint(Pose2 pose, double forwardMin, double forwardMax, double leftMin, double leftMax) {
        this.pose = pose;
        this.forwardMin = forwardMin;
        this.forwardMax = forwardMax;
        this.leftMin = leftMin;
        this.leftMax = leftMax;
        double[] f = {forwardMax, forwardMin, forwardMin, forwardMax};      // front-left, back-left, back-right, front-right
        double[] l = {leftMax, leftMax, leftMin, leftMin};
        for (int i = 0; i < 4; i++) {
            xs[i] = pose.fieldX(f[i], l[i]);
            ys[i] = pose.fieldY(f[i], l[i]);
        }
    }

    // ---- where the perimeter lies around the pose point (the one place that knows is RobotShape) -----------

    /** How far the perimeter reaches IN FRONT of the pose point (the center of rotation), in inches: the tips of the intake wheels. */
    public static double frontExtentIn() {
        return ROBOT.frontIn();
    }

    /** How far the perimeter reaches BEHIND the pose point, in inches. */
    public static double rearExtentIn() {
        return ROBOT.rearIn();
    }

    /** How far the perimeter reaches to the robot's LEFT of the pose point, in inches. */
    public static double leftExtentIn() {
        return ROBOT.leftIn();
    }

    /** How far the perimeter reaches to the robot's RIGHT of the pose point, in inches. */
    public static double rightExtentIn() {
        return ROBOT.rightIn();
    }

    // ---- the three shapes -------------------------------------------------------------------------------

    /** The perimeter of the real robot (wheels included) at a pose. */
    public static Footprint of(Pose2 pose) {
        return of(pose, ROBOT);
    }

    /** The perimeter of a robot with the given edges (tests use other shapes) at a pose. */
    public static Footprint of(Pose2 pose, RobotShape shape) {
        return new Footprint(pose, -shape.rearIn(), shape.frontIn(), -shape.rightIn(), shape.leftIn());
    }

    /** The chassis at a pose: the perimeter without its front {@code intakeReach} inches, where only the intake wheels stick out. */
    public static Footprint chassis(Pose2 pose, double intakeReach) {
        return new Footprint(pose, -rearExtentIn(), frontExtentIn() - intakeReach, -rightExtentIn(), leftExtentIn());
    }

    /** The chassis with the real wheel reach, {@code Robot.INTAKE_REACH_IN}. */
    public static Footprint chassis(Pose2 pose) {
        return chassis(pose, BioBuzzConstants.Robot.INTAKE_REACH_IN);
    }

    /** One intake wheel at a pose: the smallest square around its disc (a little bigger than the disc, so a pass is safe). */
    public static Footprint wheelDisc(Pose2 pose, IntakeWheel wheel) {
        double d = BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN;
        double side = wheel.sign() * BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN;
        return new Footprint(pose, frontExtentIn() - d, frontExtentIn(), side - d / 2.0, side + d / 2.0);
    }

    /**
     * Middle of an intake wheel (field inches): half a wheel diameter behind the front, {@code INTAKE_WHEEL_OFFSET_IN} off center.
     * It must be on the POLLEN when a FLOWER is pressed.
     */
    public static Point2 wheelCenter(Pose2 pose, IntakeWheel wheel) {
        double forward = frontExtentIn() - BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0;
        double left = wheel.sign() * BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN;
        return new Point2(pose.fieldX(forward, left), pose.fieldY(forward, left));
    }

    /**
     * Signed gap in inches between an intake wheel (the TRUE ROUND DISC, not the {@link #wheelDisc} square) and a rectangle:
     * positive = apart, 0 = just touching, negative = overlap depth. A turned square would report a FLOWER hit that is not there.
     */
    public static double wheelDiscGap(Pose2 pose, IntakeWheel wheel, Rect r) {
        Point2 c = wheelCenter(pose, wheel);
        double radius = BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0;
        double dx = Math.max(Math.max(r.minX - c.x, 0.0), c.x - r.maxX);
        double dy = Math.max(Math.max(r.minY - c.y, 0.0), c.y - r.maxY);
        double outside = Math.hypot(dx, dy);
        if (outside > 0.0) {
            return outside - radius;
        }
        // the middle of the wheel is inside the rectangle: the disc slides out through the nearest side
        double toSide = Math.min(Math.min(c.x - r.minX, r.maxX - c.x), Math.min(c.y - r.minY, r.maxY - c.y));
        return -toSide - radius;
    }

    public Pose2 pose() {
        return pose;
    }

    /** Corner i (0 front-left, 1 back-left, 2 back-right, 3 front-right). */
    public Point2 corner(int i) {
        return new Point2(xs[i], ys[i]);
    }

    /** The axis-aligned bounding box. */
    public Rect bounds() {
        double minX = xs[0];
        double maxX = xs[0];
        double minY = ys[0];
        double maxY = ys[0];
        for (int i = 1; i < 4; i++) {
            minX = Math.min(minX, xs[i]);
            maxX = Math.max(maxX, xs[i]);
            minY = Math.min(minY, ys[i]);
            maxY = Math.max(maxY, ys[i]);
        }
        return new Rect(minX, maxX, minY, maxY);
    }

    /** True if the footprint and the rectangle share more than a boundary. */
    public boolean overlaps(Rect r) {
        Rect b = bounds();
        if (b.maxX <= r.minX + EPS || b.minX >= r.maxX - EPS || b.maxY <= r.minY + EPS || b.minY >= r.maxY - EPS) {
            return false;
        }
        // separating-axis test on the robot's two edge normals
        double c = Math.cos(pose.heading);
        double s = Math.sin(pose.heading);
        double[][] axes = {{c, s}, {-s, c}};
        double[] rx = {r.minX, r.maxX, r.maxX, r.minX};
        double[] ry = {r.minY, r.minY, r.maxY, r.maxY};
        for (double[] a : axes) {
            double aMin = Double.POSITIVE_INFINITY;
            double aMax = Double.NEGATIVE_INFINITY;
            double bMin = Double.POSITIVE_INFINITY;
            double bMax = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < 4; i++) {
                double pa = xs[i] * a[0] + ys[i] * a[1];
                aMin = Math.min(aMin, pa);
                aMax = Math.max(aMax, pa);
                double pb = rx[i] * a[0] + ry[i] * a[1];
                bMin = Math.min(bMin, pb);
                bMax = Math.max(bMax, pb);
            }
            if (aMax <= bMin + EPS || bMax <= aMin + EPS) {
                return false;
            }
        }
        return true;
    }

    /** How far the footprint sticks out of the rectangle: the largest overshoot over any side (0 if inside). */
    public double overshootOutside(Rect r) {
        Rect b = bounds();
        double over = 0.0;
        over = Math.max(over, r.minX - b.minX);
        over = Math.max(over, b.maxX - r.maxX);
        over = Math.max(over, r.minY - b.minY);
        over = Math.max(over, b.maxY - r.maxY);
        return over;
    }

    /** True if the footprint lies inside the rectangle grown by {@code tolerance} on every side. */
    public boolean insideRect(Rect r, double tolerance) {
        return overshootOutside(r) <= tolerance + EPS;
    }

    /**
     * Distance from the center of rotation to the farthest corner of the robot, in inches. Turning by t radians moves no point
     * more than {@code circumscribedRadiusIn * t}; the route validator uses this to prove its samples cannot miss a collision.
     */
    public static double circumscribedRadiusIn() {
        return ROBOT.reachIn();
    }

    /**
     * Signed distance outside the rectangle, in inches: positive = worst corner is outside by that much, 0 = touching, negative = inside.
     * Unlike {@link #overshootOutside} it does not stop at 0.
     */
    public double signedOvershoot(Rect r) {
        Rect b = bounds();
        return Math.max(Math.max(r.minX - b.minX, b.maxX - r.maxX), Math.max(r.minY - b.minY, b.maxY - r.maxY));
    }

    /**
     * Signed gap between the footprint and a rectangle, in inches: positive = apart, 0 = just touching, negative = overlap depth.
     * A true distance (moving the robot m inches changes the gap by at most m inches); the sweep guarantee relies on it.
     */
    public double signedGap(Rect r) {
        // Separating axes: the best separation is negative exactly when the shapes overlap (minus the depth).
        double c = Math.cos(pose.heading);
        double s = Math.sin(pose.heading);
        double[][] axes = {{1.0, 0.0}, {0.0, 1.0}, {c, s}, {-s, c}};
        double[] rx = {r.minX, r.maxX, r.maxX, r.minX};
        double[] ry = {r.minY, r.minY, r.maxY, r.maxY};
        double best = Double.NEGATIVE_INFINITY;
        for (double[] a : axes) {
            double aMin = Double.POSITIVE_INFINITY;
            double aMax = Double.NEGATIVE_INFINITY;
            double bMin = Double.POSITIVE_INFINITY;
            double bMax = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < 4; i++) {
                double pa = xs[i] * a[0] + ys[i] * a[1];
                aMin = Math.min(aMin, pa);
                aMax = Math.max(aMax, pa);
                double pb = rx[i] * a[0] + ry[i] * a[1];
                bMin = Math.min(bMin, pb);
                bMax = Math.max(bMax, pb);
            }
            best = Math.max(best, Math.max(aMin - bMax, bMin - aMax));
        }
        if (best < 0.0) {
            return best;
        }
        // Apart: the true distance is between a corner of one shape and the other shape.
        double nearest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double dx = Math.max(Math.max(r.minX - xs[i], 0.0), xs[i] - r.maxX);
            double dy = Math.max(Math.max(r.minY - ys[i], 0.0), ys[i] - r.maxY);
            nearest = Math.min(nearest, Math.hypot(dx, dy));
            double forward = pose.forwardOf(rx[i], ry[i]);
            double left = pose.leftOf(rx[i], ry[i]);
            double fx = Math.max(Math.max(forwardMin - forward, forward - forwardMax), 0.0);
            double fy = Math.max(Math.max(leftMin - left, left - leftMax), 0.0);
            nearest = Math.min(nearest, Math.hypot(fx, fy));
        }
        return nearest;
    }

    /** The footprint as a convex polygon (its four corners). */
    public ConvexPolygon asPolygon() {
        return ConvexPolygon.of(xs[0], ys[0], xs[1], ys[1], xs[2], ys[2], xs[3], ys[3]);
    }

    /**
     * Signed gap between the footprint and a convex polygon, same meaning as {@link #signedGap(Rect)}. Tells the exact HIVE solid
     * ({@link HiveSolid}) from the lane between its feet.
     */
    public double signedGap(ConvexPolygon p) {
        return asPolygon().signedGap(p);
    }

    /** The bounding box of the part of the footprint inside the rectangle, or null if they do not overlap. */
    public Rect clippedBounds(Rect r) {
        List<double[]> poly = new ArrayList<double[]>();
        for (int i = 0; i < 4; i++) {
            poly.add(new double[] {xs[i], ys[i]});
        }
        poly = clip(poly, 0, r.minX, true);
        poly = clip(poly, 0, r.maxX, false);
        poly = clip(poly, 1, r.minY, true);
        poly = clip(poly, 1, r.maxY, false);
        if (poly.size() < 3) {
            return null;
        }
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;
        for (double[] p : poly) {
            minX = Math.min(minX, p[0]);
            maxX = Math.max(maxX, p[0]);
            minY = Math.min(minY, p[1]);
            maxY = Math.max(maxY, p[1]);
        }
        if (maxX - minX < EPS || maxY - minY < EPS) {
            return null;
        }
        return new Rect(minX, maxX, minY, maxY);
    }

    /** Sutherland-Hodgman step: keep the part of the polygon on one side of an axis-aligned line. */
    private static List<double[]> clip(List<double[]> in, int axis, double limit, boolean keepGreater) {
        List<double[]> out = new ArrayList<double[]>();
        int n = in.size();
        for (int i = 0; i < n; i++) {
            double[] a = in.get(i);
            double[] b = in.get((i + 1) % n);
            boolean aIn = keepGreater ? a[axis] >= limit : a[axis] <= limit;
            boolean bIn = keepGreater ? b[axis] >= limit : b[axis] <= limit;
            if (aIn) {
                out.add(a);
            }
            if (aIn != bIn) {
                double t = (limit - a[axis]) / (b[axis] - a[axis]);
                out.add(new double[] {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t});
            }
        }
        return out;
    }
}
