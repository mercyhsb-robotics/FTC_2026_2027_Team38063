package org.firstinspires.ftc.teamcode.logic.render;

import java.util.ArrayList;
import java.util.List;

/** Geometry in picture pixels: boxes are {x0, y0, x1, y1}, segments {x1, y1, x2, y2, ...}. */
final class PxGeometry {
    private PxGeometry() {
    }
    static boolean boxesOverlap(double[] p, double[] q, double pad) {
        return p[0] < q[2] + pad && p[2] > q[0] - pad && p[1] < q[3] + pad && p[3] > q[1] - pad;
    }

    /** True if an axis-aligned box and a convex polygon overlap (separating axis test). */
    static boolean boxHitsPolygon(double[] box, double[][] poly, double pad) {
        double[][] rect = {{box[0] - pad, box[1] - pad}, {box[2] + pad, box[1] - pad}, {box[2] + pad, box[3] + pad}, {box[0] - pad, box[3] + pad}};
        return !separated(rect, poly) && !separated(poly, rect);
    }

    /** True if an edge normal of {@code a} separates the two convex shapes. */
    static boolean separated(double[][] a, double[][] b) {
        for (int i = 0; i < a.length; i++) {
            double[] p = a[i];
            double[] q = a[(i + 1) % a.length];
            double nx = q[1] - p[1];
            double ny = p[0] - q[0];
            double aMin = Double.MAX_VALUE;
            double aMax = -Double.MAX_VALUE;
            for (double[] v : a) {
                double d = v[0] * nx + v[1] * ny;
                aMin = Math.min(aMin, d);
                aMax = Math.max(aMax, d);
            }
            double bMin = Double.MAX_VALUE;
            double bMax = -Double.MAX_VALUE;
            for (double[] v : b) {
                double d = v[0] * nx + v[1] * ny;
                bMin = Math.min(bMin, d);
                bMax = Math.max(bMax, d);
            }
            if (aMax < bMin || bMax < aMin) {
                return true;
            }
        }
        return false;
    }

    /** Distance from a point to a convex polygon: 0 inside it. */
    static double distanceToPolygon(double x, double y, double[][] poly) {
        boolean inside = true;
        double best = Double.MAX_VALUE;
        double sign = 0.0;
        for (int i = 0; i < poly.length; i++) {
            double[] p = poly[i];
            double[] q = poly[(i + 1) % poly.length];
            double cross = (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]);
            if (sign == 0.0) {
                sign = Math.signum(cross);
            } else if (Math.signum(cross) != 0.0 && Math.signum(cross) != sign) {
                inside = false;
            }
            best = Math.min(best, segmentDistance(x, y, p[0], p[1], q[0], q[1]));
        }
        return inside ? 0.0 : best;
    }

    static double segmentDistance(double x, double y, double x1, double y1, double x2, double y2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double l2 = dx * dx + dy * dy;
        double t = l2 < 1e-12 ? 0.0 : Math.max(0.0, Math.min(1.0, ((x - x1) * dx + (y - y1) * dy) / l2));
        return Math.hypot(x - (x1 + t * dx), y - (y1 + t * dy));
    }

    /** Distance from a point to a box: 0 inside it. */
    static double distanceToBox(double x, double y, double[] b) {
        double dx = Math.max(Math.max(b[0] - x, 0.0), x - b[2]);
        double dy = Math.max(Math.max(b[1] - y, 0.0), y - b[3]);
        return Math.hypot(dx, dy);
    }

    /** True if the segment crosses the box (or ends in it). */
    static boolean segmentHitsBox(double x1, double y1, double x2, double y2, double[] b) {
        int steps = (int) Math.ceil(Math.hypot(x2 - x1, y2 - y1) / 2.0) + 1;
        for (int i = 0; i <= steps; i++) {
            double t = (double) i / steps;
            double x = x1 + (x2 - x1) * t;
            double y = y1 + (y2 - y1) * t;
            if (x > b[0] && x < b[2] && y > b[1] && y < b[3]) {
                return true;
            }
        }
        return false;
    }

    /** As {@link #segmentHitsBox}, clipped exactly against the sides. */
    static boolean segmentCrossesBox(double[] seg, double[] b) {
        double t0 = 0.0;
        double t1 = 1.0;
        double dx = seg[2] - seg[0];
        double dy = seg[3] - seg[1];
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {seg[0] - b[0], b[2] - seg[0], seg[1] - b[1], b[3] - seg[1]};
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) {
                if (q[i] < 0.0) {
                    return false;
                }
            } else if (p[i] < 0.0) {
                t0 = Math.max(t0, q[i] / p[i]);
            } else {
                t1 = Math.min(t1, q[i] / p[i]);
            }
        }
        return t0 <= t1;
    }

    /** True if the ring {cx, cy, r} runs through the box (fully inside or outside is fine). */
    static boolean ringHitsBox(double[] ring, double[] b) {
        double near = distanceToBox(ring[0], ring[1], b);
        double far = 0.0;
        for (double x : new double[] {b[0], b[2]}) {
            for (double y : new double[] {b[1], b[3]}) {
                far = Math.max(far, Math.hypot(x - ring[0], y - ring[1]));
            }
        }
        return near < ring[2] + 1.5 && far > ring[2] - 1.5;
    }

    /** True if two segments cross. */
    static boolean segmentsCross(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
        double d1 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx);
        double d2 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
        double d3 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        double d4 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
        return d1 * d2 < 0 && d3 * d4 < 0;
    }

    /** True if the leader {x, y, anchorX, anchorY} runs across a robot it does not end in. */
    static boolean leaderCrossesRobot(double[] c, double[][] robot) {
        if (distanceToPolygon(c[2], c[3], robot) < 1.0) {
            return false;     // the point is on this robot: the leader has to end in it
        }
        for (int k = 1; k < 8; k++) {
            double t = k / 8.0;
            if (distanceToPolygon(c[0] + (c[2] - c[0]) * t, c[1] + (c[3] - c[1]) * t, robot) < 0.5) {
                return true;
            }
        }
        return false;
    }

    /** Corner k of a box: 0 top left, 1 top right, 2 bottom right, 3 bottom left. */
    static double[] corner(double[] b, int k) {
        return new double[] {k == 1 || k == 2 ? b[2] : b[0], k >= 2 ? b[3] : b[1]};
    }

    /** True if all four corners of the box are on one side of the line through p and q (or on it). */
    static boolean allOnOneSide(double[] p, double[] q, double[] b) {
        boolean left = false;
        boolean right = false;
        for (int k = 0; k < 4; k++) {
            double[] c = corner(b, k);
            double cross = (q[0] - p[0]) * (c[1] - p[1]) - (q[1] - p[1]) * (c[0] - p[0]);
            left |= cross > 0.5;
            right |= cross < -0.5;
        }
        return !(left && right);
    }

    /** The two lines from corner to matching corner that keep both boxes on one side. */
    static List<double[]> outerLinks(double[] area, double[] box) {
        List<double[]> out = new ArrayList<double[]>();
        for (int k = 0; k < 4 && out.size() < 2; k++) {
            double[] p = corner(area, k);
            double[] q = corner(box, k);
            if (allOnOneSide(p, q, area) && allOnOneSide(p, q, box)) {
                out.add(new double[] {p[0], p[1], q[0], q[1]});
            }
        }
        return out;
    }
}
