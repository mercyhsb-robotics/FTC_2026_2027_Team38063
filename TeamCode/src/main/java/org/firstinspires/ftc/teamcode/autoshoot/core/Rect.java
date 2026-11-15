package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * An immutable axis-aligned rectangle (AABB) in field inches (Pedro frame: +x toward blue, +y away from the audience).
 * Used for the HIVE frame, each FLOWER, the field boundary and the robot footprint. Pure geometry.
 */
public final class Rect {
    /** Smallest x (in). */
    public final double minX;
    /** Largest x (in). */
    public final double maxX;
    /** Smallest y (in). */
    public final double minY;
    /** Largest y (in). */
    public final double maxY;

    /** Order is x0, x1, y0, y1 (NOT x, y, width, height); each pair may be in any order, it is sorted. */
    public Rect(double x0, double x1, double y0, double y1) {
        this.minX = Math.min(x0, x1);
        this.maxX = Math.max(x0, x1);
        this.minY = Math.min(y0, y1);
        this.maxY = Math.max(y0, y1);
    }

    /** A box around (cx, cy): {@code width} along x, {@code height} along y (inches). */
    public static Rect centered(double cx, double cy, double width, double height) {
        return new Rect(cx - width / 2.0, cx + width / 2.0, cy - height / 2.0, cy + height / 2.0);
    }

    /** A copy grown by {@code margin} inches on every side; a negative margin shrinks it. */
    public Rect inflate(double margin) {
        return new Rect(minX - margin, maxX + margin, minY - margin, maxY + margin);
    }

    /** True if the point is inside or on the edge. */
    public boolean contains(double x, double y) {
        return x >= minX && x <= maxX && y >= minY && y <= maxY;
    }

    /** True if the point is strictly inside (the edge does not count). */
    public boolean containsStrictly(double x, double y) {
        return x > minX && x < maxX && y > minY && y < maxY;
    }

    /** True if the boxes share some area (touching edges or corners do not count). */
    public boolean overlaps(Rect o) {
        return minX < o.maxX && maxX > o.minX && minY < o.maxY && maxY > o.minY;
    }

    /** The rectangle turned half a turn about (cx, cy). Not used yet; kept for tests and tools. */
    public Rect rotated180(double cx, double cy) {
        return new Rect(2 * cx - maxX, 2 * cx - minX, 2 * cy - maxY, 2 * cy - minY);
    }

    /** True if the segment (x0,y0) to (x1,y1) passes through the INTERIOR (Liang-Barsky); touching an edge or corner is not a hit. */
    public boolean segmentCrossesInterior(double x0, double y0, double x1, double y1) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        // tMin..tMax = stretch of the segment (0 = start, 1 = end) still inside every side checked so far.
        double tMin = 0.0;
        double tMax = 1.0;
        // Per side (left, right, bottom, top): p = movement toward the outside (0 = parallel); q = start depth inside (negative = outside).
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x0 - minX, maxX - x0, y0 - minY, maxY - y0};
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0.0) {
                if (q[i] <= 0.0) {
                    return false;       // parallel to this side and outside it
                }
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0.0) {
                    if (t > tMax) {
                        return false;
                    }
                    if (t > tMin) {
                        tMin = t;
                    }
                } else {
                    if (t < tMin) {
                        return false;
                    }
                    if (t < tMax) {
                        tMax = t;
                    }
                }
            }
        }
        // Grazing contact (a point or an edge) is not a hit.
        return tMax - tMin > 1e-9;
    }

    @Override
    public String toString() {
        return String.format("x[%.2f,%.2f] y[%.2f,%.2f]", minX, maxX, minY, maxY);
    }
}
