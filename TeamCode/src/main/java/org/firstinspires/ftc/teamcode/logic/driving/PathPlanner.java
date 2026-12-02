package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Finds the shortest straight-line route between two field points around rectangular obstacles, inside a rectangular boundary.
 * The robot is a point: pass obstacles already grown by its size plus a margin. Pedro frame, inches. Used by {@code ScoringPlanner}.
 */
public final class PathPlanner {
    /** Pushes corner waypoints this far outside an obstacle (in) so a path never grazes it. */
    private static final double CORNER_PUSH_IN = 0.05;

    // Area the robot's center may use (field shrunk by the robot's size) and the keep-out boxes inside it.
    private final Rect bounds;
    private final List<Rect> obstacles;

    /**
     * @param bounds    where the robot's center may be (already shrunk for robot size and wall clearance)
     * @param obstacles keep-out boxes for the robot's center (already grown by robot size and margin)
     */
    public PathPlanner(Rect bounds, List<Rect> obstacles) {
        this.bounds = bounds;
        this.obstacles = new ArrayList<Rect>(obstacles);
    }

    /** True if the straight segment is inside the bounds and crosses no obstacle's interior. */
    public boolean segmentClear(double x0, double y0, double x1, double y1) {
        if (!bounds.contains(x0, y0) || !bounds.contains(x1, y1)) {
            return false;
        }
        for (Rect o : obstacles) {
            if (o.segmentCrossesInterior(x0, y0, x1, y1)) {
                return false;
            }
        }
        return true;
    }

    /** The obstacle that strictly contains the point, or null. */
    private Rect containing(double x, double y) {
        for (Rect o : obstacles) {
            if (o.containsStrictly(x, y)) {
                return o;
            }
        }
        return null;
    }

    /** Moves a point inside an obstacle to the nearest point just outside it (the robot started inside a keep-out). */
    private double[] projectOut(double x, double y) {
        double px = x;
        double py = y;
        // At most four pushes: leaving one box can land inside a neighbouring box.
        for (int guard = 0; guard < 4; guard++) {
            Rect o = containing(px, py);
            if (o == null) {
                break;
            }
            // Leave through the nearest of the four sides.
            double dLeft = px - o.minX;
            double dRight = o.maxX - px;
            double dBottom = py - o.minY;
            double dTop = o.maxY - py;
            double m = Math.min(Math.min(dLeft, dRight), Math.min(dBottom, dTop));
            if (m == dLeft) {
                px = o.minX - CORNER_PUSH_IN;
            } else if (m == dRight) {
                px = o.maxX + CORNER_PUSH_IN;
            } else if (m == dBottom) {
                py = o.minY - CORNER_PUSH_IN;
            } else {
                py = o.maxY + CORNER_PUSH_IN;
            }
        }
        return new double[]{px, py};
    }

    /**
     * Returns the waypoints {x, y} in inches, in driving order, ending at the goal (never the start); null if no route.
     * If the start is inside an obstacle, the first waypoint is the nearest point outside it.
     */
    public List<double[]> plan(double startX, double startY, double goalX, double goalY) {
        // Goal outside the bounds or inside a keep-out: no route.
        if (!bounds.contains(goalX, goalY) || containing(goalX, goalY) != null) {
            return null;
        }
        // An illegal start (inside a keep-out, or a hair outside the bounds) is first stepped to the nearest legal point.
        double sx = startX;
        double sy = startY;
        List<double[]> prefix = new ArrayList<double[]>();
        if (containing(sx, sy) != null || !bounds.contains(sx, sy)) {
            double[] out = projectOut(sx, sy);
            // Keep the pushed start inside the bounds.
            out[0] = Math.max(bounds.minX, Math.min(bounds.maxX, out[0]));
            out[1] = Math.max(bounds.minY, Math.min(bounds.maxY, out[1]));
            if (containing(out[0], out[1]) != null) {
                return null;
            }
            prefix.add(new double[]{out[0], out[1]});
            sx = out[0];
            sy = out[1];
        }
        // Nothing in the way: drive straight.
        if (segmentClear(sx, sy, goalX, goalY)) {
            List<double[]> direct = new ArrayList<double[]>(prefix);
            direct.add(new double[]{goalX, goalY});
            return direct;
        }

        // Otherwise build the visibility graph: start (index 0), goal (index 1) and the usable pushed-out obstacle corners.
        List<double[]> nodes = new ArrayList<double[]>();
        nodes.add(new double[]{sx, sy});
        nodes.add(new double[]{goalX, goalY});
        for (Rect o : obstacles) {
            double[][] corners = {
                    {o.minX - CORNER_PUSH_IN, o.minY - CORNER_PUSH_IN},
                    {o.maxX + CORNER_PUSH_IN, o.minY - CORNER_PUSH_IN},
                    {o.maxX + CORNER_PUSH_IN, o.maxY + CORNER_PUSH_IN},
                    {o.minX - CORNER_PUSH_IN, o.maxY + CORNER_PUSH_IN}};
            for (double[] c : corners) {
                if (bounds.contains(c[0], c[1]) && containing(c[0], c[1]) == null) {
                    nodes.add(c);
                }
            }
        }

        // Dijkstra: dist = shortest known distance from the start (in), prev = node before it on that route, done = distance is final.
        int n = nodes.size();
        double[] dist = new double[n];
        int[] prev = new int[n];
        boolean[] done = new boolean[n];
        for (int i = 0; i < n; i++) {
            dist[i] = Double.POSITIVE_INFINITY;
            prev[i] = -1;
        }
        dist[0] = 0.0;
        for (int iter = 0; iter < n; iter++) {
            // Pick the closest node whose distance is not final.
            int u = -1;
            for (int i = 0; i < n; i++) {
                if (!done[i] && (u < 0 || dist[i] < dist[u])) {
                    u = i;
                }
            }
            if (u < 0 || Double.isInfinite(dist[u])) {
                break;
            }
            done[u] = true;
            if (u == 1) {
                break;      // goal is final
            }
            // Can going through u shorten the way to node v?
            for (int v = 0; v < n; v++) {
                if (done[v]) {
                    continue;
                }
                double[] a = nodes.get(u);
                double[] b = nodes.get(v);
                if (!segmentClear(a[0], a[1], b[0], b[1])) {
                    continue;
                }
                double d = dist[u] + Math.hypot(b[0] - a[0], b[1] - a[1]);
                if (d < dist[v]) {
                    dist[v] = d;
                    prev[v] = u;
                }
            }
        }
        if (Double.isInfinite(dist[1])) {
            return null;        // goal is walled off
        }
        // Walk back from the goal to the start, then reverse into driving order.
        List<double[]> reversed = new ArrayList<double[]>();
        for (int at = 1; at != 0; at = prev[at]) {
            reversed.add(nodes.get(at));
        }
        Collections.reverse(reversed);
        List<double[]> result = new ArrayList<double[]>(prefix);
        result.addAll(reversed);
        return result;
    }

    /** Total length of start -> waypoints, in inches. */
    public static double length(double startX, double startY, List<double[]> waypoints) {
        double x = startX;
        double y = startY;
        double total = 0.0;
        for (double[] w : waypoints) {
            total += Math.hypot(w[0] - x, w[1] - y);
            x = w[0];
            y = w[1];
        }
        return total;
    }
}
