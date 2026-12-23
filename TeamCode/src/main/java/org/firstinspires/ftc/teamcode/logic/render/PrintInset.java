package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;

/** Print: a crowded spot drawn again twice as big in a clear part of the field; its step numbers go there. */
final class PrintInset {
    /** A spot is crowded when this many step points sit in one tile. */
    private static final int MIN_STEPS = 5;
    private static final double ZOOM = 2.0;
    /** Room (in) kept around the crowded points, and the smallest and largest area (in) it shows. */
    private static final double MARGIN_IN = 4.0;
    private static final double MIN_SIDE_IN = 20.0;
    private static final double MAX_SIDE_IN = 24.0;
    private static final String TAG = "\u00d72";

    private final PrintDrawing d;
    /** The inset on the page (null = none), and the area of the field it shows (px). */
    double[] box;
    double[] area;
    private double cxIn;
    private double cyIn;
    /** The two thin lines from the area's corners to the inset's. */
    private final List<double[]> links = new ArrayList<double[]>();
    /** The "x2" tag in a corner of the inset. */
    double[] tag;
    /** The steps whose numbers sit in the inset. */
    final Set<Integer> steps = new HashSet<Integer>();

    PrintInset(PrintDrawing d) {
        this.d = d;
    }

    /** Picks the crowded area and a clear spot for the inset; nothing if no spot is clear. */
    void plan() {
        Rect t0 = TileGrid.tile(0, 0);
        double half = d.len(t0.maxX - t0.minX) / 2.0;
        List<double[]> anchors = new ArrayList<double[]>();
        for (RouteAnalysis.StepInfo info : d.drawn) {
            anchors.add(d.badgeAnchor(info));
        }
        // the most step points in one tile: a tile around each point, and around the middle of what it holds
        List<Integer> best = new ArrayList<Integer>();
        for (double[] c : anchors) {
            List<Integer> in = pointsNear(anchors, c[0], c[1], half);
            double[] m = middleOf(anchors, in);
            List<Integer> moved = pointsNear(anchors, m[0], m[1], half);
            in = moved.size() > in.size() ? moved : in;
            best = in.size() > best.size() ? in : best;
        }
        // the tight middle of it: the point farthest from the middle goes while the points spread over more than the inset can show
        while (best.size() > MIN_STEPS && spreadIn(anchors, best) > MAX_SIDE_IN - 2.0 * MARGIN_IN) {
            double[] m = middleOf(anchors, best);
            int far = 0;
            for (int k = 1; k < best.size(); k++) {
                double[] p = anchors.get(best.get(k));
                double[] q = anchors.get(best.get(far));
                far = Math.hypot(p[0] - m[0], p[1] - m[1]) > Math.hypot(q[0] - m[0], q[1] - m[1]) ? k : far;
            }
            best.remove(far);
        }
        if (best.size() < MIN_STEPS) {
            return;
        }
        // the area (in): the points with room around them, square, inside the field
        double minX = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;
        for (int i : best) {
            double xIn = (anchors.get(i)[0] - d.x0) / d.s;
            double yIn = (d.yBottom - anchors.get(i)[1]) / d.s;
            minX = Math.min(minX, xIn);
            maxX = Math.max(maxX, xIn);
            minY = Math.min(minY, yIn);
            maxY = Math.max(maxY, yIn);
        }
        double size = d.f.model().size();
        double side = Math.max(Math.max(maxX - minX, maxY - minY) + 2.0 * MARGIN_IN, MIN_SIDE_IN);
        // slide it (points kept 3 in inside) to show the most floor clear of robots: room for the numbers
        double cx = 0.0;
        double cy = 0.0;
        double bestFree = -Double.MAX_VALUE;
        for (double ox = -side / 2.0; ox <= side / 2.0; ox += 1.0) {
            for (double oy = -side / 2.0; oy <= side / 2.0; oy += 1.0) {
                double tx = Math.max(side / 2.0, Math.min(size - side / 2.0, (minX + maxX) / 2.0 + ox));
                double ty = Math.max(side / 2.0, Math.min(size - side / 2.0, (minY + maxY) / 2.0 + oy));
                if (minX < tx - side / 2.0 + 3.0 || maxX > tx + side / 2.0 - 3.0 || minY < ty - side / 2.0 + 3.0 || maxY > ty + side / 2.0 - 3.0) {
                    continue;
                }
                double free = freeFloorIn(tx, ty, side) - 0.01 * Math.hypot(ox, oy);
                if (free > bestFree) {
                    bestFree = free;
                    cx = tx;
                    cy = ty;
                }
            }
        }
        if (bestFree == -Double.MAX_VALUE) {
            cx = Math.max(side / 2.0, Math.min(size - side / 2.0, (minX + maxX) / 2.0));
            cy = Math.max(side / 2.0, Math.min(size - side / 2.0, (minY + maxY) / 2.0));
        }
        double[] shown = {d.sx(cx - side / 2.0), d.sy(cy + side / 2.0), d.sx(cx + side / 2.0), d.sy(cy - side / 2.0)};
        // the clearest spot of the field, near the area
        double insetPx = side * d.s * ZOOM;
        double[] spot = null;
        double bestCost = 1000.0;
        for (double y = d.yTop + 6.0; y + insetPx <= d.yBottom - 6.0; y += 6.0) {
            for (double x = d.x0 + 6.0; x + insetPx <= d.x0 + d.fieldPx - 6.0; x += 6.0) {
                double[] tried = {x, y, x + insetPx, y + insetPx};
                double cost = spotCost(tried, shown);
                if (cost < bestCost) {
                    bestCost = cost;
                    spot = tried;
                }
            }
        }
        if (spot == null) {
            return;
        }
        box = spot;
        area = shown;
        cxIn = cx;
        cyIn = cy;
        // every step point well inside the area goes in the inset
        double inner = d.len(2.0);
        for (int i = 0; i < anchors.size(); i++) {
            double[] p = anchors.get(i);
            if (p[0] > shown[0] + inner && p[0] < shown[2] - inner && p[1] > shown[1] + inner && p[1] < shown[3] - inner) {
                steps.add(i);
            }
        }
        for (double[] l : PxGeometry.outerLinks(shown, spot)) {
            links.add(l);
            d.obstacles.routeLines.add(new double[] {l[0], l[1], l[2], l[3], -1});     // step numbers keep off the links too
        }
    }
    /** How many 1 in squares of the square area (middle cx, cy, side, in) no robot covers. */
    private int freeFloorIn(double cx, double cy, double side) {
        int free = 0;
        for (double x = cx - side / 2.0 + 0.5; x < cx + side / 2.0; x += 1.0) {
            for (double y = cy - side / 2.0 + 0.5; y < cy + side / 2.0; y += 1.0) {
                boolean clear = true;
                for (double[][] robot : d.obstacles.robots) {
                    clear &= PxGeometry.distanceToPolygon(d.sx(x), d.sy(y), robot) > 0.5;
                }
                free += clear ? 1 : 0;
            }
        }
        return free;
    }

    /** The indexes of the points within {@code half} px of (x, y) in x and in y. */
    static List<Integer> pointsNear(List<double[]> points, double x, double y, double half) {
        List<Integer> out = new ArrayList<Integer>();
        for (int i = 0; i < points.size(); i++) {
            if (Math.abs(points.get(i)[0] - x) <= half && Math.abs(points.get(i)[1] - y) <= half) {
                out.add(i);
            }
        }
        return out;
    }

    /** How far (in) the points spread, the larger of across and up. */
    private double spreadIn(List<double[]> points, List<Integer> which) {
        double[] b = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        for (int i : which) {
            b[0] = Math.min(b[0], points.get(i)[0]);
            b[1] = Math.min(b[1], points.get(i)[1]);
            b[2] = Math.max(b[2], points.get(i)[0]);
            b[3] = Math.max(b[3], points.get(i)[1]);
        }
        return Math.max(b[2] - b[0], b[3] - b[1]) / d.s;
    }

    static double[] middleOf(List<double[]> points, List<Integer> which) {
        double x = 0.0;
        double y = 0.0;
        for (int i : which) {
            x += points.get(i)[0];
            y += points.get(i)[1];
        }
        return new double[] {x / which.size(), y / which.size()};
    }

    /** How bad a spot is for the inset (under 1000: it hides no line, robot, ring or label). */
    private double spotCost(double[] spot, double[] shown) {
        if (PxGeometry.boxesOverlap(spot, shown, 12.0)) {
            return Double.MAX_VALUE;
        }
        PrintObstacles o = d.obstacles;
        double[] pad = {spot[0] - 6.0, spot[1] - 6.0, spot[2] + 6.0, spot[3] + 6.0};
        double cost = 0.0;
        for (double[] seg : o.routeLines) {
            if (PxGeometry.segmentCrossesBox(seg, pad)) {
                return 1000.0 + cost;     // hides a route line
            }
        }
        for (double[][] robot : o.robots) {
            cost += PxGeometry.boxHitsPolygon(pad, robot, 0.0) ? 1000.0 : 0.0;
        }
        for (double[] ring : o.rings) {
            cost += PxGeometry.distanceToBox(ring[0], ring[1], pad) < ring[2] ? 1000.0 : 0.0;
        }
        for (double[] t : o.textBoxes) {
            cost += PxGeometry.boxesOverlap(pad, t, 0.0) ? 1000.0 : 0.0;
        }
        for (PrintObstacles.Piece piece : o.pieces) {
            if (PxGeometry.boxesOverlap(spot, piece.box, 2.0)) {
                cost += piece.owner.startsWith("cell") || piece.owner.equals("feet") ? 400.0 : 150.0;     // the HIVE, else a FLOWER, GARDEN or ZONE
            }
        }
        Rect partner = d.field.partnerRect();
        if (partner != null && PxGeometry.boxesOverlap(spot, d.pxBox(partner), 2.0)) {
            cost += 400.0;
        }
        // links that cut a ring, a label or a robot are harder to follow
        for (double[] l : PxGeometry.outerLinks(shown, spot)) {
            for (double[] ring : o.rings) {
                double near = PxGeometry.segmentDistance(ring[0], ring[1], l[0], l[1], l[2], l[3]);
                double far = Math.max(Math.hypot(l[0] - ring[0], l[1] - ring[1]), Math.hypot(l[2] - ring[0], l[3] - ring[1]));
                cost += near < ring[2] && far > ring[2] ? 40.0 : 0.0;
            }
            for (double[] t : o.textBoxes) {
                cost += PxGeometry.segmentCrossesBox(l, t) ? 40.0 : 0.0;
            }
            for (PrintObstacles.Piece piece : o.pieces) {
                double[] fb = piece.box;     // a FLOWER with its orange ring around it
                cost += piece.owner.startsWith("flower")
                        && PxGeometry.segmentCrossesBox(l, new double[] {fb[0] - 14.0, fb[1] - 14.0, fb[2] + 14.0, fb[3] + 14.0}) ? 40.0 : 0.0;
            }
            for (double[][] robot : o.robots) {
                cost += PxGeometry.leaderCrossesRobot(new double[] {l[0], l[1], l[2], l[3]}, robot) ? 20.0 : 0.0;
            }
        }
        // nearer the area is easier to match
        return cost + 0.3 * Math.hypot((spot[0] + spot[2] - shown[0] - shown[2]) / 2.0, (spot[1] + spot[3] - shown[1] - shown[3]) / 2.0);
    }

    /** Switches px per inch and the field's place to the inset's; returns the old ones for {@link #restoreScale}. */
    double[] useScale() {
        double[] old = {d.s, d.x0, d.yTop, d.yBottom, d.fieldPx};
        double zs = d.s * ZOOM;
        d.s = zs;
        d.x0 = (box[0] + box[2]) / 2.0 - cxIn * zs;
        d.yBottom = (box[1] + box[3]) / 2.0 + cyIn * zs;
        d.fieldPx = d.f.model().size() * zs;
        d.yTop = d.yBottom - d.fieldPx;
        return old;
    }

    void restoreScale(double[] old) {
        d.s = old[0];
        d.x0 = old[1];
        d.yTop = old[2];
        d.yBottom = old[3];
        d.fieldPx = old[4];
    }

    /** Where the "x2" tag goes: the inset corner with the fewest lines and robots under it (a corner without a link wins a tie). */
    private double[] tagBox() {
        double[] old = useScale();
        PrintObstacles saved = d.obstacles;
        d.obstacles = new PrintObstacles(d);
        double wd = TextMetrics.width(TAG, PrintLabels.CUE_PX, true) + 8.0;
        double ht = TextMetrics.ascent(PrintLabels.CUE_PX) + TextMetrics.descent(PrintLabels.CUE_PX) + 4.0;
        double[] best = null;
        double bestCost = Double.MAX_VALUE;
        for (int k = 0; k < 4; k++) {
            double[] c = PxGeometry.corner(box, k);
            double x = k == 1 || k == 2 ? c[0] - 5.0 - wd : c[0] + 5.0;
            double y = k >= 2 ? c[1] - 5.0 - ht : c[1] + 5.0;
            double[] tried = {x, y, x + wd, y + ht};
            double[] pad = {x - 3.0, y - 3.0, x + wd + 3.0, y + ht + 3.0};
            double cost = 0.0;
            for (double[] seg : d.obstacles.routeLines) {
                cost += PxGeometry.segmentCrossesBox(seg, pad) ? 10.0 : 0.0;
            }
            for (double[][] robot : d.obstacles.robots) {
                cost += PxGeometry.boxHitsPolygon(pad, robot, 0.0) ? 10.0 : 0.0;
            }
            for (double[] l : links) {
                cost += Math.hypot(l[2] - c[0], l[3] - c[1]) < 1.0 ? 1.0 : 0.0;
            }
            if (cost < bestCost) {
                bestCost = cost;
                best = tried;
            }
        }
        d.obstacles = saved;
        restoreScale(old);
        return best;
    }

    /** A thin box on the crowded area, two thin lines to the inset, and the inset in a frame, tagged "x2". Nothing if none was planned. */
    void draw() {
        if (box == null) {
            return;
        }
        StringBuilder numbers = new StringBuilder();
        for (int i : new TreeSet<Integer>(steps)) {
            numbers.append(numbers.length() == 0 ? "" : " ").append(i + 1);
        }
        SvgWriter w = d.w;
        w.open("g", "id", "inset", "data-steps", numbers.toString());
        frame("inset-area", area, "none", P_BORDER, "1.4", "2");
        for (double[] l : links) {
            w.empty("line", "class", "inset-link", "x1", n(l[0]), "y1", n(l[1]), "x2", n(l[2]), "y2", n(l[3]), "stroke", P_NO_TIP,
                    "stroke-width", "1.2");
        }
        w.open("clipPath", "id", "inset-clip");
        frame(null, box, null, null, null, null);
        w.close("clipPath");
        frame("inset-back", box, HIGHLIGHT, null, null, null);
        w.open("g", "class", "inset-art", "clip-path", "url(#inset-clip)");
        w.raw(art());
        w.close("g");
        frame("inset-frame", box, "none", P_BORDER, "1.6", "3");
        tag = tagBox();
        w.open("g", "class", "label-backed inset-tag");
        frame("label-back", tag, HIGHLIGHT, null, null, "2");
        w.element("text", TAG, "class", "inset-zoom", "x", n(tag[0] + 4.0), "y", n(tag[1] + 2.0 + TextMetrics.ascent(PrintLabels.CUE_PX)),
                "font-family", FONT, "font-size", n(PrintLabels.CUE_PX), "font-weight", "bold", "fill", P_BORDER);
        w.close("g");
        w.close("g");
    }

    /** A rect over a box {x0, y0, x1, y1}; null attributes are left out. */
    private void frame(String cls, double[] b, String fill, String stroke, String width, String rx) {
        d.w.empty("rect", "class", cls, "x", n(b[0]), "y", n(b[1]), "width", n(b[2] - b[0]), "height", n(b[3] - b[1]), "fill", fill,
                "stroke", stroke, "stroke-width", width, "rx", rx);
    }

    /** The floor, field pieces and route at the inset's scale, as plain shapes (no ids, classes, tooltips or words). */
    private String art() {
        double[] old = useScale();
        SvgWriter page = d.w;
        d.w = new SvgWriter();
        d.inInset = true;
        d.field.tiles();
        d.w.empty("rect", "x", n(d.x0), "y", n(d.yTop), "width", n(d.fieldPx), "height", n(d.fieldPx), "fill", "none", "stroke", P_BORDER,
                "stroke-width", "2");
        d.field.shapes();
        d.field.partnerSpot();
        d.routeArt();
        String art = d.w.toString();
        d.w = page;
        d.inInset = false;
        restoreScale(old);
        // ids must be unique, and the classes and tooltips belong to the field's own copy
        return art.replaceAll("<title>[^<]*</title>\n?", "").replaceAll(" (id|class|data-[a-z-]+)=\"[^\"]*\"", "");
    }
}
