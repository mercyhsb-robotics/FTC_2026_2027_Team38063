package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/** Print: places and draws every step number: on or beside its leg or robot, clear of other numbers, labels and robots. */
final class PrintBadges {
    private static final double RADIUS_PX = 13.0;
    /** Space kept free (px) around a step number circle (about 2 pt is 5 px). */
    private static final double GAP_PX = 9.0;
    /** Longest free leader line (px, about 0.6 in printed); longer ones cost more. */
    private static final double LEADER_MAX_PX = 96.0;
    /** Digit size (px): one digit, and two digits a little smaller so 10-14 fit the same circle. */
    private static final double FONT_PX = 18.0;
    private static final double FONT_2_PX = 15.0;

    private final PrintDrawing d;
    /** The step number circles {x, y, anchorX, anchorY}, by step index. */
    private final List<double[]> placed = new ArrayList<double[]>();
    /** Where numbers may go: the field, or the inset. */
    private double[] area;

    PrintBadges(PrintDrawing d) {
        this.d = d;
    }

    private void placeAll() {
        for (int i = 0; i < d.drawn.size(); i++) {
            placed.add(null);
        }
        area = new double[] {d.x0, d.yTop, d.x0 + d.fieldPx, d.yBottom};
        place(false);
        if (d.inset.box != null) {
            // the crowded steps: in the inset, with the route drawn bigger there
            double[] old = d.inset.useScale();
            PrintObstacles field = d.obstacles;
            d.obstacles = new PrintObstacles(d);
            d.obstacles.textBoxes.add(d.inset.tag);     // numbers keep off the "x2" tag
            area = d.inset.box;
            place(true);
            d.obstacles = field;
            d.inset.restoreScale(old);
        }
    }

    /** Places the step numbers in the inset ({@code inInset}) or the others. */
    private void place(boolean inInset) {
        for (RouteAnalysis.StepInfo info : d.drawn) {
            if (d.inset.steps.contains(info.index) == inInset) {
                placed.set(info.index, best(info, Double.MAX_VALUE));
            }
        }
        // a few passes: a number placed early may block a later one, so each that still collides looks again with all others placed
        for (int pass = 0; pass < 3; pass++) {
            for (RouteAnalysis.StepInfo info : d.drawn) {
                if (d.inset.steps.contains(info.index) != inInset) {
                    continue;
                }
                double[] now = placed.get(info.index);
                placed.set(info.index, null);
                double nowCost = cost(now, info.index);
                double[] better = nowCost > 0.0 ? best(info, nowCost) : null;
                placed.set(info.index, better != null ? better : now);
            }
        }
    }
    /** The cheapest place for a step number, or null if none costs less than {@code limit}. */
    private double[] best(RouteAnalysis.StepInfo info, double limit) {
        double[] best = null;
        double bestCost = limit;
        for (double[] c : candidates(info)) {
            double cost = cost(c, info.index);
            if (cost < bestCost) {
                best = c;
                bestCost = cost;
                if (cost == 0.0) {
                    break;
                }
            }
        }
        return best;
    }

    /** Candidate places {x, y, anchorX, anchorY}, best first: along the leg, beside it, then rings around the anchor. */
    List<double[]> candidates(RouteAnalysis.StepInfo info) {
        List<double[]> out = new ArrayList<double[]>();
        double r = RADIUS_PX;
        double[] anchor = d.badgeAnchor(info);
        if (info.path != null && info.path.length() > 1.0) {
            double length = info.path.length();
            double[] fractions = {0.5, 0.42, 0.58, 0.34, 0.66, 0.26, 0.74, 0.18, 0.82};
            double[] offsets = {0.0, r + 7.0, -(r + 7.0), 2.0 * r + 14.0, -(2.0 * r + 14.0)};
            for (double off : offsets) {
                for (double fr : fractions) {
                    Point2 p = info.path.pointAt(length * fr);
                    Point2 p0 = info.path.pointAt(Math.max(0.0, length * fr - 0.5));
                    Point2 p1 = info.path.pointAt(Math.min(length, length * fr + 0.5));
                    double tx = d.sx(p1.x) - d.sx(p0.x);
                    double ty = d.sy(p1.y) - d.sy(p0.y);
                    double norm = Math.hypot(tx, ty);
                    if (norm < 1e-9) {
                        continue;
                    }
                    double px = d.sx(p.x);
                    double py = d.sy(p.y);
                    out.add(new double[] {px - ty / norm * off, py + tx / norm * off, px, py});
                }
            }
        }
        if (info.step.kind() == StepKind.SHOOT) {
            // a shot: on its own dashed shot line first (in black and white the dashed line is what says "shot"), not past its middle
            for (double[] shot : d.obstacles.shotLines) {
                if ((int) shot[4] != info.index) {
                    continue;
                }
                for (double fr : new double[] {0.45, 0.35, 0.55, 0.28, 0.62}) {
                    double px = shot[0] + (shot[2] - shot[0]) * fr;
                    double py = shot[1] + (shot[3] - shot[1]) * fr;
                    out.add(new double[] {px, py, px, py});
                }
            }
        }
        // rings, the first direction toward the middle of the field (away from the walls)
        double base = Math.atan2(d.sy(d.f.model().center()) - anchor[1], d.sx(d.f.model().center()) - anchor[0]);
        for (double rad = 0.0; rad <= 320.0; rad += 6.0) {
            int slots = rad == 0.0 ? 1 : 24;
            for (int k = 0; k < slots; k++) {
                int step = (k + 1) / 2 * (k % 2 == 1 ? 1 : -1);
                double angle = base + Math.toRadians(15.0 * step);
                out.add(new double[] {anchor[0] + rad * Math.cos(angle), anchor[1] + rad * Math.sin(angle), anchor[0], anchor[1]});
            }
        }
        return out;
    }

    private boolean needsLeader(double[] c) {
        return Math.hypot(c[0] - c[2], c[1] - c[3]) > RADIUS_PX + 10.0;
    }

    /** True if two leaders run within 8 px of each other (from the same point: less than 20 deg apart). */
    static boolean leadersTouch(double[] p, double[] q) {
        if (Math.hypot(p[2] - q[2], p[3] - q[3]) < 3.0) {
            double turn = Math.atan2(p[1] - p[3], p[0] - p[2]) - Math.atan2(q[1] - q[3], q[0] - q[2]);
            return Math.abs(Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn)))) < 20.0;
        }
        double near = Math.min(Math.min(PxGeometry.segmentDistance(p[0], p[1], q[0], q[1], q[2], q[3]), PxGeometry.segmentDistance(p[2], p[3], q[0], q[1], q[2], q[3])),
                Math.min(PxGeometry.segmentDistance(q[0], q[1], p[0], p[1], p[2], p[3]), PxGeometry.segmentDistance(q[2], q[3], p[0], p[1], p[2], p[3])));
        return near < 8.0;
    }

    /** True if two steps are the same step, or shots from the same spot to the same cell. */
    boolean sameShotLine(int p, int q) {
        if (p == q) {
            return true;
        }
        double[] a = null;
        double[] b = null;
        for (double[] shot : d.obstacles.shotLines) {
            a = (int) shot[4] == p ? shot : a;
            b = (int) shot[4] == q ? shot : b;
        }
        return a != null && b != null && Math.hypot(a[0] - b[0], a[1] - b[1]) < 1.0 && Math.hypot(a[2] - b[2], a[3] - b[3]) < 1.0;
    }

    /** How badly a step number at {@code c} collides (0 = free). */
    double cost(double[] c, int step) {
        double r = RADIUS_PX;
        double gap = GAP_PX;
        double cost = 0.0;
        if (c[0] < area[0] + r + 4 || c[0] > area[2] - r - 4 || c[1] < area[1] + r + 4 || c[1] > area[3] - r - 4) {
            cost += 10000.0;
        }
        if (d.inset.box != null && !d.inset.steps.contains(step)) {
            if (PxGeometry.distanceToBox(c[0], c[1], d.inset.box) < r + gap) {
                cost += 10000.0;  // never on the inset
            }
            if (PxGeometry.distanceToBox(c[0], c[1], d.inset.area) < r + 2.0) {
                cost += 300.0;    // on the area the inset shows bigger
            }
            if (needsLeader(c) && PxGeometry.segmentHitsBox(c[0], c[1], c[2], c[3], d.inset.box)) {
                cost += 400.0;    // a leader line across the inset
            }
        }
        boolean leader = needsLeader(c);
        double leaderLength = Math.hypot(c[0] - c[2], c[1] - c[3]);
        if (leaderLength > LEADER_MAX_PX) {
            cost += 150.0 + (leaderLength - LEADER_MAX_PX) * 3.0;     // a long leader is hard to follow
        }
        double[] prev = step > 0 && step - 1 < placed.size() ? placed.get(step - 1) : null;
        if (prev != null) {
            // two numbers side by side read left to right in step order
            if (Math.hypot(prev[0] - c[0], prev[1] - c[1]) < 4.5 * r && Math.abs(prev[1] - c[1]) < r && c[0] < prev[0]) {
                cost += 35.0;
            }
        }
        for (int k = 0; k < placed.size(); k++) {
            double[] b = placed.get(k);
            if (k == step || b == null) {
                continue;     // itself, or not placed yet
            }
            double apart = Math.hypot(b[0] - c[0], b[1] - c[1]);
            if (apart < 2.0 * r + gap) {
                cost += 1000.0;
            } else if (apart < 4.0 * r) {
                cost += 12.0;     // close beside another number: still readable, but slow to match
            }
            if (leader && needsLeader(b) && PxGeometry.segmentsCross(c[0], c[1], c[2], c[3], b[0], b[1], b[2], b[3])) {
                cost += 400.0;    // leader lines that cross
            }
            if (needsLeader(b) && PxGeometry.segmentDistance(c[0], c[1], b[0], b[1], b[2], b[3]) < r + 2.0) {
                cost += 300.0;    // sits on another number's leader line
            }
            if (leader && PxGeometry.segmentDistance(b[0], b[1], c[0], c[1], c[2], c[3]) < r + 2.0) {
                cost += 300.0;    // its leader line runs under another number
            }
            if (leader && needsLeader(b) && leadersTouch(c, b)) {
                cost += 300.0;    // two leader lines run on top of each other (reads as one line)
            }
        }
        for (double[] stand : d.obstacles.shotStands) {
            if ((int) stand[2] != step && Math.hypot(c[0] - stand[0], c[1] - stand[1]) < r + 4.0) {
                cost += 200.0;    // hides where the robot stands to shoot
            }
        }
        for (double[] t : d.obstacles.textBoxes) {
            if (PxGeometry.distanceToBox(c[0], c[1], t) < r + gap) {
                cost += 500.0;
            }
            if (leader && PxGeometry.segmentHitsBox(c[0], c[1], c[2], c[3], t)) {
                cost += 20.0;
            }
        }
        for (double[][] robot : d.obstacles.robots) {
            if (PxGeometry.distanceToPolygon(c[0], c[1], robot) < r + gap + 2.0) {
                cost += 1000.0;   // never on a robot
            }
            if (leader && PxGeometry.leaderCrossesRobot(c, robot)) {
                cost += 40.0;
            }
        }
        for (PrintObstacles.Piece piece : d.obstacles.pieces) {
            String owner = piece.owner;
            if ((owner.startsWith("flower") || owner.startsWith("garden") || owner.startsWith("zone"))
                    && PxGeometry.distanceToBox(c[0], c[1], piece.box) < r + gap) {
                cost += 150.0;    // covers a FLOWER, a GARDEN or a LOADING ZONE
            }
        }
        // one cost per other step whose line runs under the number (a curved leg is many short segments)
        Set<Integer> under = new HashSet<Integer>();
        for (double[] seg : d.obstacles.routeLines) {
            double dist = PxGeometry.segmentDistance(c[0], c[1], seg[0], seg[1], seg[2], seg[3]);
            if ((int) seg[4] != step && dist < r + 2.0 && !sameShotLine(step, (int) seg[4])) {
                under.add((int) seg[4]);
            }
        }
        cost += 80.0 * under.size();
        for (double[] shot : d.obstacles.shotLines) {
            boolean own = sameShotLine(step, (int) shot[4]) && Math.hypot(c[0] - c[2], c[1] - c[3]) < 1.0;     // a shot's number ON its own shot line
            if (!own && PxGeometry.segmentDistance(c[0], c[1], shot[0], shot[1], shot[2], shot[3]) < r + 6.0) {
                cost += 30.0;     // a shot line through the number, even its own
            }
        }
        for (double[] end : d.obstacles.legEnds) {
            if ((int) end[2] != step && Math.hypot(c[0] - end[0], c[1] - end[1]) < r + 9.0) {
                cost += 80.0;     // on another leg's arrowhead
            }
        }
        for (double[] ring : d.obstacles.rings) {
            double fromMiddle = Math.hypot(c[0] - ring[0], c[1] - ring[1]);
            if ((int) ring[3] != step && Math.abs(fromMiddle - ring[2]) < r + 1.0) {
                cost += 80.0;     // sits on another step's ring
            } else if ((int) ring[3] != step && fromMiddle < ring[2]) {
                cost += 60.0;     // inside another step's ring (reads as part of that pick-up)
            }
        }
        // a little cost for distance, so of two bad places the nearer one wins
        return cost == 0.0 ? 0.0 : cost + Math.hypot(c[0] - c[2], c[1] - c[3]) * 0.01;
    }

    /** Places the numbers and draws them: the step's color (as in the step list), a leader line when it had to move away. */
    void draw() {
        placeAll();
        double r = RADIUS_PX;
        SvgWriter w = d.w;
        w.open("g", "id", "badges");
        for (RouteAnalysis.StepInfo info : d.drawn) {
            double[] p = placed.get(info.index);
            RouteStepList.Line line = d.steps.lines().get(info.index);
            w.open("g", "class", "badge", "data-step", Integer.toString(info.index + 1), "data-kind", info.step.kind().name());
            w.element("title", line.number + ": " + line.fullText());
            String kc = RouteSvgRenderer.kindColor(info.step.kind(), d.isFlower(info));
            boolean leader = needsLeader(p);
            if (leader) {
                double dx = p[2] - p[0];
                double dy = p[3] - p[1];
                double length = Math.hypot(dx, dy);
                w.empty("line", "class", "leader", "x1", n(p[0] + dx / length * r), "y1", n(p[1] + dy / length * r), "x2", n(p[2]), "y2", n(p[3]),
                        "stroke", kc, "stroke-width", "1.4");
            }
            w.empty("circle", "cx", n(p[0]), "cy", n(p[1]), "r", n(r), "fill", kc, "stroke", "#ffffff", "stroke-width", "1.8");
            String number = Integer.toString(info.index + 1);
            double font = number.length() > 1 ? FONT_2_PX : FONT_PX;
            w.element("text", number, "x", n(p[0]), "y", n(p[1] + 0.36 * font), "font-family", FONT,
                    "font-size", n(font), "font-weight", "bold", "text-anchor", "middle", "fill", "#ffffff");
            if (leader) {
                w.empty("circle", "class", "leader-dot", "cx", n(p[2]), "cy", n(p[3]), "r", "2.6", "fill", kc);
            }
            w.close("g");
        }
        w.close("g");
    }
}
