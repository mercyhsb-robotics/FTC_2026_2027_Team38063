package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** Print: the words on the field, and where the "UP after the tip" cell labels go. */
final class PrintLabels {
    static final double CUE_PX = 21.0;

    private final PrintDrawing d;
    /** Cell labels to draw over the route: {x, first baseline, second baseline, color}. */
    private final List<Object[]> cues = new ArrayList<Object[]>();

    PrintLabels(PrintDrawing d) {
        this.d = d;
    }
    /** A print text: always carries its own font (some viewers do not pass the root font down). */
    static void text(SvgWriter w, String cls, String id, String text, double x, double y, double size, boolean bold, String anchor,
                     String fill, double spacing, boolean rotated) {
        String transform = null;
        double ty = y;
        if (rotated) {
            // (x, y) is the middle of the line; the text is turned to read bottom to top
            ty = y + 0.29 * size;
            transform = "rotate(-90 " + n(x) + " " + n(y) + ")";
        }
        w.element("text", text, "class", cls, "id", id, "x", n(x), "y", n(ty), "font-family", FONT, "font-size", n(size),
                "font-weight", bold ? "bold" : null, "text-anchor", "start".equals(anchor) ? null : anchor, "fill", fill,
                "letter-spacing", spacing > 0.0 ? n(spacing) : null, "transform", transform);
    }

    /** The box of a text; rotated text gives its middle in (x, y). */
    private static double[] box(String text, double x, double y, String anchor, double size, boolean bold, boolean rotated, double spacing) {
        double wd = TextMetrics.width(text, size, bold, spacing);
        if (rotated) {
            double half = 0.51 * size;
            return new double[] {x - half, y - wd / 2.0, x + half, y + wd / 2.0};
        }
        double left = "middle".equals(anchor) ? x - wd / 2.0 : "end".equals(anchor) ? x - wd : x;
        return new double[] {left, y - TextMetrics.ascent(size), left + wd, y + TextMetrics.descent(size)};
    }

    /** A label with one fixed place; step numbers keep off it. */
    void fixed(String cls, String id, String text, double x, double y, double size, boolean bold, String anchor, String fill,
               double spacing, boolean rotated) {
        d.obstacles.textBoxes.add(box(text, x, y, anchor, size, bold, rotated, spacing));
        text(d.w, cls, id, text, x, y, size, bold, anchor, fill, spacing, rotated);
    }

    private static double[] cueBox(String text, double cx, double base) {
        return box(text, cx, base, "middle", CUE_PX, true, false, 0.0);
    }

    /**
     * "UP after / the tip" inside a cell (px top and bottom): in the middle, or nearer the HIVE middle or the opening, whichever is
     * clearest of robots, route lines, rings and other words.
     */
    void upAfterTip(String owner, double cx, double top, double bottom, boolean innerOnTop, String color) {
        double gap = 4.0;
        double block = 2.0 * CUE_PX + gap + 2.0;
        double middleTop = (top + bottom) / 2.0 - block / 2.0;
        double innerTop = innerOnTop ? top + 6.0 : bottom - 6.0 - block;
        double outerTop = innerOnTop ? bottom - 6.0 - block : top + 6.0;
        double best = 0.0;
        double bestCost = Double.MAX_VALUE;
        for (double t : new double[] {middleTop, innerTop, outerTop}) {
            double base = t + TextMetrics.ascent(CUE_PX);
            double cost = cost(cueBox("UP after", cx, base), owner) + cost(cueBox("the tip", cx, base + gap + CUE_PX), owner);
            if (cost < bestCost) {
                best = base;
                bestCost = cost;
                if (cost == 0.0) {
                    break;
                }
            }
        }
        d.obstacles.textBoxes.add(cueBox("UP after", cx, best));
        d.obstacles.textBoxes.add(cueBox("the tip", cx, best + gap + CUE_PX));
        cues.add(new Object[] {cx, best, best + gap + CUE_PX, color});
    }

    /** How badly one line of a cell label collides (0 = free). */
    private double cost(double[] b, String owner) {
        double cost = 0.0;
        if (b[0] < d.x0 + 3 || b[2] > d.x0 + d.fieldPx - 3 || b[1] < d.yTop + 3 || b[3] > d.yBottom - 3) {
            cost += 1000.0;
        }
        PrintObstacles o = d.obstacles;
        for (double[][] robot : o.robots) {
            if (PxGeometry.boxHitsPolygon(b, robot, 4.0)) {
                cost += 600.0;     // a label on a robot reads as its name
            }
        }
        for (double[] t : o.textBoxes) {
            if (PxGeometry.boxesOverlap(b, t, 2.0)) {
                cost += 200.0;
            }
        }
        for (PrintObstacles.Piece piece : o.pieces) {
            double[] sb = piece.box;
            boolean own = piece.owner.equals(owner) || piece.owner.equals("feet");     // a cell label may touch the legs
            if (!own && PxGeometry.boxesOverlap(b, sb, 1.0)) {
                cost += 50.0;
            } else if (piece.owner.equals(owner) && PxGeometry.boxesOverlap(b, sb, 0.0)
                    && !(b[0] >= sb[0] && b[2] <= sb[2] && b[1] >= sb[1] && b[3] <= sb[3])) {
                cost += 30.0;     // its own label half in, half out of the box
            }
        }
        double[] padded = {b[0] - 2.0, b[1] - 2.0, b[2] + 2.0, b[3] + 2.0};
        // one cost per step whose line crosses the label (a curved leg is many short segments)
        Set<Integer> crossed = new HashSet<Integer>();
        for (double[] seg : o.routeLines) {
            if (!crossed.contains((int) seg[4]) && PxGeometry.segmentHitsBox(seg[0], seg[1], seg[2], seg[3], padded)) {
                crossed.add((int) seg[4]);
            }
        }
        cost += 60.0 * crossed.size();
        for (double[] ring : o.rings) {
            if (PxGeometry.ringHitsBox(ring, padded)) {
                cost += 150.0;
            }
        }
        return cost;
    }

    /** Cell labels over the route: a white box behind each line, then each word once (so text copied from a PDF reads right). */
    void drawCellLabels() {
        SvgWriter w = d.w;
        for (Object[] cue : cues) {
            double cx = (Double) cue[0];
            double[] bases = {(Double) cue[1], (Double) cue[2]};
            String[] words = {"UP after", "the tip"};
            w.open("g", "class", "label-backed");
            for (int i = 0; i < 2; i++) {
                double[] b = cueBox(words[i], cx, bases[i]);
                w.empty("rect", "class", "label-back", "x", n(b[0] - 2.0), "y", n(b[1] - 1.0), "width", n(b[2] - b[0] + 4.0), "height",
                        n(b[3] - b[1] + 2.0), "fill", HIGHLIGHT, "rx", "2");
            }
            for (int i = 0; i < 2; i++) {
                text(w, "cell-label", null, words[i], cx, bases[i], CUE_PX, true, "middle", (String) cue[3], 0.0, false);
            }
            w.close("g");
        }
    }
}
