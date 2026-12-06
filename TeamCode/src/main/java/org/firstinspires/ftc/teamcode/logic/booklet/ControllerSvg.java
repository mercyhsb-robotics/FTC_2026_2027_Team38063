package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Control;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Phase;
import org.firstinspires.ftc.teamcode.logic.render.TextMetrics;

/**
 * Draws an Xbox controller (front view, with the bumpers and triggers on top) and a callout box for every control a gamepad uses
 * in one TeleOp, from {@link ControllerBindings}, in the booklet colors (Roboto; ink and light blue controls, gray callouts, blue
 * leader lines). Controls the gamepad does not use are drawn with a thin gray outline and gray labels.
 * Each callout line names the control (bold), how to use it and what it does.
 */
public final class ControllerSvg {
    /** Width (px) of the drawing; the height depends on the callouts. */
    public static final double WIDTH = 1200.0;
    /** Callout text size (px): 16 px is about 9.8 pt when the drawing is printed 10.2 in wide. */
    static final double FONT_PX = 16.0;
    private static final double LINE_PX = 19.5;
    private static final double BOX_PAD = 8.0;
    private static final double ITEM_GAP = 5.0;
    private static final double BOX_GAP = 12.0;
    private static final String FONT = "Roboto, Helvetica, Arial, sans-serif";
    /** Body text (callout words). */
    private static final String INK = DriveTeamBooklet.INK;
    /** Control names and the outline of a used control. */
    private static final String USED_INK = DriveTeamBooklet.INK;
    /** Fill of a used control: light blue. */
    private static final String USED_FILL = DriveTeamBooklet.ACCENT_TINT;
    /** Callout box fill. */
    private static final String CALLOUT_FILL = DriveTeamBooklet.SURFACE;
    /** Leader lines and dots (never text). */
    private static final String LEADER = DriveTeamBooklet.ACCENT_DEEP;
    /** The controller body outline (lines only). */
    private static final String BODY_LINE = DriveTeamBooklet.MUTED;
    /** Outline of a control the gamepad does not use. */
    private static final String UNUSED = "#D1D5DB";
    /** Words on a control the gamepad does not use: plain gray. */
    private static final String UNUSED_TEXT = DriveTeamBooklet.MUTED;
    /** The controller is drawn this much smaller than its plan (around its top middle), so the callout boxes stay clear of its outline. */
    private static final double SCALE = 0.83;
    private static final double MID_X = 600.0;
    private static final String BODY_FILL = "#FFFFFF";

    /** Lowest point of the controller body below {@link #TOP} (px): the bottom of the grips. */
    private static final double BODY_BOTTOM = 386.0;
    /** Top of the controller body (px); everything of the controller is drawn relative to it. */
    private static final double TOP = 205.0;
    /** Left and right callout columns (px) and the top-middle boxes. */
    private static final double LEFT_X0 = 12.0;
    private static final double LEFT_X1 = 338.0;
    private static final double RIGHT_X0 = 862.0;
    private static final double RIGHT_X1 = 1188.0;
    private static final double MID_LEFT_X0 = 352.0;
    private static final double MID_LEFT_X1 = 592.0;
    private static final double MID_RIGHT_X0 = 608.0;
    private static final double MID_RIGHT_X1 = 848.0;

    private ControllerSvg() {
    }

    /** Where a callout box goes. */
    private enum Column {
        LEFT, RIGHT, MID_LEFT, MID_RIGHT
    }

    /** A group of controls that share one callout box, with the point its leader line starts from. */
    private enum Group {
        LT(Column.LEFT, 408, TOP - 64, Control.LEFT_TRIGGER),
        LB(Column.LEFT, 376, TOP - 18, Control.LEFT_BUMPER),
        LEFT_STICK(Column.LEFT, 407, TOP + 95, Control.LEFT_STICK, Control.LEFT_STICK_BUTTON),
        DPAD(Column.LEFT, 483, TOP + 185, Control.DPAD_UP, Control.DPAD_DOWN, Control.DPAD_LEFT, Control.DPAD_RIGHT),
        RT(Column.RIGHT, 792, TOP - 64, Control.RIGHT_TRIGGER),
        RB(Column.RIGHT, 824, TOP - 18, Control.RIGHT_BUMPER),
        FACE(Column.RIGHT, 813, TOP + 95, Control.Y, Control.B, Control.A, Control.X),
        RIGHT_STICK(Column.RIGHT, 708, TOP + 185, Control.RIGHT_STICK_X, Control.RIGHT_STICK_BUTTON),
        VIEW(Column.MID_LEFT, 555, TOP + 86, Control.BACK),
        MENU(Column.MID_RIGHT, 645, TOP + 86, Control.START, Control.GUIDE);

        final Column column;
        final double ax;
        final double ay;
        final List<Control> controls;

        Group(Column column, double ax, double ay, Control... controls) {
            this.column = column;
            // the plan point, moved with the smaller controller drawing
            this.ax = MID_X + (ax - MID_X) * SCALE;
            this.ay = TOP + (ay - TOP) * SCALE;
            this.controls = Collections.unmodifiableList(Arrays.asList(controls));
        }
    }

    /** One callout box being laid out. */
    private static final class Box {
        final Group group;
        final List<List<Span[]>> items = new ArrayList<List<Span[]>>();   // item -> lines -> spans
        double x0;
        double x1;
        double top;
        double height;

        Box(Group group) {
            this.group = group;
        }

        int lineCount() {
            int n = 0;
            for (List<Span[]> item : items) {
                n += item.size();
            }
            return n;
        }
    }

    /** A run of text on one line, bold or not. */
    private static final class Span {
        final String text;
        final boolean bold;

        Span(String text, boolean bold) {
            this.text = text;
            this.bold = bold;
        }
    }

    /** The drawing for gamepad {@code pad} (1 or 2) of {@code opMode}; {@code title} is printed top left (null = none). */
    public static String draw(OpMode opMode, int pad, String title) {
        return draw(ControllerBindings.forPad(opMode, pad), title);
    }

    /** The drawing with a callout for every row in {@code bindings}. */
    public static String draw(List<Binding> bindings, String title) {
        Set<Control> used = EnumSet.noneOf(Control.class);
        for (Binding b : bindings) {
            used.add(b.control);
        }
        List<Box> boxes = new ArrayList<Box>();
        for (Group g : Group.values()) {
            Box box = box(g, bindings);
            if (box != null) {
                boxes.add(box);
            }
        }
        double bottom = Math.max(TOP + BODY_BOTTOM * SCALE, layout(boxes)) + 8.0;
        // crop the empty band above the drawing (no title, no middle boxes)
        double top = TOP - 88.0;
        for (Box b : boxes) {
            top = Math.min(top, b.top);
        }
        top = title != null ? 0.0 : Math.max(0.0, top - 8.0);
        double height = bottom - top;
        // crop the empty side too (a gamepad with callouts on one side only): the drawing and its callouts sit centered on the page
        double left = MID_X - 300.0 * SCALE;
        double right = MID_X + 300.0 * SCALE;
        for (Box b : boxes) {
            left = Math.min(left, b.x0);
            right = Math.max(right, b.x1);
        }
        left = title != null ? 0.0 : Math.max(0.0, left - 12.0);
        double width = Math.min(WIDTH, right + 12.0) - left;

        StringBuilder s = new StringBuilder(24 * 1024);
        s.append("<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"").append(n(left)).append(' ').append(n(top)).append(' ').append(n(width))
                .append(' ').append(n(height)).append("\" width=\"").append(n(width)).append("\" height=\"").append(n(height))
                .append("\" font-family=\"").append(FONT).append("\" data-style=\"controller\" role=\"img\">\n");
        s.append("<title>").append(esc(title == null ? "Gamepad buttons" : title)).append("</title>\n");
        s.append("<rect x=\"").append(n(left)).append("\" y=\"").append(n(top)).append("\" width=\"").append(n(width)).append("\" height=\"")
                .append(n(height)).append("\" fill=\"#FFFFFF\"/>\n");
        if (title != null) {
            text(s, LEFT_X0, 30, title, 22, true, "start", "title", USED_INK);
        }
        controller(s, used);
        for (Box box : boxes) {
            leader(s, box);
        }
        for (Box box : boxes) {
            callout(s, box);
        }
        s.append("</svg>\n");
        return s.toString();
    }

    /** The control names of every callout, in drawing order (for tests: each row of the table must have one). */
    static List<String> calloutKeys(List<Binding> bindings) {
        List<String> keys = new ArrayList<String>();
        for (Group g : Group.values()) {
            for (Binding b : rowsOf(g, bindings)) {
                keys.add(key(b));
            }
        }
        return keys;
    }

    /** "PLAY:RT", "INIT:D-pad up": one per table row. */
    static String key(Binding b) {
        return b.phase + ":" + b.control.shortName;
    }

    // ------------------------------------------------------------------------------------------------ callouts

    /** The rows of a group, in its control order, PLAY before INIT. */
    private static List<Binding> rowsOf(Group g, List<Binding> bindings) {
        List<Binding> rows = new ArrayList<Binding>();
        for (Phase phase : new Phase[] {Phase.PLAY, Phase.INIT}) {
            for (Control c : g.controls) {
                for (Binding b : bindings) {
                    if (b.control == c && b.phase == phase) {
                        rows.add(b);
                    }
                }
            }
        }
        return rows;
    }

    private static Box box(Group g, List<Binding> bindings) {
        List<Binding> rows = rowsOf(g, bindings);
        if (rows.isEmpty()) {
            return null;
        }
        Box box = new Box(g);
        switch (g.column) {
            case LEFT:
                box.x0 = LEFT_X0;
                box.x1 = LEFT_X1;
                break;
            case RIGHT:
                box.x0 = RIGHT_X0;
                box.x1 = RIGHT_X1;
                break;
            case MID_LEFT:
                box.x0 = MID_LEFT_X0;
                box.x1 = MID_LEFT_X1;
                break;
            default:
                box.x0 = MID_RIGHT_X0;
                box.x1 = MID_RIGHT_X1;
                break;
        }
        double textWidth = box.x1 - box.x0 - 2 * BOX_PAD;
        for (Binding b : rows) {
            String head = b.control.shortName + (b.phase == Phase.INIT ? " (INIT, " + b.mode.word + ")" : " (" + b.mode.word + ")");
            box.items.add(wrap(head + ":", b.action, textWidth));
        }
        box.height = 2 * BOX_PAD + box.lineCount() * LINE_PX + (box.items.size() - 1) * ITEM_GAP;
        return box;
    }

    /** Wraps a bold head and a plain text into lines no wider than {@code width}; later lines are indented a little. */
    private static List<Span[]> wrap(String head, String text, double width) {
        List<Span[]> lines = new ArrayList<Span[]>();
        double indent = 12.0;
        double headW = TextMetrics.width(head + " ", FONT_PX, true);
        String[] words = text.split(" ");
        StringBuilder line = new StringBuilder();
        double avail = width - headW;
        boolean first = true;
        for (String w : words) {
            String trial = line.length() == 0 ? w : line + " " + w;
            if (TextMetrics.width(trial, FONT_PX, false) > avail && line.length() > 0) {
                lines.add(first ? new Span[] {new Span(head + " ", true), new Span(line.toString(), false)}
                        : new Span[] {new Span(line.toString(), false)});
                first = false;
                line = new StringBuilder(w);
                avail = width - indent;
            } else {
                line = new StringBuilder(trial);
            }
        }
        lines.add(first ? new Span[] {new Span(head + " ", true), new Span(line.toString(), false)}
                : new Span[] {new Span(line.toString(), false)});
        return lines;
    }

    /** Places the boxes: side columns near their leader point without overlap, the middle ones above the controller. Returns the lowest edge. */
    private static double layout(List<Box> boxes) {
        double bottom = 0;
        for (Column col : new Column[] {Column.LEFT, Column.RIGHT}) {
            List<Box> list = new ArrayList<Box>();
            for (Box b : boxes) {
                if (b.group.column == col) {
                    list.add(b);
                }
            }
            Collections.sort(list, new Comparator<Box>() {
                @Override
                public int compare(Box a, Box b) {
                    return Double.compare(a.group.ay, b.group.ay);
                }
            });
            double next = 50.0;
            for (Box b : list) {
                double want = b.group.ay - Math.min(b.height / 2.0, BOX_PAD + LINE_PX / 2.0 + 2.0);
                b.top = Math.max(want, next);
                next = b.top + b.height + BOX_GAP;
            }
            if (!list.isEmpty()) {
                bottom = Math.max(bottom, list.get(list.size() - 1).top + list.get(list.size() - 1).height);
            }
        }
        for (Box b : boxes) {
            if (b.group.column == Column.MID_LEFT || b.group.column == Column.MID_RIGHT) {
                b.top = TOP - 112.0 - b.height;       // above the triggers' height, below the title line
                if (b.top < 44.0) {
                    b.top = 44.0;
                }
            }
        }
        return bottom;
    }

    private static void callout(StringBuilder s, Box box) {
        s.append("<g class=\"callout\" data-group=\"").append(box.group.name().toLowerCase(Locale.ROOT)).append("\">\n");
        s.append("<rect x=\"").append(n(box.x0)).append("\" y=\"").append(n(box.top)).append("\" width=\"").append(n(box.x1 - box.x0))
                .append("\" height=\"").append(n(box.height)).append("\" rx=\"8\" fill=\"").append(CALLOUT_FILL).append("\"/>\n");
        double y = box.top + BOX_PAD + TextMetrics.ascent(FONT_PX) + 1.0;
        for (List<Span[]> item : box.items) {
            boolean first = true;
            for (Span[] line : item) {
                double x = box.x0 + BOX_PAD + (first ? 0 : 12.0);
                s.append("<text x=\"").append(n(x)).append("\" y=\"").append(n(y)).append("\" font-family=\"").append(FONT)
                        .append("\" font-size=\"").append(n(FONT_PX)).append("\" fill=\"").append(INK).append("\">");
                for (Span sp : line) {
                    s.append(sp.bold ? "<tspan font-weight=\"bold\" fill=\"" + USED_INK + "\">" : "<tspan>").append(esc(sp.text)).append("</tspan>");
                }
                s.append("</text>\n");
                y += LINE_PX;
                first = false;
            }
            y += ITEM_GAP;
        }
        s.append("</g>\n");
    }

    /** A dot on the control and a line to the box edge (straight across when the box is level with the dot). */
    private static void leader(StringBuilder s, Box box) {
        Group g = box.group;
        double ex;
        double ey;
        if (g.column == Column.LEFT || g.column == Column.RIGHT) {
            ex = g.column == Column.LEFT ? box.x1 : box.x0;
            ey = Math.max(box.top + 12.0, Math.min(box.top + box.height - 12.0, g.ay));
        } else {
            ex = g.ax;
            ey = box.top + box.height;
        }
        if (g == Group.FACE && box.items.size() > 1) {
            // one callout for several face buttons: a ring around all four, the leader starts on the ring (not on one button)
            s.append("<circle class=\"face-ring\" cx=\"").append(n(MID_X + (755 - MID_X) * SCALE)).append("\" cy=\"").append(n(TOP + 95 * SCALE))
                    .append("\" r=\"").append(n(58 * SCALE)).append("\" fill=\"none\" stroke=\"").append(LEADER).append("\" stroke-width=\"1.6\"/>\n");
        }
        s.append("<line class=\"leader\" x1=\"").append(n(g.ax)).append("\" y1=\"").append(n(g.ay)).append("\" x2=\"").append(n(ex))
                .append("\" y2=\"").append(n(ey)).append("\" stroke=\"").append(LEADER).append("\" stroke-width=\"1.6\"/>\n");
        s.append("<circle cx=\"").append(n(g.ax)).append("\" cy=\"").append(n(g.ay)).append("\" r=\"4.5\" fill=\"").append(LEADER).append("\"/>\n");
    }

    // ------------------------------------------------------------------------------------------------ the controller

    private static void controller(StringBuilder s, Set<Control> used) {
        s.append("<g id=\"controller\" transform=\"translate(").append(n(MID_X)).append(' ').append(n(TOP)).append(") scale(").append(n(SCALE))
                .append(") translate(").append(n(-MID_X)).append(" 0)\">\n");
        // triggers and bumpers behind the body
        shoulder(s, 405, -88, 100, 48, 20, "LT", used.contains(Control.LEFT_TRIGGER));
        shoulder(s, 695, -88, 100, 48, 20, "RT", used.contains(Control.RIGHT_TRIGGER));
        shoulder(s, 372, -32, 152, 28, 13, "LB", used.contains(Control.LEFT_BUMPER));
        shoulder(s, 676, -32, 152, 28, 13, "RB", used.contains(Control.RIGHT_BUMPER));
        // body
        s.append("<path d=\"M 455 0 C 520 -12, 680 -12, 745 0 C 800 10, 835 35, 850 85 C 875 165, 900 265, 890 335 ")
                .append("C 882 380, 830 395, 800 365 C 770 330, 740 285, 700 275 L 500 275 C 460 285, 430 330, 400 365 ")
                .append("C 370 395, 318 380, 310 335 C 300 265, 325 165, 350 85 C 365 35, 400 10, 455 0 Z\" fill=\"").append(BODY_FILL)
                .append("\" stroke=\"").append(BODY_LINE).append("\" stroke-width=\"2.5\"/>\n");
        stick(s, 445, 95, used.contains(Control.LEFT_STICK) || used.contains(Control.LEFT_STICK_BUTTON));
        stick(s, 670, 185, used.contains(Control.RIGHT_STICK_X) || used.contains(Control.RIGHT_STICK_BUTTON));
        dpad(s, 530, 185, used);
        face(s, 755, 59, "Y", used.contains(Control.Y));
        face(s, 791, 95, "B", used.contains(Control.B));
        face(s, 755, 131, "A", used.contains(Control.A));
        face(s, 719, 95, "X", used.contains(Control.X));
        small(s, 555, 95, "View", used.contains(Control.BACK));
        small(s, 645, 95, "Menu", used.contains(Control.START));
        boolean guide = used.contains(Control.GUIDE);
        s.append("<circle cx=\"600\" cy=\"45\" r=\"20\" fill=\"").append(guide ? USED_FILL : "#FFFFFF").append("\" stroke=\"").append(guide ? USED_INK : UNUSED)
                .append("\" stroke-width=\"2\"/>\n");
        s.append("<circle cx=\"600\" cy=\"45\" r=\"9\" fill=\"none\" stroke=\"").append(guide ? USED_INK : UNUSED).append("\" stroke-width=\"1.5\"/>\n");
        s.append("</g>\n");
    }

    private static void shoulder(StringBuilder s, double x, double y, double w, double h, double r, String label, boolean on) {
        s.append("<rect x=\"").append(n(x)).append("\" y=\"").append(n(y)).append("\" width=\"").append(n(w)).append("\" height=\"").append(n(h))
                .append("\" rx=\"").append(n(r)).append("\" fill=\"").append(on ? USED_FILL : "#FFFFFF").append("\" stroke=\"").append(on ? USED_INK : UNUSED)
                .append("\" stroke-width=\"").append(on ? "2.4" : "1.6").append("\"/>\n");
        text(s, x + w / 2, y + h / 2 + 6.5, label, 18, on, "middle", null, on ? USED_INK : UNUSED_TEXT);
    }

    private static void stick(StringBuilder s, double cx, double cy, boolean on) {
        String c = on ? USED_INK : UNUSED;
        s.append("<circle cx=\"").append(n(cx)).append("\" cy=\"").append(n(cy)).append("\" r=\"38\" fill=\"#FFFFFF\" stroke=\"").append(c)
                .append("\" stroke-width=\"").append(on ? "2.4" : "1.6").append("\"/>\n");
        s.append("<circle cx=\"").append(n(cx)).append("\" cy=\"").append(n(cy)).append("\" r=\"25\" fill=\"").append(on ? USED_FILL : "#FFFFFF")
                .append("\" stroke=\"").append(c).append("\" stroke-width=\"1.5\"/>\n");
    }

    private static void dpad(StringBuilder s, double cx, double cy, Set<Control> used) {
        boolean any = used.contains(Control.DPAD_UP) || used.contains(Control.DPAD_DOWN) || used.contains(Control.DPAD_LEFT)
                || used.contains(Control.DPAD_RIGHT);
        double a = 13;   // half arm width
        double l = 38;   // arm length from the center
        s.append("<path d=\"M ").append(n(cx - a)).append(' ').append(n(cy - l)).append(" h ").append(n(2 * a)).append(" v ").append(n(l - a))
                .append(" h ").append(n(l - a)).append(" v ").append(n(2 * a)).append(" h ").append(n(-(l - a))).append(" v ").append(n(l - a))
                .append(" h ").append(n(-2 * a)).append(" v ").append(n(-(l - a))).append(" h ").append(n(-(l - a))).append(" v ").append(n(-2 * a))
                .append(" h ").append(n(l - a)).append(" Z\" fill=\"").append(any ? USED_FILL : "#FFFFFF").append("\" stroke=\"").append(any ? USED_INK : UNUSED).append("\" stroke-width=\"")
                .append(any ? "2.2" : "1.6").append("\"/>\n");
        arrow(s, cx, cy - l + 9, 0, used.contains(Control.DPAD_UP));
        arrow(s, cx, cy + l - 9, 180, used.contains(Control.DPAD_DOWN));
        arrow(s, cx - l + 9, cy, 270, used.contains(Control.DPAD_LEFT));
        arrow(s, cx + l - 9, cy, 90, used.contains(Control.DPAD_RIGHT));
    }

    private static void arrow(StringBuilder s, double x, double y, double rotateDeg, boolean on) {
        s.append("<path d=\"M 0 -6 L 6 4 L -6 4 Z\" transform=\"translate(").append(n(x)).append(' ').append(n(y)).append(") rotate(")
                .append(n(rotateDeg)).append(")\" fill=\"").append(on ? USED_INK : UNUSED).append("\"/>\n");
    }

    private static void face(StringBuilder s, double cx, double cy, String letter, boolean on) {
        s.append("<circle cx=\"").append(n(cx)).append("\" cy=\"").append(n(cy)).append("\" r=\"17\" fill=\"").append(on ? USED_FILL : "#FFFFFF").append("\" stroke=\"")
                .append(on ? USED_INK : UNUSED).append("\" stroke-width=\"").append(on ? "2.2" : "1.6").append("\"/>\n");
        text(s, cx, cy + 6.5, letter, 18, on, "middle", null, on ? USED_INK : UNUSED_TEXT);
    }

    private static void small(StringBuilder s, double cx, double cy, String label, boolean on) {
        s.append("<rect x=\"").append(n(cx - 14)).append("\" y=\"").append(n(cy - 9)).append("\" width=\"28\" height=\"18\" rx=\"9\" fill=\"").append(on ? USED_FILL : "#FFFFFF").append("\" stroke=\"")
                .append(on ? USED_INK : UNUSED).append("\" stroke-width=\"").append(on ? "2" : "1.5").append("\"/>\n");
        text(s, cx, cy + 32, label, 17.5, on, "middle", null, on ? USED_INK : UNUSED_TEXT);
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static void text(StringBuilder s, double x, double y, String t, double size, boolean bold, String anchor, String cls) {
        text(s, x, y, t, size, bold, anchor, cls, INK);
    }

    private static void text(StringBuilder s, double x, double y, String t, double size, boolean bold, String anchor, String cls, String fill) {
        s.append("<text");
        if (cls != null) {
            s.append(" class=\"").append(cls).append('"');
        }
        s.append(" x=\"").append(n(x)).append("\" y=\"").append(n(y)).append("\" font-family=\"").append(FONT).append("\" font-size=\"").append(n(size))
                .append('"').append(bold ? " font-weight=\"bold\"" : "").append(" text-anchor=\"").append(anchor).append("\" fill=\"").append(fill)
                .append("\">").append(esc(t)).append("</text>\n");
    }

    static String n(double v) {
        if (v == Math.rint(v)) {
            return String.valueOf((long) v);
        }
        String t = String.format(Locale.ROOT, "%.2f", v);
        while (t.endsWith("0")) {
            t = t.substring(0, t.length() - 1);
        }
        return t.endsWith(".") ? t.substring(0, t.length() - 1) : t;
    }

    static String esc(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\"", "&quot;");
    }
}
