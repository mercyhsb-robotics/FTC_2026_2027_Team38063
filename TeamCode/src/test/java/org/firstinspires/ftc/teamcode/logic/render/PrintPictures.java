package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.all;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.byId;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.hasClass;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.num;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.parse;
import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.withClass;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;

/** Every catalog route's print and field-only picture, drawn once, and how to measure what is in them. */
final class PrintPictures {
    private PrintPictures() {
    }

    /** Rendered once: every catalog route for both alliances, full print picture and field-only picture. */
    static final Map<String, Document> PRINT = new HashMap<String, Document>();
    static final Map<String, Document> FIELD = new HashMap<String, Document>();
    static final Map<String, String> PRINT_TEXT = new HashMap<String, String>();

    static {
        try {
            for (AutoRoute r : RouteCatalog.all()) {
                for (Alliance a : Alliance.values()) {
                    String svg = RouteSvgRenderer.render(r, a);
                    PRINT_TEXT.put(key(r, a), svg);
                    PRINT.put(key(r, a), parse(svg));
                    FIELD.put(key(r, a), parse(RouteSvgRenderer.renderField(r, a, new TimingModel())));
                }
            }
        } catch (Exception e) {
            throw new IllegalStateException(e);
        }
    }

    static String key(AutoRoute r, Alliance a) {
        return RouteCatalog.menuNumber(r.id()) + " " + r.id() + " " + a;
    }

    // ---- DOM helpers -------------------------------------------------------------------------------

    /** An attribute of the element or, if it has none, of the nearest parent that has it. */
    static String inherited(Element e, String attr) {
        Node n = e;
        while (n instanceof Element) {
            String v = ((Element) n).getAttribute(attr);
            if (!v.isEmpty()) {
                return v;
            }
            n = n.getParentNode();
        }
        return "";
    }

    static double[] viewBox(Document d) {
        String[] p = d.getDocumentElement().getAttribute("viewBox").trim().split("\\s+");
        double x = Double.parseDouble(p[0]);
        double y = Double.parseDouble(p[1]);
        return new double[] {x, y, x + Double.parseDouble(p[2]), y + Double.parseDouble(p[3])};
    }

    /** A text and the estimated box of its ink {x0, y0, x1, y1} (each line of a multi-line text separately). */
    static final class TextBox {
        final Element element;
        final String text;
        final double[] box;

        TextBox(Element element, String text, double[] box) {
            this.element = element;
            this.text = text;
            this.box = box;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "'%s' [%.1f, %.1f, %.1f, %.1f]", text, box[0], box[1], box[2], box[3]);
        }
    }

    static final Pattern ROTATE = Pattern.compile("rotate\\(\\s*([-0-9.]+)\\s+([-0-9.]+)\\s+([-0-9.]+)\\s*\\)");

    /** The box of one line of text, estimated from its font size, weight, anchor, letter spacing and rotation. */
    static double[] lineBox(Element owner, String text, double x, double y) {
        double size = Double.parseDouble(inherited(owner, "font-size"));
        boolean bold = "bold".equals(inherited(owner, "font-weight")) || !withBold(owner).isEmpty();
        String spacingText = inherited(owner, "letter-spacing");
        double spacing = spacingText.isEmpty() ? 0.0 : Double.parseDouble(spacingText);
        double wd = TextMetrics.width(text, size, bold, spacing);
        String anchor = inherited(owner, "text-anchor");
        double left = "middle".equals(anchor) ? x - wd / 2.0 : "end".equals(anchor) ? x - wd : x;
        double[] b = {left, y - TextMetrics.ascent(size), left + wd, y + TextMetrics.descent(size)};
        Matcher m = ROTATE.matcher(inherited(owner, "transform"));
        if (m.find()) {
            double angle = Math.toRadians(Double.parseDouble(m.group(1)));
            double cx = Double.parseDouble(m.group(2));
            double cy = Double.parseDouble(m.group(3));
            double[] out = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
            for (double[] c : new double[][] {{b[0], b[1]}, {b[2], b[1]}, {b[2], b[3]}, {b[0], b[3]}}) {
                double dx = c[0] - cx;
                double dy = c[1] - cy;
                double rx = cx + dx * Math.cos(angle) - dy * Math.sin(angle);
                double ry = cy + dx * Math.sin(angle) + dy * Math.cos(angle);
                out[0] = Math.min(out[0], rx);
                out[1] = Math.min(out[1], ry);
                out[2] = Math.max(out[2], rx);
                out[3] = Math.max(out[3], ry);
            }
            return out;
        }
        return b;
    }

    static List<Element> withBold(Element text) {
        List<Element> out = new ArrayList<Element>();
        for (Element t : all(text, "tspan")) {
            if ("bold".equals(t.getAttribute("font-weight"))) {
                out.add(t);
            }
        }
        return out;
    }

    /** Every text line of the picture with its box. A tspan with its own x and y is a line of its own. */
    static List<TextBox> texts(Document d) {
        List<TextBox> out = new ArrayList<TextBox>();
        for (Element t : all(d, "text")) {
            if (hasClass(t, "label-halo")) {
                continue;   // the white outline under a label, not a text of its own
            }
            List<Element> placed = new ArrayList<Element>();
            for (Element span : all(t, "tspan")) {
                if (!span.getAttribute("x").isEmpty() && !span.getAttribute("y").isEmpty()) {
                    placed.add(span);
                }
            }
            if (placed.isEmpty()) {
                out.add(new TextBox(t, t.getTextContent(), lineBox(t, t.getTextContent(), num(t, "x"), num(t, "y"))));
            } else {
                for (Element span : placed) {
                    out.add(new TextBox(t, span.getTextContent(), lineBox(t, span.getTextContent(), num(span, "x"), num(span, "y"))));
                }
            }
        }
        return out;
    }

    static boolean overlap(double[] a, double[] b, double pad) {
        return a[0] < b[2] + pad && a[2] > b[0] - pad && a[1] < b[3] + pad && a[3] > b[1] - pad;
    }

    static double[][] polygon(Element e) {
        String[] pts = e.getAttribute("points").trim().split("\\s+");
        double[][] out = new double[pts.length][];
        for (int i = 0; i < pts.length; i++) {
            String[] xy = pts[i].split(",");
            out[i] = new double[] {Double.parseDouble(xy[0]), Double.parseDouble(xy[1])};
        }
        return out;
    }

    /** The robot outlines drawn on the field (every pose of the route that has a robot). */
    static List<double[][]> robots(Document d) {
        List<double[][]> out = new ArrayList<double[][]>();
        for (Element p : all(byId(d, "route"), "polygon")) {
            if (hasClass(p, "outline") || hasClass(p, "pushed-outline")) {
                out.add(polygon(p));
            }
        }
        return out;
    }

    static double segmentDistance(double x, double y, double[] p, double[] q) {
        double dx = q[0] - p[0];
        double dy = q[1] - p[1];
        double l2 = dx * dx + dy * dy;
        double t = l2 < 1e-12 ? 0.0 : Math.max(0.0, Math.min(1.0, ((x - p[0]) * dx + (y - p[1]) * dy) / l2));
        return Math.hypot(x - (p[0] + t * dx), y - (p[1] + t * dy));
    }

    /** Distance from a point to a convex polygon (0 inside). */
    static double distanceToPolygon(double x, double y, double[][] poly) {
        boolean inside = true;
        double sign = 0.0;
        double best = Double.MAX_VALUE;
        for (int i = 0; i < poly.length; i++) {
            double[] p = poly[i];
            double[] q = poly[(i + 1) % poly.length];
            double cross = (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]);
            if (sign == 0.0) {
                sign = Math.signum(cross);
            } else if (Math.signum(cross) != 0.0 && Math.signum(cross) != sign) {
                inside = false;
            }
            best = Math.min(best, segmentDistance(x, y, p, q));
        }
        return inside ? 0.0 : best;
    }

    /** True if a box and a convex polygon overlap: a box corner in the polygon, a polygon corner in the box, or crossing edges. */
    static boolean boxHitsPolygon(double[] b, double[][] poly) {
        double[][] corners = {{b[0], b[1]}, {b[2], b[1]}, {b[2], b[3]}, {b[0], b[3]}};
        for (double[] c : corners) {
            if (distanceToPolygon(c[0], c[1], poly) == 0.0) {
                return true;
            }
        }
        for (double[] v : poly) {
            if (v[0] > b[0] && v[0] < b[2] && v[1] > b[1] && v[1] < b[3]) {
                return true;
            }
        }
        for (int i = 0; i < poly.length; i++) {
            double[] p = poly[i];
            double[] q = poly[(i + 1) % poly.length];
            for (int k = 0; k <= 40; k++) {
                double x = p[0] + (q[0] - p[0]) * k / 40.0;
                double y = p[1] + (q[1] - p[1]) * k / 40.0;
                if (x > b[0] && x < b[2] && y > b[1] && y < b[3]) {
                    return true;
                }
            }
        }
        return false;
    }

    static double distanceToBox(double x, double y, double[] b) {
        double dx = Math.max(Math.max(b[0] - x, 0.0), x - b[2]);
        double dy = Math.max(Math.max(b[1] - y, 0.0), y - b[3]);
        return Math.hypot(dx, dy);
    }

    static double[] fieldRect(Document d) {
        Element border = byId(d, "field-border");
        double x = num(border, "x");
        double y = num(border, "y");
        return new double[] {x, y, x + num(border, "width"), y + num(border, "height")};
    }

    static List<Element> badges(Document d) {
        return withClass(byId(d, "badges"), "g", "badge");
    }

    /** The step number circle of a badge (its first circle; the leader dot comes after it). */
    static Element badgeCircle(Element badge) {
        return all(badge, "circle").get(0);
    }

    static Map<String, Map<String, Document>> both() {
        Map<String, Map<String, Document>> out = new HashMap<String, Map<String, Document>>();
        out.put("print", PRINT);
        out.put("field", FIELD);
        return out;
    }

    static void check(List<String> problems, String message, boolean ok) {
        if (!ok) {
            problems.add(message);
        }
    }

    static void checkNot(List<String> problems, String message, boolean bad) {
        check(problems, message, !bad);
    }

    static String join(List<String> lines) {
        StringBuilder sb = new StringBuilder();
        for (String l : lines) {
            sb.append(l).append('\n');
        }
        return sb.toString();
    }

    static boolean isInside(Node node, Element ancestor) {
        for (Node n = node; n != null; n = n.getParentNode()) {
            if (n == ancestor) {
                return true;
            }
        }
        return false;
    }
}
