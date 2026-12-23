package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/** Print: the legend, the key page's legend and the numbered step list. */
final class PrintLegend {
    private static final double LEGEND_PX = 14.5;
    /** Gap (px) between two legend items. */
    private static final double GAP_PX = 9.0;
    private static final double STEP_PX = 15.5;
    private static final double STEP_LINE_PX = 20.0;
    /** The partner note under the step list (dark red for warnings). */
    private static final String NOTE_INK = "#7a3b3b";
    private static final double START_FILL = 0.18;
    /** The order of the legend items on the key page (icon names). */
    private static final String[] KEY_ORDER = {"badge", "robot", "park", "end", "front", "drive", "notip", "handle", "heading",
            "approach", "shoot", "intake", "flower", "up", "down"};

    private PrintLegend() {
    }

    /** The legend symbols a drawing uses, in order: {icon, words}. */
    static List<String[]> used(PrintDrawing d) {
        boolean drive = false;
        boolean approach = false;
        boolean shoot = false;
        boolean intake = false;
        boolean flower = false;
        boolean park = false;
        boolean speed = false;
        boolean handles = false;
        boolean preview = false;
        for (RouteAnalysis.StepInfo info : d.drawn) {
            if (info.path != null) {
                drive = true;
                speed |= info.path.length() >= 0.5;
                handles |= info.path.degree() >= 2;
                preview |= !Double.isNaN(PrintLegs.previewArc(info.path));
            } else if (info.approach != null && info.from.distanceTo(info.to) >= 0.5) {
                approach = true;
            }
            StepKind k = info.step.kind();
            shoot |= k == StepKind.SHOOT;
            approach |= k == StepKind.SHOOT && d.shotStand(info) != info.shootPose;     // the step to the planner's shot spot
            park |= k == StepKind.PARK;
            if (k == StepKind.INTAKE) {
                if (((Step.Intake) info.step).source() == IntakeSource.FLOWER) {
                    flower = true;
                } else {
                    intake = true;
                }
            }
        }
        List<String[]> items = new ArrayList<String[]>();
        add(items, true, "badge", "Step");
        add(items, true, "robot", "Start");
        add(items, park, "park", "Parked");
        add(items, d.drawn.get(d.drawn.size() - 1).step.kind() == StepKind.DRIVE, "end", "End");
        add(items, true, "front", "Front (intake)");
        add(items, drive, "drive", speed ? "Drive (color = speed)" : "Drive");
        add(items, d.route.hasGiveUpOnlySteps(), "notip", "Only if no tip");
        add(items, handles, "handle", "Curve handle");
        add(items, preview, "heading", "Turning");
        add(items, approach, "approach", "Short move");
        add(items, shoot, "shoot", "Shot");
        add(items, intake, "intake", "Pick up");
        add(items, flower, "flower", "FLOWER collect (shovel out)");
        add(items, true, "up", "UP cell");
        add(items, true, "down", "DOWN cell");
        return items;
    }

    private static void add(List<String[]> items, boolean used, String icon, String words) {
        if (used) {
            items.add(new String[] {icon, words});
        }
    }
    private static double itemWidth(String[] item) {
        return iconWidth(item[0]) + TextMetrics.width(item[1], LEGEND_PX, false);
    }

    /** Room (px) for a legend icon and the gap before its words. */
    private static double iconWidth(String icon) {
        return icon.equals("robot") || icon.equals("heading") ? 30.0 : 31.0;
    }

    /** Where each item goes {x, y}: as few rows as fit in {@code maxWidth}, all about the same width. */
    private static List<double[]> layout(List<String[]> items, double left, double top, double maxWidth) {
        double total = 0.0;
        for (String[] item : items) {
            total += itemWidth(item) + GAP_PX;
        }
        // as few rows as fit, all about the same width (so no row has one item alone)
        double rows = Math.max(1.0, Math.ceil((total - GAP_PX) / maxWidth));
        double rowWidth = rows <= 1.0 ? maxWidth : Math.min(maxWidth, total / rows + 40.0);
        List<double[]> out = new ArrayList<double[]>();
        double x = left;
        double y = top;
        for (String[] item : items) {
            double wd = itemWidth(item);
            if (x > left && x + wd > left + rowWidth) {
                x = left;
                y += 27.0;
            }
            out.add(new double[] {x, y});
            x += wd + GAP_PX;
        }
        return out;
    }

    /** The legend in rows from (left, top); returns its bottom (px). */
    static double draw(SvgWriter w, List<String[]> items, double left, double top, double maxWidth) {
        List<double[]> at = layout(items, left, top, maxWidth);
        w.open("g", "id", "legend");
        double bottom = top;
        for (int i = 0; i < items.size(); i++) {
            double[] p = at.get(i);
            item(w, p[0], p[1], items.get(i));
            bottom = Math.max(bottom, p[1] + 9.0);
        }
        w.close("g");
        return bottom;
    }

    /** One key for many legends: each symbol once with its longest words, in {@code columns} columns filled top to bottom. */
    static String key(List<List<String[]>> legends, int columns) {
        Map<String, String> words = new HashMap<String, String>();
        for (List<String[]> legend : legends) {
            for (String[] item : legend) {
                String seen = words.get(item[0]);
                if (seen == null || item[1].length() > seen.length()) {
                    words.put(item[0], item[1]);     // "Drive (color = speed)" over "Drive"
                }
            }
        }
        List<String[]> items = new ArrayList<String[]>();
        for (String icon : KEY_ORDER) {
            add(items, words.containsKey(icon), icon, words.get(icon));
        }
        double col = 0.0;
        for (String[] item : items) {
            col = Math.max(col, itemWidth(item) + 40.0);
        }
        int rows = (items.size() + columns - 1) / columns;
        double rowH = 34.0;
        double widthPx = columns * col;
        double height = rows * rowH + 10.0;
        SvgWriter w = new SvgWriter();
        w.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", "0 0 " + n(widthPx) + " " + n(height), "width", n(widthPx), "height",
                n(height), "font-family", FONT, "data-style", "legend");
        w.open("g", "id", "legend");
        for (int i = 0; i < items.size(); i++) {
            item(w, 4.0 + (i / rows) * col, 22.0 + (i % rows) * rowH, items.get(i));
        }
        w.close("g");
        w.close("svg");
        return w.toString();
    }

    /** One legend item: its icon and words, in neutral colors so one legend serves the RED and the BLUE picture. */
    private static void item(SvgWriter w, double x, double y, String[] item) {
        w.open("g", "class", "legend-item", "data-icon", item[0]);
        icon(w, x, y, item[0]);
        w.element("text", item[1], "x", n(x + iconWidth(item[0])), "y", n(y + 5), "font-family", FONT, "font-size", n(LEGEND_PX), "fill", CHROME_TEXT);
        w.close("g");
    }

    /** A robot facing up: outline, thick front edge, front ring. */
    private static void robotIcon(SvgWriter w, double x, double y, String color, double fill) {
        w.empty("rect", "x", n(x + 3), "y", n(y - 10), "width", "18", "height", "20", "rx", "1", "fill", color, "fill-opacity", n(fill), "stroke",
                color, "stroke-width", "1.6");
        w.empty("line", "x1", n(x + 3), "y1", n(y - 10), "x2", n(x + 21), "y2", n(y - 10), "stroke", color, "stroke-width", "3.2", "stroke-linecap",
                "round");
        w.empty("circle", "cx", n(x + 12), "cy", n(y - 10), "r", "2.4", "fill", "#ffffff", "stroke", color, "stroke-width", "1.2");
    }

    private static void icon(SvgWriter w, double x, double y, String icon) {
        switch (icon) {
            case "badge":
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "10", "fill", P_DRIVE);
                w.element("text", "1", "x", n(x + 12), "y", n(y + 4.8), "font-family", FONT, "font-size", "13", "font-weight", "bold",
                        "text-anchor", "middle", "fill", "#ffffff");
                break;
            case "robot":
                robotIcon(w, x, y, P_START, START_FILL);
                break;
            case "park":
            case "end":
                robotIcon(w, x, y, P_END, 0.12);
                break;
            case "front":
                w.empty("line", "x1", n(x + 2), "y1", n(y), "x2", n(x + 22), "y2", n(y), "stroke", P_DRIVE, "stroke-width", "3.2", "stroke-linecap",
                        "round");
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "2.4", "fill", "#ffffff", "stroke", P_DRIVE, "stroke-width", "1.2");
                break;
            case "drive":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 18), "y2", n(y), "stroke", "#ffffff", "stroke-width", "6.4", "stroke-linecap", "round");
                for (int i = 0; i < 3; i++) {
                    w.empty("line", "x1", n(x + i * 6), "y1", n(y), "x2", n(x + i * 6 + 6), "y2", n(y), "stroke", PrintLegs.speedColor(i / 2.0),
                            "stroke-width", "3.2");
                }
                w.arrowhead(x + 26, y, 1, 0, 8, P_DRIVE);
                break;
            case "notip":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", P_NO_TIP, "stroke-width", "2.6",
                        "stroke-dasharray", "7 5", "stroke-linecap", "round");
                w.arrowhead(x + 24, y, 1, 0, 9, P_NO_TIP);
                break;
            case "handle":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 20), "y2", n(y), "stroke", PrintLegs.HANDLE_INK, "stroke-width", "1",
                        "stroke-dasharray", "3 3");
                w.empty("rect", "x", n(x + 18), "y", n(y - 3), "width", "6", "height", "6", "fill", "#ffffff", "stroke", PrintLegs.HANDLE_INK,
                        "stroke-width", "1.2");
                break;
            case "heading":
                // a see-through robot: corners and a dashed front edge (facing up)
                for (double[] c : new double[][] {{x + 3, y - 10, 1, 1}, {x + 21, y - 10, -1, 1}, {x + 3, y + 10, 1, -1}, {x + 21, y + 10, -1, -1}}) {
                    w.empty("polyline", "points", n(c[0] + 6 * c[2]) + "," + n(c[1]) + " " + n(c[0]) + "," + n(c[1]) + " " + n(c[0]) + "," + n(c[1] + 6 * c[3]),
                            "fill", "none", "stroke", P_TURN, "stroke-width", "2", "stroke-linecap", "round");
                }
                w.empty("line", "x1", n(x + 3), "y1", n(y - 10), "x2", n(x + 21), "y2", n(y - 10), "stroke", P_TURN, "stroke-width", "3",
                        "stroke-dasharray", "4 3");
                break;
            case "approach":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", P_MUTED, "stroke-width", "2", "stroke-dasharray", "2 5",
                        "stroke-linecap", "round");
                w.arrowhead(x + 24, y, 1, 0, 8, P_MUTED);
                break;
            case "shoot":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 14), "y2", n(y), "stroke", P_SHOT, "stroke-width", "2.2", "stroke-dasharray", "6 4");
                w.hollowArrowhead(x + 25, y, 1, 0, 10, P_SHOT);
                break;
            case "intake":
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "7", "fill", "none", "stroke", P_PICKUP, "stroke-width", "2", "stroke-dasharray", "4 3");
                break;
            case "flower":
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "7", "fill", "none", "stroke", P_FLOWER, "stroke-width", "2");
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "2.4", "fill", POLLEN_FILL, "stroke", POLLEN_STROKE, "stroke-width", "0.8");
                break;
            case "up":
                w.empty("rect", "x", n(x), "y", n(y - 7), "width", "24", "height", "14", "rx", "2", "fill", P_DRIVE, "fill-opacity", "0.22", "stroke",
                        P_DRIVE, "stroke-width", "1.5");
                break;
            case "down":
                w.empty("rect", "x", n(x), "y", n(y - 7), "width", "24", "height", "14", "rx", "2", "fill", "#ffffff", "stroke", P_DRIVE,
                        "stroke-width", "1.2", "stroke-dasharray", "4 3");
                break;
            default:
                break;
        }
    }

    /** Splits words into lines no wider than {@code width} px; a token is never split. */
    private static List<List<String>> wrap(List<String> tokens, double size, boolean bold, double width) {
        List<List<String>> out = new ArrayList<List<String>>();
        List<String> current = new ArrayList<String>();
        for (String token : tokens) {
            current.add(token);
            if (current.size() > 1 && TextMetrics.width(String.join(" ", current), size, bold) > width) {
                current.remove(current.size() - 1);
                out.add(current);
                current = new ArrayList<String>();
                current.add(token);
            }
        }
        if (!current.isEmpty()) {
            out.add(current);
        }
        return out;
    }

    private static List<String> words(String text) {
        List<String> out = new ArrayList<String>();
        for (String word : text.split(" ")) {
            if (!word.isEmpty()) {
                out.add(word);
            }
        }
        return out;
    }

    /** The numbered steps right of the field; returns the bottom (px). */
    static double stepList(PrintDrawing d) {
        SvgWriter w = d.w;
        double x = PrintDrawing.PANEL_X_PX;
        double textX = x + 33.0;
        double width = PrintDrawing.PAGE_WIDTH_PX - PrintDrawing.MARGIN_PX - textX;
        double y = d.yTop + 8.0;
        w.open("g", "id", "steps");
        w.openInline("text", "id", "steps-heading", "x", n(x), "y", n(y), "font-family", FONT, "font-size", "18", "font-weight", "bold",
                "fill", CHROME_HEADING);
        w.text("Steps");
        w.inlineElement("tspan", "  (seconds from the start of AUTO)", "font-size", "14.5", "font-weight", "normal", "fill", P_MUTED);
        w.closeInline("text");
        y += 34.0;
        for (RouteStepList.Line item : d.steps.lines()) {
            w.open("g", "class", "step-item", "data-step", Integer.toString(item.number), "data-kind", item.kind.name());
            double cy = y - 5.5;
            // a chip in the step's color with white digits, like the number on the field
            String kc = RouteSvgRenderer.kindColor(item.kind, item.text.startsWith("Collect "));
            w.empty("circle", "cx", n(x + 13.0), "cy", n(cy), "r", "11", "fill", kc);
            w.element("text", Integer.toString(item.number), "class", "step-number", "x", n(x + 13.0), "y", n(cy + 5.0), "font-family", FONT,
                    "font-size", "14", "font-weight", "bold", "text-anchor", "middle", "fill", "#ffffff");
            String time = "(" + item.timeText() + ")";
            List<String> tokens = words(item.text);
            tokens.add(time.replace(' ', '\u0000'));     // the time never breaks
            for (List<String> row : wrap(tokens, STEP_PX, false, width)) {
                String all = String.join(" ", row).replace('\u0000', ' ');
                w.openInline("text", "class", "step-text", "x", n(textX), "y", n(y), "font-family", FONT, "font-size", n(STEP_PX), "fill",
                        CHROME_TEXT);
                String last = row.get(row.size() - 1);
                if (last.indexOf('\u0000') >= 0 || last.equals(time)) {
                    List<String> front = row.subList(0, row.size() - 1);
                    if (!front.isEmpty()) {
                        w.text(String.join(" ", front) + " ");
                    }
                    w.inlineElement("tspan", last.replace('\u0000', ' '), "class", "step-time", "fill", P_MUTED);
                } else {
                    w.text(all);
                }
                w.closeInline("text");
                y += STEP_LINE_PX;
            }
            w.close("g");
            y += 8.0;
        }
        String partner = d.steps.partnerNote();
        if (!partner.isEmpty()) {
            y += 8.0;
            w.open("g", "id", "partner-note");
            for (List<String> row : wrap(words(partner), STEP_PX, true, PrintDrawing.PAGE_WIDTH_PX - PrintDrawing.MARGIN_PX - x)) {
                PrintLabels.text(w, "partner-text", null, String.join(" ", row), x, y, STEP_PX, true, "start", NOTE_INK, 0.0, false);
                y += STEP_LINE_PX;
            }
            w.close("g");
        }
        w.close("g");
        return y - STEP_LINE_PX + TextMetrics.descent(STEP_PX) + 4.0;
    }
}
