package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;

/** The programmer picture's page around the field: svg header, title, legend and footer. */
final class DebugPage {
    /** Room (px) kept free at the left and right for the title, subtitle and footer. */
    private static final double LEFT_MARGIN_PX = 24.0;
    private static final double LEGEND_ROW_SPACING_PX = 17.0;
    static final double FOOTER_GAP_PX = 22.0;
    private static final double ISSUE_LINE_SPACING_PX = 11.2;
    private static final int ISSUE_LINE_MAX_CHARS = 158;

    private final DebugDrawing d;

    DebugPage(DebugDrawing d) {
        this.d = d;
    }
    void header() {
        d.w.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", "0 0 " + n(AutoPlanning.Diagram.RENDER_CANVAS_PX) + " " + n(AutoPlanning.Diagram.RENDER_CANVAS_PX),
                "width", n(AutoPlanning.Diagram.RENDER_CANVAS_PX), "height", n(AutoPlanning.Diagram.RENDER_CANVAS_PX), "role", "img", "aria-labelledby", "svg-title svg-desc",
                "font-family", FONT);
        d.w.element("title", RouteSvgRenderer.heading(d.route, d.menuNumber) + " - " + d.alliance + " alliance", "id", "svg-title");
        StringBuilder desc = new StringBuilder();
        desc.append("Top view of the ").append(n(d.f.model().size())).append(" by ").append(n(d.f.model().size()))
                .append(" inch BIOBUZZ field, audience at the bottom, red alliance on the left. ");
        desc.append("Route ").append(d.route.id()).append(" for the ").append(d.alliance).append(" alliance, starting in tile ")
                .append(d.route.startTile()).append(", with ").append(d.route.size()).append(" steps: ");
        for (int i = 0; i < d.route.size(); i++) {
            desc.append(i == 0 ? "" : "; ").append(i + 1).append(' ').append(d.route.step(i).describe());
        }
        desc.append(". First tip: ").append(firstTipText()).append(". Estimated ").append(sec(d.a.totalSeconds()))
                .append(", POLLEN balance ").append(signed(d.a.pollenBalance()))
                .append(", up to ").append(d.a.points()).append(" points for our robot; ").append(countOf(Issue.Severity.ERROR))
                .append(" errors and ").append(countOf(Issue.Severity.WARN)).append(" warnings.");
        d.w.element("desc", desc.toString(), "id", "svg-desc");
        d.w.open("defs");
        gradient("area-red", AutoPlanning.Diagram.RENDER_INK_RED, true);
        gradient("area-blue", AutoPlanning.Diagram.RENDER_INK_BLUE, false);
        d.w.open("pattern", "id", "opponent-hatch", "width", "9", "height", "9", "patternUnits", "userSpaceOnUse",
                "patternTransform", "rotate(45)");
        d.w.empty("line", "x1", "0", "y1", "0", "x2", "0", "y2", "9", "stroke", "#000000", "stroke-opacity", "0.07",
                "stroke-width", "2.5");
        d.w.close("pattern");
        d.w.close("defs");
    }

    /** A fade from the wall (opaque) outward. */
    void gradient(String id, String color, boolean towardLeft) {
        d.w.open("linearGradient", "id", id, "x1", towardLeft ? "1" : "0", "y1", "0", "x2", towardLeft ? "0" : "1", "y2", "0");
        d.w.empty("stop", "offset", "0", "stop-color", color, "stop-opacity", "0.30");
        d.w.empty("stop", "offset", "1", "stop-color", color, "stop-opacity", "0");
        d.w.close("linearGradient");
    }

    int countOf(Issue.Severity severity) {
        int c = 0;
        for (Issue i : d.issues) {
            if (i.severity == severity) {
                c++;
            }
        }
        return c;
    }

    /** Who shoots the first tip; for a partner route also the latest partner tip that still works. */
    String firstTipText() {
        if (!d.a.partnerTipAssumed()) {
            return d.route.firstTipSummary();
        }
        double latest = d.a.latestPartnerTipSec();
        return d.route.firstTipSummary() + "; " + (Double.isInfinite(latest) ? "any tip time works" : "latest that works " + sec(latest));
    }

    void title() {
        String text = RouteSvgRenderer.heading(d.route, d.menuNumber) + " - " + d.alliance + " alliance";
        double size = Math.min(20.0, 852.0 / (text.length() * 0.56));
        d.w.element("text", text, "id", "title", "x", "24", "y", "27", "font-size", n(size), "font-weight", "bold",
                "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
        String sub = "id " + d.route.id() + "  |  start tile " + d.route.startTile() + "  |  " + d.route.size() + " steps  |  "
                + (d.alliance == Alliance.RED ? "red" : "blue") + " ink  |  first tip: " + firstTipText();
        d.w.element("text", sub, "id", "subtitle", "x", "24", "y", "45", "font-size", n(fitFontPx(sub, 12.0)), "fill", MUTED_TEXT);
        d.w.empty("rect", "x", "24", "y", "52", "width", "40", "height", "4", "fill", d.ink);
    }

    /** {@code basePx}, or smaller so the line fits (SVG text is never wrapped). */
    private double fitFontPx(String text, double basePx) {
        double room = AutoPlanning.Diagram.RENDER_CANVAS_PX - 2.0 * LEFT_MARGIN_PX;
        double fitting = room / (text.length() * AutoPlanning.Diagram.RENDER_LABEL_CHAR_WIDTH_EM);
        // rounded DOWN to a tenth of a pixel so the line never goes past the margin
        return Math.min(basePx, Math.floor(fitting * 10.0) / 10.0);
    }

    void legend() {
        d.w.open("g", "id", "legend");
        double y1 = d.legendTop();
        double y2 = d.legendTop() + LEGEND_ROW_SPACING_PX;
        double x = 24;
        x = legendItem(x, y1, "drive", "DRIVE leg");
        x = legendItem(x, y1, "approach", "move to a pose");
        x = legendItem(x, y1, "badge", "step number");
        x = legendItem(x, y1, "robot", "robot, dot = center of rotation");
        x = legendItem(x, y1, "front", "FRONT = intake");
        x = legendItem(x, y1, "back", "BACK = shooter");
        x = 24;
        x = legendItem(x, y2, "intake", "INTAKE");
        x = legendItem(x, y2, "shoot", "SHOOT: launch to aim point");
        x = legendItem(x, y2, "wait", "WAIT");
        x = legendItem(x, y2, "park", "PARK");
        x = legendItem(x, y2, "up", "UP cell");
        x = legendItem(x, y2, "down", "DOWN cell");
        legendItem(x, y2, "issue", "finding (amber robot = ERROR)");
        d.w.close("g");
    }

    /** One legend item; returns where the next one starts. */
    private double legendItem(double x, double y, String icon, String text) {
        SvgWriter w = d.w;
        String ink = d.ink;
        String col = AutoPlanning.Diagram.RENDER_TEXT_COLOR;
        w.open("g", "class", "legend-item", "data-icon", icon);
        switch (icon) {
            case "drive":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", ink, "stroke-width", "3", "stroke-linecap", "round");
                w.arrowhead(x + 24, y, 1, 0, 9, ink);
                break;
            case "approach":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", ink, "stroke-width", "2", "stroke-dasharray", "2 5",
                        "stroke-linecap", "round");
                w.arrowhead(x + 24, y, 1, 0, 8, ink);
                break;
            case "badge":
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "7", "fill", "#ffffff", "stroke", ink, "stroke-width", "2");
                w.element("text", "1", "x", n(x + 12), "y", n(y + 3.5), "font-size", "10", "font-weight", "bold", "text-anchor", "middle", "fill", col);
                break;
            case "robot":
                w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.14", "stroke", ink, "stroke-width", "1.4");
                w.empty("rect", "x", n(x), "y", n(y - 6), "width", "19", "height", "12", "fill", ink, "fill-opacity", CHASSIS_OPACITY);
                // the two corner wedges (robot facing right): frame front at x + 19, tips at x + 24
                w.empty("polygon", "points", n(x + 19) + "," + n(y - 6) + " " + n(x + 24) + "," + n(y - 6) + " " + n(x + 19) + "," + n(y - 2), "fill", WEDGE_FILL);
                w.empty("polygon", "points", n(x + 19) + "," + n(y + 6) + " " + n(x + 24) + "," + n(y + 6) + " " + n(x + 19) + "," + n(y + 2), "fill", WEDGE_FILL);
                // ringed dot = center of rotation, a little nearer the back than the middle
                w.empty("circle", "cx", n(x + 11), "cy", n(y), "r", "2.2", "fill", "#ffffff", "stroke", ink, "stroke-width", "1.2");
                break;
            case "front":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 24), "y2", n(y), "stroke", AutoPlanning.Diagram.RENDER_FRONT_COLOR, "stroke-width", "4.5");
                break;
            case "back":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 24), "y2", n(y), "stroke", AutoPlanning.Diagram.RENDER_BACK_COLOR, "stroke-width", "4.5");
                break;
            case "intake":
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "6.5", "fill", "none", "stroke", ink, "stroke-width", "2", "stroke-dasharray", "5 3");
                break;
            case "shoot":
                w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 14), "y2", n(y), "stroke", ink, "stroke-width", "2.5", "stroke-dasharray", "6 4");
                w.arrowhead(x + 24, y, 1, 0, 9, ink);
                break;
            case "wait":
                w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "6", "fill", "#ffffff", "stroke", ink, "stroke-width", "1.6");
                w.empty("polyline", "points", n(x + 12) + "," + n(y - 4) + " " + n(x + 12) + "," + n(y) + " " + n(x + 15) + "," + n(y + 2), "fill", "none",
                        "stroke", ink, "stroke-width", "1.4", "stroke-linecap", "round");
                break;
            case "park":
                w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.12", "stroke", ink, "stroke-width", "2.4",
                        "stroke-dasharray", "6 3");
                break;
            case "up":
                w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.28", "stroke", ink, "stroke-width", "1.8");
                break;
            case "down":
                w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", "#ffffff", "fill-opacity", "0.35", "stroke", ink,
                        "stroke-width", "1.4", "stroke-dasharray", "5 3");
                break;
            case "issue":
                w.empty("polygon", "points", n(x + 12) + "," + n(y - 8) + " " + n(x + 20) + "," + n(y + 6) + " " + n(x + 4) + "," + n(y + 6), "fill", WARN_COLOR);
                w.element("text", "!", "x", n(x + 12), "y", n(y + 4.6), "font-size", "10", "font-weight", "bold", "text-anchor", "middle", "fill", "#222222");
                break;
            default:
                break;
        }
        w.element("text", text, "x", n(x + 31), "y", n(y + 4), "font-size", "10.5", "fill", col);
        w.close("g");
        return x + 31 + DebugLabels.textWidth(text, 10.5) + 18;
    }

    void footer() {
        d.w.open("g", "id", "footer");
        double y = d.legendTop() + LEGEND_ROW_SPACING_PX + FOOTER_GAP_PX;
        String line1 = "Estimated time " + sec(d.a.totalSeconds()) + " of the " + sec(GameRules.AUTO_DURATION_SEC)
                + " AUTO (placeholder timing)   |   Our AUTO points: " + d.a.points() + "  (LEAVE " + d.a.leavePoints() + ", PARK "
                + d.a.parkPoints() + ", HIVE TIP " + d.a.tipPoints() + ")";
        d.w.element("text", line1, "id", "footer-metrics", "x", "24", "y", n(y), "font-size", n(fitFontPx(line1, 12.0)),
                "font-weight", "bold", "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
        int errors = countOf(Issue.Severity.ERROR);
        int warns = countOf(Issue.Severity.WARN);
        String line2 = "POLLEN: hold " + GameRules.PRELOAD_POLLEN + " at start, +" + d.a.pollenGained() + " taken, -"
                + d.a.pollenShot() + " fired, " + d.a.pollenEnd() + " at the end (balance " + signed(d.a.pollenBalance()) + ")   |   Validator: "
                + (errors + warns == 0 ? "no findings" : errors + " ERROR, " + warns + " WARN")
                // the partner's assumed tip is shown, but never part of our points
                + (d.a.partnerTips() > 0 ? "   |   Partner tip +" + d.a.partnerTipPoints() + " (not ours)" : "");
        d.w.element("text", line2, "id", "footer-pollen", "x", "24", "y", n(y + 16), "font-size", n(fitFontPx(line2, 12.0)), "fill",
                errors > 0 ? ERROR_COLOR : AutoPlanning.Diagram.RENDER_TEXT_COLOR);
        int cap = AutoPlanning.Diagram.RENDER_MAX_ISSUE_LINES;
        int shown = Math.min(d.issues.size(), d.issues.size() > cap ? cap - 1 : cap);
        for (int i = 0; i < shown; i++) {
            Issue is = d.issues.get(i);
            boolean namesStep = is.message.startsWith("step " + is.stepNumber() + " ");
            String where = is.stepIndex < 0 ? "route: " : namesStep ? "" : "step " + is.stepNumber() + ": ";
            String text = (is.isError() ? "ERROR " : "WARN ") + where + is.message;
            if (text.length() > ISSUE_LINE_MAX_CHARS) {
                text = text.substring(0, ISSUE_LINE_MAX_CHARS - 3) + "...";
            }
            d.w.open("g", "class", "issue-line", "data-severity", is.severity.name());
            d.w.element("title", is.toString());
            d.w.element("text", text, "x", "24", "y", n(y + 29 + ISSUE_LINE_SPACING_PX * i), "font-size", "10", "fill", is.isError() ? ERROR_COLOR : "#7a5a00");
            d.w.close("g");
        }
        if (d.issues.size() > shown) {
            d.w.element("text", "+ " + (d.issues.size() - shown) + " more findings (see the gallery page)", "x", "24", "y",
                    n(y + 29 + ISSUE_LINE_SPACING_PX * shown), "font-size", "10", "fill", MUTED_TEXT);
        }
        d.w.close("g");
    }
}
