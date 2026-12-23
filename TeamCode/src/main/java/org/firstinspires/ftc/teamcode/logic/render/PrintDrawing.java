package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/** The print picture: the whole page (title, field, legend, step list) or the field alone. */
final class PrintDrawing extends Drawing {
    /** How much of the ALLIANCE AREA is drawn outside the wall (in). */
    static final double AREA_SHOWN_IN = 6.0;
    /** Room (px) beside, above and below the field in the field-only picture. */
    static final double FIELD_SIDE_ROOM_PX = 30.0;
    static final double FIELD_TOP_ROOM_PX = 32.0;
    static final double FIELD_BOTTOM_ROOM_PX = 60.0;
    /** Top of the page's viewBox (px): the title sits above the rear wall label, at negative y. */
    private static final double TOP_PX = -42.0;
    static final double PAGE_WIDTH_PX = 1320.0;
    /** Left edge (px) of the step list. */
    static final double PANEL_X_PX = 872.0;
    static final double MARGIN_PX = 24.0;
    private static final double TITLE_PX = 25.0;
    private static final double INFO_PX = 16.0;
    private static final double START_FILL = 0.18;

    /** True for the whole page, false for the field alone. */
    private final boolean page;
    final PrintLabels labels = new PrintLabels(this);
    final PrintField field = new PrintField(this);
    final PrintLegs legs = new PrintLegs(this);
    final PrintInset inset = new PrintInset(this);
    PrintObstacles obstacles;
    /** True while the inset is drawn (no words there). */
    boolean inInset;

    PrintDrawing(AutoRoute route, RouteAnalysis analysis, int menuNumber, boolean page) {
        super(route, analysis, menuNumber);
        this.page = page;
    }

    String draw() {
        obstacles = new PrintObstacles(this);
        if (page) {
            title();
        }
        field.floor();
        field.structures();
        inset.plan();
        route();
        double[] vb;
        if (page) {
            double legendBottom = PrintLegend.draw(w, PrintLegend.used(this), MARGIN_PX, yBottom + 84.0, PANEL_X_PX - 2.0 * MARGIN_PX);
            double bottom = Math.max(legendBottom, PrintLegend.stepList(this));
            vb = new double[] {0.0, TOP_PX, PAGE_WIDTH_PX, Math.ceil(bottom + 16.0 - TOP_PX)};
        } else {
            vb = new double[] {x0 - len(AREA_SHOWN_IN) - FIELD_SIDE_ROOM_PX, yTop - FIELD_TOP_ROOM_PX,
                    RouteSvgRenderer.FIELD_VIEW_WIDTH_PX, RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX};
        }
        return head(vb) + w.toString() + "</svg>\n";
    }
    /** The svg tag, its title and description, and the background. */
    private String head(double[] vb) {
        SvgWriter h = new SvgWriter();
        String box = n(vb[0]) + " " + n(vb[1]) + " " + n(vb[2]) + " " + n(vb[3]);
        h.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", box, "width", n(vb[2]), "height", n(vb[3]), "role", "img",
                "aria-labelledby", "svg-title svg-desc", "font-family", FONT, "data-style", page ? "print" : "field");
        h.element("title", RouteSvgRenderer.heading(route, menuNumber) + " - " + alliance + " alliance", "id", "svg-title");
        StringBuilder d = new StringBuilder();
        d.append("Top view of the BIOBUZZ field, audience at the bottom, red alliance on the left. ");
        d.append(steps.title()).append(" for the ").append(alliance).append(" alliance: ").append(steps.summary(alliance)).append(". Steps: ");
        for (RouteStepList.Line line : steps.lines()) {
            d.append(line.number == 1 ? "" : "; ").append(line.number).append(' ').append(line.fullText());
        }
        d.append('.');
        if (!steps.partnerNote().isEmpty()) {
            d.append(' ').append(steps.partnerNote());
        }
        h.element("desc", d.toString(), "id", "svg-desc");
        h.empty("rect", "id", "background", "x", n(vb[0]), "y", n(vb[1]), "width", n(vb[2]), "height", n(vb[3]), "fill",
                AutoPlanning.Diagram.RENDER_BACKGROUND);
        return h.toString();
    }

    private void title() {
        labels.fixed("title", "title", steps.title(), MARGIN_PX, TOP_PX + 30.0, TITLE_PX, true, "start", CHROME_HEADING, 0.0, false);
        String who = alliance + " alliance";
        String rest = "   |   " + steps.summary(alliance).replace("  |  ", "   |   ");
        double y = TOP_PX + 56.0;
        double wd = TextMetrics.width(who, INFO_PX, true) + TextMetrics.width(rest, INFO_PX, false);
        obstacles.textBoxes.add(new double[] {MARGIN_PX, y - TextMetrics.ascent(INFO_PX), MARGIN_PX + wd, y + TextMetrics.descent(INFO_PX)});
        w.openInline("text", "id", "info", "class", "info", "x", n(MARGIN_PX), "y", n(y), "font-family", FONT, "font-size", n(INFO_PX),
                "fill", CHROME_TEXT);
        w.inlineElement("tspan", who, "font-weight", "bold", "fill", ink);
        w.text(rest);
        w.closeInline("text");
    }

    private void route() {
        // nothing of the route is drawn past the walls (an intake ring by a corner would cross the tile letters)
        w.open("clipPath", "id", "field-clip");
        w.empty("rect", "x", n(x0 - 2), "y", n(yTop - 2), "width", n(fieldPx + 4), "height", n(fieldPx + 4));
        w.close("clipPath");
        w.open("g", "id", "route", "data-ink", ink, "data-alliance", alliance.name(), "data-route", route.id(), "clip-path", "url(#field-clip)");
        field.partnerSpot();
        routeArt();
        labels.drawCellLabels();
        inset.draw();
        new PrintBadges(this).draw();
        w.close("g");
    }

    @Override
    void driveLeg(RouteAnalysis.StepInfo info) {
        legs.draw(info);
    }

    @Override
    void noTipLegs() {
        legs.drawNoTipRun();
    }

    @Override
    void piecesOnTop() {
        field.piecesOnTop();
    }

    @Override
    String stepTitle(RouteAnalysis.StepInfo info) {
        return "step " + (info.index + 1) + ": " + steps.lines().get(info.index).fullText();    // plain words only
    }

    @Override
    String approachTitle(RouteAnalysis.StepInfo info) {
        return stepTitle(info);
    }

    @Override
    String moveInk() {
        return P_MUTED;
    }

    /** The start robot is green and the most solid. */
    @Override
    void startRobot(RouteAnalysis.StepInfo info, Pose2 p) {
        robot("outline", p, P_START, START_FILL, 2.2);
        chevron(p);
    }

    /** One dashed outline over the start robot; else a red robot (like PathPlanner's goal state). */
    @Override
    void endRobot(RouteAnalysis.StepInfo info, Pose2 p) {
        if (p.distanceTo(route.startPose()) >= 8.0) {
            robot("outline", p, P_END, 0.12, 2.2);
            return;
        }
        w.empty("polygon", "class", "outline", "points", points(Footprint.of(p)), "fill", "none", "stroke", P_END, "stroke-width", "2.2",
                "stroke-dasharray", "6 4", "stroke-linejoin", "round");
        // the start robot's front stays readable over the end outline
        Pose2 start = route.startPose();
        frontLine(start, P_START, "4.4");
        chevron(start);
    }

    /** Like PathPlanner: an outline, the FRONT (intake) edge twice as thick, and a small ring at its middle. */
    private void robot(String cls, Pose2 pose, String color, double fill, double width) {
        Footprint fp = Footprint.of(pose);
        w.empty("polygon", "class", cls, "points", points(fp), "fill", color, "fill-opacity", n(fill), "stroke", color, "stroke-width", n(width),
                "stroke-linejoin", "round");
        frontLine(pose, color, n(width * 2.0));
        Point2 c0 = fp.corner(0);
        Point2 c3 = fp.corner(3);
        w.empty("circle", "class", "front-dot", "cx", n(sx((c0.x + c3.x) / 2.0)), "cy", n(sy((c0.y + c3.y) / 2.0)), "r", "3", "fill", "#ffffff",
                "stroke", color, "stroke-width", "1.5");
    }

    private void frontLine(Pose2 pose, String color, String width) {
        Footprint fp = Footprint.of(pose);
        w.empty("line", "class", "front-edge", "x1", n(sx(fp.corner(0).x)), "y1", n(sy(fp.corner(0).y)), "x2", n(sx(fp.corner(3).x)),
                "y2", n(sy(fp.corner(3).y)), "stroke", color, "stroke-width", width, "stroke-linecap", "round");
    }

    /** An open chevron by the front edge: the way the start robot faces (not a drive arrow). */
    void chevron(Pose2 p) {
        double dirX = Math.cos(p.heading);
        double dirY = -Math.sin(p.heading);
        double cx = sx(p.x);
        double cy = sy(p.y);
        double reach = len(Footprint.frontExtentIn()) - 5.0;
        double tipX = cx + dirX * (reach - 6.0);
        double tipY = cy + dirY * (reach - 6.0);
        double baseX = cx + dirX * (reach - 17.0);
        double baseY = cy + dirY * (reach - 17.0);
        w.empty("polyline", "class", "heading-arrow", "points", n(baseX - dirY * 10.0) + "," + n(baseY + dirX * 10.0) + " " + n(tipX) + ","
                + n(tipY) + " " + n(baseX + dirY * 10.0) + "," + n(baseY - dirX * 10.0), "fill", "none", "stroke", P_START,
                "stroke-width", "2.4",
                "stroke-linecap", "round", "stroke-linejoin", "round");
    }

    /** The pick-up ring (solid for a FLOWER collect, dashed else) and the straight arrows; no robot here. */
    @Override
    void intake(RouteAnalysis.StepInfo info) {
        Step.Intake in = (Step.Intake) info.step;
        double radius = ringRadius(in);
        boolean flower = in.source() == IntakeSource.FLOWER;
        String color = flower ? P_FLOWER : P_PICKUP;
        w.open("g", "class", "intake", "data-step", Integer.toString(info.index + 1), "data-source", in.source().name());
        w.element("title", stepTitle(info));
        Point2 rc = ringCenter(in);
        String ringPath = clippedRing(rc, radius);
        if (ringPath != null) {
            // the part of the ring past a wall is left out
            w.empty("path", "class", "intake-ring", "data-cx", n(sx(in.target().x)), "data-cy", n(sy(in.target().y)), "data-r", n(len(radius)),
                    "d", ringPath, "fill", "none", "stroke", color, "stroke-width", "2.2", "stroke-dasharray", flower ? null : "6 4");
        } else {
            w.empty("circle", "class", "intake-ring", "cx", n(sx(rc.x)), "cy", n(sy(rc.y)), "r", n(len(radius)), "fill",
                    "none", "stroke", color, "stroke-width", "2.2", "stroke-dasharray", flower ? null : "6 4");
        }
        if (info.collect != null) {
            collectArrows(info, info.collect);
        }
        if (info.straightPickup != null) {
            straightIn(info, info.straightPickup);
        }
        w.close("g");
    }

    /** The ring's center, moved in from the walls so the whole ring is inside the field. */
    Point2 ringCenter(Step.Intake in) {
        Point2 c = in.target();
        double r = ringRadius(in) + 0.6;
        double size = f.model().size();
        return new Point2(Math.max(r, Math.min(size - r, c.x)), Math.max(r, Math.min(size - r, c.y)));
    }

    /** The ring (radius in) as arcs inside the field, or null if the whole ring is inside. */
    String clippedRing(Point2 c, double radiusIn) {
        int n = 96;
        double size = f.model().size();
        boolean[] inside = new boolean[n];
        boolean all = true;
        boolean none = true;
        for (int i = 0; i < n; i++) {
            double t = 2.0 * Math.PI * i / n;
            double x = c.x + radiusIn * Math.cos(t);
            double y = c.y + radiusIn * Math.sin(t);
            inside[i] = x >= 0.3 && x <= size - 0.3 && y >= 0.3 && y <= size - 0.3;
            all &= inside[i];
            none &= !inside[i];
        }
        if (all) {
            return null;
        }
        if (none) {
            return "M " + n(sx(c.x)) + " " + n(sy(c.y));
        }
        int first = 0;
        while (inside[first]) {
            first++;      // start the walk at a point outside, so no run is split in two
        }
        StringBuilder d = new StringBuilder();
        boolean drawing = false;
        for (int k = 1; k <= n; k++) {
            int i = (first + k) % n;
            if (inside[i]) {
                double t = 2.0 * Math.PI * i / n;
                d.append(d.length() == 0 ? "" : " ").append(drawing ? "L " : "M ").append(n(sx(c.x + radiusIn * Math.cos(t)))).append(' ')
                        .append(n(sy(c.y + radiusIn * Math.sin(t))));
                drawing = true;
            } else {
                drawing = false;
            }
        }
        return d.toString();
    }

    /** In and back out on the same line: one short arrow with a head at each end. */
    @Override
    void straightLines(Pose2 a0, Pose2 a1, Pose2 out) {
        double ux = sx(a1.x) - sx(out.x);
        double uy = sy(a1.y) - sy(out.y);
        double norm = Math.hypot(ux, uy);
        if (norm > 1.0) {
            ux /= norm;
            uy /= norm;
            w.empty("line", "class", "straight-in-arrow", "x1", n(sx(out.x) + ux * 6.0), "y1", n(sy(out.y) + uy * 6.0), "x2", n(sx(a1.x) - ux * 6.0),
                    "y2", n(sy(a1.y) - uy * 6.0), "stroke", P_PICKUP, "stroke-width", "2.6", "stroke-linecap", "round");
            w.arrowhead(sx(a1.x), sy(a1.y), ux, uy, 8.0, P_PICKUP);
            w.arrowhead(sx(out.x), sy(out.y), -ux, -uy, 8.0, P_PICKUP);
        }
    }

    /** A shot only for "no tip seen" is gray with the no-tip dashes; the open head differs from a move in black and white. */
    @Override
    void shotLine(RouteAnalysis.StepInfo info, double lx, double ly, double ax, double ay, double ux, double uy) {
        boolean gray = noTip(info);
        String shotInk = gray ? P_NO_TIP : P_SHOT;
        w.empty("line", "class", gray ? "shot no-tip" : "shot", "x1", n(lx), "y1", n(ly), "x2", n(ax - ux * 11), "y2", n(ay - uy * 11),
                "stroke", shotInk, "stroke-width", "2.2", "stroke-dasharray", gray ? "7 5" : "6 4", "stroke-linecap", "round");
        w.hollowArrowhead(ax, ay, ux, uy, 11.0, shotInk);
    }

    /** Where the shot arrow ends: where the line to the aim point enters the drawn cell, so the head stays clear of its words. */
    @Override
    Point2 shotTip(Point2 launch, Point2 aim, Side target) {
        Rect r = f.cellPlan(alliance, target, target == f.model().initialUpSide(alliance));
        double dx = aim.x - launch.x;
        double dy = aim.y - launch.y;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {launch.x - r.minX, r.maxX - launch.x, launch.y - r.minY, r.maxY - launch.y};
        double t0 = 0.0;
        double t1 = 1.0;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) {
                if (q[i] < 0.0) {
                    return aim;        // parallel to this edge and outside it: never enters
                }
            } else if (p[i] < 0.0) {
                t0 = Math.max(t0, q[i] / p[i]);
            } else {
                t1 = Math.min(t1, q[i] / p[i]);
            }
        }
        if (t0 > t1 || t0 <= 1e-6) {
            return aim;                // misses the cell, or starts inside it
        }
        return new Point2(launch.x + dx * t0, launch.y + dy * t0);
    }
}
