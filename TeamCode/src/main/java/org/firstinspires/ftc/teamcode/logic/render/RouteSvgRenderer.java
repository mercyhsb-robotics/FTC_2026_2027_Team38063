package org.firstinspires.ftc.teamcode.logic.render;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Draws an {@link AutoRoute} as an SVG: top view of the field, AUDIENCE at the BOTTOM, red alliance on the LEFT.
 * The SVG ids and classes are used by tests: do not rename them.
 */
public final class RouteSvgRenderer {
    private RouteSvgRenderer() {
    }

    /** The ink colour of routes of this alliance. */
    public static String inkFor(Alliance alliance) {
        return alliance == Alliance.RED ? AutoPlanning.Diagram.RENDER_INK_RED : AutoPlanning.Diagram.RENDER_INK_BLUE;
    }

    /** The print picture (a RED route is turned half a turn for BLUE). */
    public static String render(AutoRoute route, Alliance alliance) {
        return render(route, alliance, new TimingModel(), RouteCatalog.menuNumber(route.id()));
    }

    /** The print picture with "Route {@code menuNumber}" in the title (0 = no number). */
    public static String render(AutoRoute route, Alliance alliance, TimingModel timing, int menuNumber) {
        AutoRoute own = route.forAlliance(alliance);
        return new PrintDrawing(own, analyze(own, timing), menuNumber, true).draw();
    }

    /** The print field alone (no title, legend or step list), {@link #FIELD_VIEW_WIDTH_PX} x {@link #FIELD_VIEW_HEIGHT_PX}. */
    public static String renderField(AutoRoute route, Alliance alliance, TimingModel timing) {
        return fieldDrawing(route, alliance, timing).draw();
    }

    private static PrintDrawing fieldDrawing(AutoRoute route, Alliance alliance, TimingModel timing) {
        AutoRoute own = route.forAlliance(alliance);
        return new PrintDrawing(own, analyze(own, timing), RouteCatalog.menuNumber(route.id()), false);
    }

    private static RouteAnalysis analyze(AutoRoute own, TimingModel timing) {
        return RouteAnalysis.of(own, new FieldModel(), timing);
    }

    /** One legend for many routes (every symbol any of their pictures uses) in {@code columns} columns, for a key page. */
    public static String renderKey(List<AutoRoute> routes, Alliance alliance, TimingModel timing, int columns) {
        List<List<String[]>> legends = new ArrayList<List<String[]>>();
        for (AutoRoute route : routes) {
            legends.add(PrintLegend.used(fieldDrawing(route, alliance, timing)));
        }
        return PrintLegend.key(legends, columns);
    }

    /** The programmer picture: validator findings, rule codes and step labels (never printed). */
    public static String renderDebug(AutoRoute route, Alliance alliance) {
        AutoRoute own = route.forAlliance(alliance);
        return new DebugDrawing(own, own.analyze(), new RouteValidator().validate(own), false, RouteCatalog.menuNumber(route.id())).draw();
    }

    /** The programmer picture with findings the caller has; {@code startBands} tints the legal start stretches (G304). */
    public static String renderDebug(AutoRoute route, Alliance alliance, List<Issue> issues, TimingModel timing, boolean startBands, int menuNumber) {
        AutoRoute own = route.forAlliance(alliance);
        return new DebugDrawing(own, analyze(own, timing), issues, startBands, menuNumber).draw();
    }

    /** "Route 2: MENU NAME | full title", or the full title alone when it has no menu number (0). */
    static String heading(AutoRoute route, int menuNumber) {
        return menuNumber <= 0 ? route.title() : "Route " + menuNumber + ": " + RouteMenuNames.of(route) + " | " + route.title();
    }

    static String sec(double v) {
        return String.format(Locale.ROOT, "%.1f s", v);
    }

    static String signed(int v) {
        return v > 0 ? "+" + v : Integer.toString(v);
    }

    // ---- colors both styles use ----
    static final String FONT = "Roboto, Helvetica, Arial, sans-serif";
    static final String CHROME_HEADING = "#15181D";
    static final String CHROME_TEXT = "#000000";
    static final String MUTED_TEXT = "#555555";
    static final String HIGHLIGHT = "#ffffff";
    static final String FLOWER_STROKE = "#b26a00";
    static final String POLLEN_FILL = "#f2c230";
    static final String POLLEN_STROKE = "#a67c00";
    static final String WARN_COLOR = "#f9a825";
    static final String ERROR_COLOR = "#b71c1c";
    static final String WEDGE_FILL = "#37474f";
    static final String CHASSIS_OPACITY = "0.2";

    // print: a light floor, one color per kind of step
    static final String P_BORDER = "#474747";
    static final String P_MUTED = "#6b7280";
    /** A step only for "no tip seen" (light gray, dashed). */
    static final String P_NO_TIP = "#9ca3af";
    static final String P_START = "#2e7d32";
    static final String P_END = "#c62828";
    /** The robot half way through a turn on a drive. */
    static final String P_TURN = "#6c5ce7";
    static final String P_DRIVE = "#37474f";
    static final String P_SHOT = "#1565c0";
    static final String P_PICKUP = "#00695c";
    static final String P_FLOWER = "#bf360c";
    static final String P_WAIT = "#5d4037";

    /** Print: the color of a step's number (white text reads on each, contrast 4.5:1 or more). */
    public static String kindColor(StepKind kind, boolean flower) {
        switch (kind) {
            case START:
                return P_START;
            case SHOOT:
                return P_SHOT;
            case INTAKE:
                return flower ? P_FLOWER : P_PICKUP;
            case PARK:
                return P_END;
            case DRIVE:
                return P_DRIVE;
            default:
                return P_WAIT;
        }
    }

    /** Width and height (px) of the {@link #renderField} viewBox. */
    public static final double FIELD_VIEW_WIDTH_PX = FieldGeometry.SIZE_IN * AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN
            + 2.0 * (PrintDrawing.AREA_SHOWN_IN * AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN + PrintDrawing.FIELD_SIDE_ROOM_PX);
    public static final double FIELD_VIEW_HEIGHT_PX = FieldGeometry.SIZE_IN * AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN
            + PrintDrawing.FIELD_TOP_ROOM_PX + PrintDrawing.FIELD_BOTTOM_ROOM_PX;
}
