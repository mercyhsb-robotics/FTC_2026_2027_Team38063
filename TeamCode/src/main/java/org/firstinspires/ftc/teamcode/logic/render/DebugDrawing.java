package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/** The programmer picture: validator findings, legal start stretches, rule codes and step labels on the field (never printed). */
final class DebugDrawing extends Drawing {
    private static final double BROKEN_FILL_OPACITY = 0.3;

    final List<Issue> issues;
    private final boolean startBands;
    final DebugLabels labels = new DebugLabels(this);

    DebugDrawing(AutoRoute route, RouteAnalysis analysis, List<Issue> issues, boolean startBands, int menuNumber) {
        super(route, analysis, menuNumber);
        this.issues = issues;
        this.startBands = startBands;
    }

    String draw() {
        DebugPage page = new DebugPage(this);
        DebugField field = new DebugField(this);
        page.header();
        w.empty("rect", "id", "background", "x", "0", "y", "0", "width", n(AutoPlanning.Diagram.RENDER_CANVAS_PX),
                "height", n(AutoPlanning.Diagram.RENDER_CANVAS_PX), "fill", AutoPlanning.Diagram.RENDER_BACKGROUND);
        page.title();
        field.floor();
        field.structures();
        if (startBands) {
            field.startBands();
        }
        w.open("g", "id", "route", "data-ink", ink, "data-alliance", alliance.name(), "data-route", route.id());
        routeArt();
        labels.draw();
        w.close("g");
        page.legend();
        page.footer();
        w.close("svg");
        return w.toString();
    }

    /** Where the legend starts (px). */
    double legendTop() {
        return yBottom + AutoPlanning.Diagram.RENDER_LEGEND_GAP_PX;
    }
    @Override
    void driveLeg(RouteAnalysis.StepInfo info) {
        DrivePath path = info.path;
        double length = path.length();
        w.open("g", "class", "drive-leg", "data-step", Integer.toString(info.index + 1), "data-mode", ((Step.Drive) info.step).mode().name());
        w.element("title", stepTitle(info));
        if (noTip(info)) {
            // only if no tip is seen: the full plan skips this leg
            linePath("leg no-tip", path, P_NO_TIP, "3", "7 5");
            if (length > 1.0) {
                arrowAt(path, length, 10.0, P_NO_TIP);
            }
        } else {
            linePath("leg", path, ink, "3", null);
            if (length > 1.0) {
                if (length > 24.0) {
                    arrowAt(path, length * 0.5, 10.0, ink);
                }
                arrowAt(path, length, 10.0, ink);
            }
        }
        w.close("g");
    }

    /** Route notes are written in RED words, so the BLUE picture leaves them out. */
    @Override
    String stepTitle(RouteAnalysis.StepInfo info) {
        boolean note = alliance == Alliance.RED && !info.step.note().isEmpty();
        return "step " + (info.index + 1) + ": " + info.step.describe() + String.format(Locale.ROOT, " (t = %.1f to %.1f s)",
                info.startSec, info.endSec()) + (note ? " - " + info.step.note() : "");
    }

    @Override
    String approachTitle(RouteAnalysis.StepInfo info) {
        return "step " + (info.index + 1) + ": move to the pose of " + info.step.kind();
    }

    @Override
    String moveInk() {
        return ink;
    }

    @Override
    void startRobot(RouteAnalysis.StepInfo info, Pose2 p) {
        footprint(p, 0.14, false, broken(info));
        double dirX = Math.cos(p.heading);
        double dirY = -Math.sin(p.heading);
        double cx = sx(p.x);
        double cy = sy(p.y);
        double reach = len(Footprint.frontExtentIn()) - 5.0;
        w.empty("line", "class", "heading-arrow", "x1", n(cx + dirX * 11), "y1", n(cy + dirY * 11), "x2", n(cx + dirX * (reach - 8)), "y2",
                n(cy + dirY * (reach - 8)), "stroke", ink, "stroke-width", "2.5");
        w.arrowhead(cx + dirX * reach, cy + dirY * reach, dirX, dirY, 10.0, ink);
    }

    @Override
    void intake(RouteAnalysis.StepInfo info) {
        Step.Intake in = (Step.Intake) info.step;
        FlowerCollectPlan collect = info.collect;
        w.open("g", "class", "intake", "data-step", Integer.toString(info.index + 1), "data-source", in.source().name());
        w.element("title", stepTitle(info) + (collect == null ? "" : " - " + info.pickupText()));
        // a FLOWER collect is drawn at the end of its drive in (front at the plate edge)
        Pose2 shown = collect != null ? collect.collected : in.robotPose();
        if (shown != null) {
            footprint(shown, 0.07, true, broken(info));
        }
        if (collect != null) {
            // the extended shovel, see-through, in front of the frame
            w.empty("polygon", "class", "shovel", "points", points(Footprint.shovelOut(collect.collected)), "fill", ink, "fill-opacity", "0.18",
                    "stroke", ink, "stroke-width", "1.4", "stroke-dasharray", "4 2", "stroke-linejoin", "round");
        }
        w.empty("circle", "class", "intake-ring", "cx", n(sx(in.target().x)), "cy", n(sy(in.target().y)), "r", n(len(ringRadius(in))), "fill",
                "none", "stroke", ink, "stroke-width", "2.5", "stroke-dasharray", "7 4");
        if (collect != null) {
            collectArrows(info, collect);
        }
        if (info.straightPickup != null) {
            straightIn(info, info.straightPickup);
        }
        w.close("g");
    }

    /** A solid arrow for the drive in and a dotted one, drawn beside it, for the back-out. */
    @Override
    void straightLines(Pose2 a0, Pose2 a1, Pose2 r1) {
        double ux = sx(a1.x) - sx(a0.x);
        double uy = sy(a1.y) - sy(a0.y);
        double norm = Math.hypot(ux, uy);
        if (norm > 1.0) {
            w.empty("line", "class", "straight-in-arrow", "x1", n(sx(a0.x)), "y1", n(sy(a0.y)), "x2", n(sx(a1.x) - ux / norm * 6.0), "y2",
                    n(sy(a1.y) - uy / norm * 6.0), "stroke", ink, "stroke-width", "3", "stroke-linecap", "round");
            w.arrowhead(sx(a1.x), sy(a1.y), ux / norm, uy / norm, 9.0, ink);
        }
        double rx = sx(r1.x) - sx(a1.x);
        double ry = sy(r1.y) - sy(a1.y);
        double rn = Math.hypot(rx, ry);
        if (rn > 1.0) {
            double ox = -ry / rn * 5.0;
            double oy = rx / rn * 5.0;
            w.empty("line", "class", "back-out-arrow", "x1", n(sx(a1.x) + ox), "y1", n(sy(a1.y) + oy), "x2", n(sx(r1.x) + ox - rx / rn * 5.0),
                    "y2", n(sy(r1.y) + oy - ry / rn * 5.0), "stroke", ink, "stroke-width", "2", "stroke-dasharray", "2 4", "stroke-linecap", "round");
            w.arrowhead(sx(r1.x) + ox, sy(r1.y) + oy, rx / rn, ry / rn, 7.0, ink);
        }
    }

    @Override
    String shotTitle(RouteAnalysis.StepInfo info) {
        return stepTitle(info) + (info.shootPoseIsNominal ? " - pose drawn is the nominal standoff pose; the solver picks the real one" : "");
    }

    @Override
    void shotRobot(RouteAnalysis.StepInfo info, Pose2 stand) {
        footprint(stand, 0.10, info.shootPoseIsNominal, broken(info));
    }

    @Override
    void shotLine(RouteAnalysis.StepInfo info, double lx, double ly, double ax, double ay, double ux, double uy) {
        w.empty("line", "class", "shot", "x1", n(lx), "y1", n(ly), "x2", n(ax - ux * 9), "y2", n(ay - uy * 9), "stroke", ink,
                "stroke-width", "2.5", "stroke-dasharray", "8 5", "stroke-linecap", "round");
        w.arrowhead(ax, ay, ux, uy, 10.0, ink);
    }

    /** A bold dashed outline with the robot's parts. */
    @Override
    void endRobot(RouteAnalysis.StepInfo info, Pose2 p) {
        boolean broken = broken(info);
        Footprint fp = Footprint.of(p);
        w.empty("polygon", "class", broken ? "outline error" : "outline", "points", points(fp), "fill", broken ? WARN_COLOR : ink,
                "fill-opacity", n(broken ? BROKEN_FILL_OPACITY : 0.12), "stroke", broken ? WARN_COLOR : ink, "stroke-width", broken ? "3.8" : "3",
                "stroke-dasharray", "9 4", "stroke-linejoin", "round");
        robotParts(p, fp);
    }

    /** True if the validator found an ERROR at this step. */
    private boolean broken(RouteAnalysis.StepInfo info) {
        for (Issue i : issues) {
            if (i.stepIndex == info.index && i.isError()) {
                return true;
            }
        }
        return false;
    }

    /** The robot to scale; {@code broken} (an ERROR) is amber. */
    private void footprint(Pose2 pose, double fillOpacity, boolean dashed, boolean broken) {
        Footprint fp = Footprint.of(pose);
        w.empty("polygon", "class", broken ? "outline error" : "outline", "points", points(fp), "fill", broken ? WARN_COLOR : ink,
                "fill-opacity", n(broken ? Math.max(fillOpacity, BROKEN_FILL_OPACITY) : fillOpacity), "stroke", broken ? WARN_COLOR : ink,
                "stroke-width", broken ? "3.4" : "1.8", "stroke-dasharray", dashed ? "6 3" : null, "stroke-linejoin", "round");
        robotParts(pose, fp);
    }

    /** Inside the outline: chassis, front and back edges, the two corner wedges (over the front edge) and the pose marker. */
    private void robotParts(Pose2 pose, Footprint fp) {
        w.empty("polygon", "class", "chassis", "points", points(Footprint.chassis(pose)), "fill", ink, "fill-opacity", CHASSIS_OPACITY,
                "stroke", ink, "stroke-width", "0.8", "stroke-linejoin", "round");
        edge("front-edge", fp, 0, 3, AutoPlanning.Diagram.RENDER_FRONT_COLOR);
        edge("back-edge", fp, 1, 2, AutoPlanning.Diagram.RENDER_BACK_COLOR);
        String[] sides = {"LEFT", "RIGHT"};
        List<ConvexPolygon> wedges = Footprint.wedges(pose);
        for (int i = 0; i < wedges.size(); i++) {
            w.empty("polygon", "class", "wedge", "data-side", sides[i], "points", points(wedges.get(i)), "fill", WEDGE_FILL, "fill-opacity", "0.88",
                    "stroke", WEDGE_FILL, "stroke-width", "0.8", "stroke-linejoin", "round");
        }
        poseMarker(pose);
    }

    private void edge(String cls, Footprint fp, int from, int to, String color) {
        w.empty("line", "class", cls, "x1", n(sx(fp.corner(from).x)), "y1", n(sy(fp.corner(from).y)), "x2", n(sx(fp.corner(to).x)),
                "y2", n(sy(fp.corner(to).y)), "stroke", color, "stroke-width", "4.5");
    }

    /** The robot's POSITION: its center of rotation (ringed dot with a cross), not the middle of the outline. */
    void poseMarker(Pose2 pose) {
        double cx = sx(pose.x);
        double cy = sy(pose.y);
        double r = AutoPlanning.Diagram.RENDER_POSE_MARK_RADIUS_PX;
        w.open("g", "class", "pose-point", "data-x", n(pose.x), "data-y", n(pose.y));
        w.empty("circle", "cx", n(cx), "cy", n(cy), "r", n(r), "fill", "#ffffff", "fill-opacity", "0.92", "stroke", ink, "stroke-width", "1.6");
        w.empty("line", "x1", n(cx - r), "y1", n(cy), "x2", n(cx + r), "y2", n(cy), "stroke", ink, "stroke-width", "1");
        w.empty("line", "x1", n(cx), "y1", n(cy - r), "x2", n(cx), "y2", n(cy + r), "stroke", ink, "stroke-width", "1");
        w.close("g");
    }
}
