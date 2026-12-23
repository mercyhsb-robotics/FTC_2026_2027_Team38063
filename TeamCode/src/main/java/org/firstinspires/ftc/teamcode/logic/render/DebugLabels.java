package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/** The programmer picture's step numbers, step labels and finding marks. */
final class DebugLabels {
    private static final double BADGE_R = AutoPlanning.Diagram.RENDER_BADGE_RADIUS_PX;
    private static final double FONT_PX = AutoPlanning.Diagram.RENDER_FONT_PX;

    private final DebugDrawing d;
    private final List<double[]> badges = new ArrayList<double[]>();     // {x, y}
    /** Text already placed {x0, y0, x1, y1}. */
    final List<double[]> boxes = new ArrayList<double[]>();
    private final Set<String> labelledNominal = new HashSet<String>();

    DebugLabels(DebugDrawing d) {
        this.d = d;
    }

    static double textWidth(String text, double size) {
        return text.length() * size * AutoPlanning.Diagram.RENDER_LABEL_CHAR_WIDTH_EM;
    }
    /** Every step number first, so labels can keep off all of them; then the labels and finding marks. */
    void draw() {
        // reserve every badge first, so labels can avoid all of them
        List<double[]> placed = new ArrayList<double[]>();
        for (RouteAnalysis.StepInfo info : d.drawn) {
            double[] p = placeBadge(d.badgeAnchor(info));
            badges.add(p);
            placed.add(p);
        }
        d.w.open("g", "id", "badges");
        for (RouteAnalysis.StepInfo info : d.drawn) {
            double[] p = placed.get(info.index);
            d.w.open("g", "class", "badge", "data-step", Integer.toString(info.index + 1), "data-kind", info.step.kind().name());
            d.w.element("title", d.stepTitle(info));
            d.w.empty("circle", "cx", n(p[0]), "cy", n(p[1]), "r", n(BADGE_R), "fill", HIGHLIGHT, "stroke", d.ink, "stroke-width", "2.5");
            d.w.element("text", Integer.toString(info.index + 1), "x", n(p[0]), "y", n(p[1] + 3.8), "font-size", "11", "font-weight", "bold",
                    "text-anchor", "middle", "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
            d.w.close("g");
        }
        d.w.close("g");
        d.w.open("g", "id", "step-labels");
        for (RouteAnalysis.StepInfo info : d.drawn) {
            stepLabel(info, placed.get(info.index));
        }
        d.w.close("g");
        d.w.open("g", "id", "issue-marks");
        for (RouteAnalysis.StepInfo info : d.drawn) {
            issueMark(info, placed.get(info.index));
        }
        d.w.close("g");
    }

    /** The first free spot around the wanted one, so numbers of steps at the same place fan out. */
    double[] placeBadge(double[] want) {
        double minGap = BADGE_R * 2 + 1.5;
        for (int ring = 0; ring < 6; ring++) {
            int slots = ring == 0 ? 1 : 8;
            for (int k = 0; k < slots; k++) {
                double angle = Math.toRadians(-45.0 + 45.0 * k);
                double r = ring * (BADGE_R * 2 + 2);
                double x = want[0] + r * Math.cos(angle);
                double y = want[1] + r * Math.sin(angle);
                boolean free = true;
                for (double[] b : badges) {
                    if (Math.hypot(b[0] - x, b[1] - y) < minGap) {
                        free = false;
                        break;
                    }
                }
                if (free) {
                    return new double[] {x, y};
                }
            }
        }
        return want;
    }

    /** A free place for a label near an anchor: {x, y, 0 start | 1 middle | 2 end}. */
    double[] placeLabel(String text, double size, double ax, double ay) {
        double wd = textWidth(text, size);
        double ht = size + 2;
        double[][] candidates = {{15, 18, 0}, {15, -9, 0}, {-15, 18, 2}, {-15, -9, 2}, {0, 30, 1}, {0, -20, 1}, {32, 5, 0}, {-32, 5, 2}};
        for (int scale = 1; scale <= 3; scale++) {
            for (double[] c : candidates) {
                double x = ax + c[0] * scale;
                double y = ay + c[1] * scale;
                double left = c[2] == 0 ? x : c[2] == 1 ? x - wd / 2 : x - wd;
                double[] box = {left, y - ht + 2, left + wd, y + 3};
                if (box[0] < 3 || box[2] > AutoPlanning.Diagram.RENDER_CANVAS_PX - 3 || box[1] < 4 || box[3] > d.legendTop() - DebugPage.FOOTER_GAP_PX) {
                    continue;
                }
                if (collides(box)) {
                    continue;
                }
                boxes.add(box);
                return new double[] {x, y, c[2]};
            }
        }
        double x = ax + 15;
        double y = ay + 18;
        boxes.add(new double[] {x, y - ht + 2, x + wd, y + 3});
        return new double[] {x, y, 0};
    }

    boolean collides(double[] box) {
        for (double[] o : boxes) {
            if (box[0] < o[2] && box[2] > o[0] && box[1] < o[3] && box[3] > o[1]) {
                return true;
            }
        }
        for (double[] b : badges) {
            if (box[0] < b[0] + BADGE_R && box[2] > b[0] - BADGE_R && box[1] < b[1] + BADGE_R
                    && box[3] > b[1] - BADGE_R) {
                return true;
            }
        }
        return false;
    }

    void label(String text, double ax, double ay, boolean small) {
        double size = small ? FONT_PX - 1.0 : FONT_PX;
        labelText("step-label", text, placeLabel(text, size, ax, ay), size);
    }

    /** Bold ink text with a white halo at {@code at} from {@link #placeLabel}. */
    void labelText(String cls, String text, double[] at, double size) {
        String anchor = at[2] == 0 ? "start" : at[2] == 1 ? "middle" : "end";
        d.w.element("text", text, "class", cls, "x", n(at[0]), "y", n(at[1]), "font-size", n(size), "font-weight", "bold", "fill", d.ink,
                "text-anchor", anchor, "stroke", "#ffffff", "stroke-width", "3", "stroke-linejoin", "round", "paint-order", "stroke");
    }

    void stepLabel(RouteAnalysis.StepInfo info, double[] p) {
        Step step = info.step;
        switch (step.kind()) {
            case START:
                label("START " + d.route.startTile(), p[0], p[1], false);
                break;
            case DRIVE: {
                String name = ((Step.Drive) step).label();
                if (((Step.Drive) step).allowsUnderHive()) {
                    name = name.isEmpty() ? "UNDER HIVE" : name + " (under HIVE)";
                }
                if (!name.isEmpty()) {
                    label(name, p[0], p[1], true);
                }
                if (info.index == d.route.size() - 1) {
                    label("END", d.sx(info.to.x), d.sy(info.to.y), false);
                }
                break;
            }
            case INTAKE: {
                Step.Intake in = (Step.Intake) step;
                String what = in.source() == IntakeSource.FLOWER ? "COLLECT FLOWER x" + in.expectedCount() : "INTAKE " + in.source() + " +" + in.expectedCount();
                label(what, d.sx(in.target().x), d.sy(in.target().y), false);
                break;
            }
            case SHOOT: {
                Step.Shoot sh = (Step.Shoot) step;
                String text = "SHOOT " + sh.count() + (sharesPose(info) ? " (step " + (info.index + 1) + ")" : "");
                Point2 launch = RouteShotGeometry.launchPoint(info.shootPose);
                Point2 aim = RouteShotGeometry.aimPoint(d.f.cell(info.targetSide));
                label(text, (d.sx(launch.x) + d.sx(aim.x)) / 2.0, (d.sy(launch.y) + d.sy(aim.y)) / 2.0, false);
                if (info.shootPoseIsNominal && labelledNominal.add(n(info.shootPose.x) + "," + n(info.shootPose.y))) {
                    label("pose chosen by the solver", d.sx(info.shootPose.x), d.sy(info.shootPose.y), true);
                }
                if (info.tipped) {
                    label("HIVE TIP +" + GameRules.TIP_POINTS, d.sx(aim.x), d.sy(aim.y), false);
                }
                break;
            }
            case WAIT:
            case WAIT_FOR_TIP: {
                String text = step.kind() == StepKind.WAIT_FOR_TIP
                        ? "WAIT FOR TIP (give up at " + n(((Step.WaitForTip) step).giveUpSec()) + " s)"
                        : ((Step.Wait) step).isUntil() ? "WAIT until " + n(((Step.Wait) step).untilSec()) + " s"
                        : "WAIT " + n(((Step.Wait) step).seconds()) + " s";
                double[] pos = placeLabel(text, FONT_PX, p[0], p[1]);
                double cx = pos[2] == 2 ? pos[0] - textWidth(text, FONT_PX) - 9 : pos[2] == 1 ? pos[0] - textWidth(text, FONT_PX) / 2 - 9 : pos[0] - 9;
                double cy = pos[1] - 4;
                d.w.open("g", "class", "clock");
                d.w.empty("circle", "cx", n(cx), "cy", n(cy), "r", "5.5", "fill", "#ffffff", "stroke", d.ink, "stroke-width", "1.6");
                d.w.empty("polyline", "points", n(cx) + "," + n(cy - 3.5) + " " + n(cx) + "," + n(cy) + " " + n(cx + 2.8) + "," + n(cy + 1.6),
                        "fill", "none", "stroke", d.ink, "stroke-width", "1.4", "stroke-linecap", "round");
                d.w.close("g");
                labelText("step-label", text, pos, FONT_PX);
                break;
            }
            case PARK:
                label("PARK", p[0], p[1], false);
                break;
            default:
                break;
        }
    }

    /** True if another SHOOT stands at the same pose and fires at the same cell. */
    boolean sharesPose(RouteAnalysis.StepInfo info) {
        for (RouteAnalysis.StepInfo other : d.drawn) {
            if (other.index != info.index && other.step.kind() == StepKind.SHOOT && other.targetSide == info.targetSide
                    && other.shootPose.distanceTo(info.shootPose) < Drawing.SAME_POSE_IN) {
                return true;
            }
        }
        return false;
    }

    void issueMark(RouteAnalysis.StepInfo info, double[] p) {
        Issue.Severity worst = null;
        for (Issue i : d.issues) {
            if (i.stepIndex == info.index) {
                if (i.severity == Issue.Severity.ERROR) {
                    worst = Issue.Severity.ERROR;
                    break;
                }
                worst = Issue.Severity.WARN;
            }
        }
        if (worst == null) {
            return;
        }
        double cx = p[0] + 12;
        double cy = p[1] - 12;
        boolean error = worst == Issue.Severity.ERROR;
        d.w.open("g", "class", "issue-mark", "data-step", Integer.toString(info.index + 1), "data-severity", worst.name());
        d.w.empty("polygon", "points", n(cx) + "," + n(cy - 8) + " " + n(cx + 8) + "," + n(cy + 6) + " " + n(cx - 8) + "," + n(cy + 6), "fill",
                error ? ERROR_COLOR : WARN_COLOR, "stroke", "#ffffff", "stroke-width", "1");
        d.w.element("text", "!", "x", n(cx), "y", n(cy + 4.6), "font-size", "10", "font-weight", "bold", "text-anchor", "middle", "fill",
                error ? "#ffffff" : "#222222");
        d.w.close("g");
    }
}
