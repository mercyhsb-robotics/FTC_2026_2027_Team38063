package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/** Print: the drive legs (speed colors, curve handles, turn previews) and the legs driven only with no tip seen. */
final class PrintLegs {
    /** Speed colors, slow to fast (planned speed / full speed). */
    private static final String SPEED_SLOW = "#6a1b9a";
    private static final String SPEED_MID = "#f2a900";
    private static final String SPEED_FAST = "#2e7d32";
    /** Speed shades a line uses (each shade is one SVG path, so the file stays small). */
    private static final int SPEED_SHADES = 8;
    /** A leg that turns more than this (deg) while it drives shows the robot where it has turned half way. */
    private static final double HEADING_PREVIEW_MIN_DEG = 30.0;
    /** The gray of curve handles. */
    static final String HANDLE_INK = "#474747";
    /** How near (in) another leg counts as "on top", and how far (px) a leg is then drawn to the side. */
    private static final double BACK_ALONG_NEAR_IN = 2.0;
    private static final double BACK_ALONG_OFFSET_PX = 7.0;

    private final PrintDrawing d;

    PrintLegs(PrintDrawing d) {
        this.d = d;
    }

    void draw(RouteAnalysis.StepInfo info) {
        DrivePath path = info.path;
        double length = path.length();
        // a leg back along an earlier one is drawn a little to the side, so the two can be told apart (also in black and white)
        d.w.open("g", "class", "drive-leg", "data-step", Integer.toString(info.index + 1), "data-mode", ((Step.Drive) info.step).mode().name(),
                "transform", translate(backAlongOffsetPx(info)));
        d.w.element("title", d.stepTitle(info));
        if (d.noTip(info)) {
            d.linePath("leg no-tip", path, P_NO_TIP, "2.6", "7 5");
            if (length > 1.0) {
                d.arrowAt(path, length, 9.0, P_NO_TIP);
            }
            d.w.close("g");
            return;
        }
        controlHandles(path);
        // a white edge keeps the line clear of the floor; the speed color runs inside it
        d.linePath("leg", path, "#ffffff", "6.4", null);
        speedLine(info);
        if (length > 1.0) {
            if (length > 24.0) {
                d.arrowAt(path, length * 0.5, 9.0, P_DRIVE);
            }
            d.arrowAt(path, length, 9.0, P_DRIVE);
        }
        // the robot half way through a big turn, see-through, so it never looks like a stop
        double at = previewArc(path);
        if (!Double.isNaN(at)) {
            corners("heading-preview", path.poseAt(at));
        }
        d.w.close("g");
    }

    private static String translate(double[] off) {
        return off == null ? null : "translate(" + n(off[0]) + " " + n(off[1]) + ")";
    }

    /** The color for a share of full speed: 0 purple, 0.5 gold, 1 green. */
    static String speedColor(double share) {
        double t = Math.max(0.0, Math.min(1.0, share));
        return t < 0.5 ? mix(SPEED_SLOW, SPEED_MID, t / 0.5) : mix(SPEED_MID, SPEED_FAST, (t - 0.5) / 0.5);
    }
    static String mix(String a, String b, double t) {
        StringBuilder out = new StringBuilder("#");
        for (int i = 1; i < 7; i += 2) {
            int ca = Integer.parseInt(a.substring(i, i + 2), 16);
            int cb = Integer.parseInt(b.substring(i, i + 2), 16);
            out.append(String.format(Locale.ROOT, "%02x", (int) Math.round(ca + (cb - ca) * t)));
        }
        return out.toString();
    }

    /** The inside of a leg's line in the speed color, one path per run of the same shade. */
    private void speedLine(RouteAnalysis.StepInfo info) {
        DrivePath path = info.path;
        double length = path.length();
        if (length < 0.5) {
            return;
        }
        double fraction = ((Step.Drive) info.step).speedFraction();
        TimingModel timing = d.a.timing();
        double full = timing.fullSpeedInPerSec();
        int pieces = Math.max(2, (int) Math.ceil(length));
        StringBuilder run = null;
        int shade = -1;
        for (int i = 0; i < pieces; i++) {
            double s0 = length * i / pieces;
            double s1 = length * (i + 1) / pieces;
            double mid = 0.5 * (s0 + s1);
            int k = (int) Math.round(Math.max(0.0, Math.min(1.0, timing.speedAt(path, fraction, mid) / full)) * SPEED_SHADES);
            if (run == null || k != shade) {
                speedPiece(run, shade);
                Point2 p0 = path.pointAt(s0);
                run = new StringBuilder("M ").append(n(d.sx(p0.x))).append(' ').append(n(d.sy(p0.y)));
                shade = k;
            }
            Point2 p1 = path.pointAt(s1);
            run.append(" L ").append(n(d.sx(p1.x))).append(' ').append(n(d.sy(p1.y)));
        }
        speedPiece(run, shade);
    }

    private void speedPiece(StringBuilder run, int shade) {
        if (run == null) {
            return;
        }
        d.w.empty("path", "class", "speed", "data-speed", n((double) shade / SPEED_SHADES), "d", run.toString(), "fill", "none",
                "stroke", speedColor((double) shade / SPEED_SHADES), "stroke-width", "3.2", "stroke-linecap", "round", "stroke-linejoin", "round");
    }

    /** A curve's handles: thin dashed lines to its control points, each a small open square. */
    void controlHandles(DrivePath path) {
        if (path.degree() < 2) {
            return;
        }
        List<Point2> c = path.controlPoints();
        StringBuilder pts = new StringBuilder();
        for (Point2 p : c) {
            pts.append(pts.length() == 0 ? "" : " ").append(d.pt(p.x, p.y));
        }
        d.w.open("g", "class", "handles");
        d.w.empty("polyline", "class", "control-handle", "points", pts.toString(), "fill", "none", "stroke", HANDLE_INK, "stroke-width", "1",
                "stroke-dasharray", "3 3", "stroke-opacity", "0.8");
        for (int i = 1; i < c.size() - 1; i++) {
            d.w.empty("rect", "class", "control-point", "x", n(d.sx(c.get(i).x) - 3.0), "y", n(d.sy(c.get(i).y) - 3.0), "width", "6", "height", "6",
                    "fill", "#ffffff", "stroke", HANDLE_INK, "stroke-width", "1.2");
        }
        d.w.close("g");
    }

    /** Where (in along the leg) the robot has turned half way, for a leg that turns a lot while it drives; NaN for other legs. */
    static double previewArc(DrivePath path) {
        double turnAlong = path.totalTurnRadians() - path.preTurnRadians();
        if (Math.toDegrees(Math.abs(turnAlong)) < HEADING_PREVIEW_MIN_DEG || path.length() < 12.0) {
            return Double.NaN;
        }
        double start = path.headingAt(0.0);
        double half = Math.abs(Angles.error(start, path.headingAt(path.length()))) / 2.0;
        for (double s = 0.0; s <= path.length(); s += 0.5) {
            if (Math.abs(Angles.error(start, path.headingAt(s))) >= half) {
                return s;
            }
        }
        return path.length() / 2.0;
    }

    /** A see-through robot: corner marks of the outline and a dashed front edge. */
    void corners(String cls, Pose2 pose) {
        Footprint fp = Footprint.of(pose);
        d.w.open("g", "class", cls);
        for (int i = 0; i < 4; i++) {
            Point2 c = fp.corner(i);
            for (int j : new int[] {(i + 1) % 4, (i + 3) % 4}) {
                Point2 o = fp.corner(j);
                double k = 0.28;
                d.w.empty("line", "x1", n(d.sx(c.x)), "y1", n(d.sy(c.y)), "x2", n(d.sx(c.x + (o.x - c.x) * k)), "y2", n(d.sy(c.y + (o.y - c.y) * k)),
                        "stroke", P_TURN, "stroke-width", "2", "stroke-linecap", "round");
            }
        }
        d.w.empty("line", "class", "front-edge", "x1", n(d.sx(fp.corner(0).x)), "y1", n(d.sy(fp.corner(0).y)), "x2", n(d.sx(fp.corner(3).x)), "y2",
                n(d.sy(fp.corner(3).y)), "stroke", P_TURN, "stroke-width", "3", "stroke-dasharray", "4 3");
        d.w.close("g");
    }

    /** The legs a give-up run drives after its last no-tip step that differ from the full plan's; empty for other routes. */
    List<RouteAnalysis.StepInfo> noTipLegsAfter() {
        List<RouteAnalysis.StepInfo> out = new ArrayList<RouteAnalysis.StepInfo>();
        RouteAnalysis g = d.a.giveUpPlan();
        int last = -1;
        for (RouteAnalysis.StepInfo info : d.drawn) {
            last = d.noTip(info) ? info.index : last;
        }
        if (g == null || last < 0) {
            return out;
        }
        for (int k = last + 1; k < d.drawn.size(); k++) {
            RouteAnalysis.StepInfo leg = g.step(k);
            RouteAnalysis.StepInfo full = d.drawn.get(k);
            boolean same = full.path != null && full.from.distanceTo(leg.from) < Drawing.SAME_POSE_IN
                    && full.to.distanceTo(leg.to) < Drawing.SAME_POSE_IN;
            if (leg.path != null && leg.path.length() >= 1.0 && !same) {
                out.add(leg);
            }
        }
        return out;
    }

    /** The no-tip run's legs: light gray dashes, no numbers of their own. */
    void drawNoTipRun() {
        for (RouteAnalysis.StepInfo leg : noTipLegsAfter()) {
            d.w.open("g", "class", "no-tip-leg", "data-step", Integer.toString(leg.index + 1), "transform", translate(noTipOffsetPx(leg)));
            d.w.element("title", "step " + (leg.index + 1) + " if no tip is seen");
            d.linePath("no-tip", leg.path, P_NO_TIP, "2.6", "7 5");
            d.arrowAt(leg.path, leg.path.length(), 9.0, P_NO_TIP);
            d.w.close("g");
        }
    }

    /** The leg's straight direction {ux, uy, length} in px, or null if it ends where it starts. */
    private double[] directionPx(DrivePath p) {
        Point2 a0 = p.pointAt(0.0);
        Point2 a1 = p.pointAt(p.length());
        double ux = d.sx(a1.x) - d.sx(a0.x);
        double uy = d.sy(a1.y) - d.sy(a0.y);
        double norm = Math.hypot(ux, uy);
        return norm < 1.0 ? null : new double[] {ux, uy, norm};
    }

    /** A sideways offset {dx, dy} px, away from the side ({@code side} > 0: left of travel) the other leg is on. */
    private static double[] aside(double[] dir, double side) {
        double sign = side > 0.0 ? -1.0 : 1.0;
        return new double[] {-dir[1] / dir[2] * BACK_ALONG_OFFSET_PX * sign, dir[0] / dir[2] * BACK_ALONG_OFFSET_PX * sign};
    }

    /** A no-tip leg is drawn beside a leg it drives back along, or away from legs it runs close to (a fifth of it or more); else null. */
    private double[] noTipOffsetPx(RouteAnalysis.StepInfo leg) {
        double[] back = backAlongOffsetPx(leg);
        if (back != null) {
            return back;
        }
        DrivePath p = leg.path;
        double[] dir = directionPx(p);
        if (dir == null) {
            return null;
        }
        int near = 0;
        int count = 0;
        double side = 0.0;
        for (double t = 0.0; t <= p.length() + 1e-9; t += 1.0) {
            Point2 pt = p.pointAt(t);
            count++;
            for (RouteAnalysis.StepInfo other : d.drawn) {
                if (other.path == null) {
                    continue;
                }
                for (double u = 0.0; u <= other.path.length() + 1e-9; u += 0.5) {
                    Point2 q = other.path.pointAt(u);
                    if (Math.hypot(q.x - pt.x, q.y - pt.y) < BACK_ALONG_NEAR_IN) {
                        near++;
                        side += dir[0] * (d.sy(q.y) - d.sy(pt.y)) - dir[1] * (d.sx(q.x) - d.sx(pt.x));
                        break;     // one per leg is enough
                    }
                }
            }
        }
        return near < 0.2 * count ? null : aside(dir, side);
    }

    /** For a leg that runs back along most of an earlier leg (opposite way, almost on top): the offset away from it; else null. */
    private double[] backAlongOffsetPx(RouteAnalysis.StepInfo info) {
        if (info.path == null || info.path.length() < 6.0) {
            return null;
        }
        DrivePath p = info.path;
        double[] dir = directionPx(p);
        if (dir == null) {
            return null;
        }
        for (RouteAnalysis.StepInfo other : d.drawn) {
            if (other.index >= info.index) {
                break;
            }
            DrivePath q = other.path;
            if (q == null || q.length() < 6.0) {
                continue;
            }
            Point2 b0 = q.pointAt(0.0);
            Point2 b1 = q.pointAt(q.length());
            double vx = d.sx(b1.x) - d.sx(b0.x);
            double vy = d.sy(b1.y) - d.sy(b0.y);
            if (dir[0] * vx + dir[1] * vy > -0.5 * dir[2] * Math.hypot(vx, vy)) {
                continue;     // not the opposite way
            }
            int near = 0;
            int count = 0;
            double side = 0.0;
            for (double t = 0.0; t <= p.length() + 1e-9; t += 1.0) {
                Point2 pt = p.pointAt(t);
                count++;
                double best = Double.MAX_VALUE;
                Point2 closest = null;
                for (double u = 0.0; u <= q.length() + 1e-9; u += 0.5) {
                    Point2 qt = q.pointAt(u);
                    double dist = Math.hypot(qt.x - pt.x, qt.y - pt.y);
                    if (dist < best) {
                        best = dist;
                        closest = qt;
                    }
                }
                if (best < BACK_ALONG_NEAR_IN) {
                    near++;
                    side += dir[0] * (d.sy(closest.y) - d.sy(pt.y)) - dir[1] * (d.sx(closest.x) - d.sx(pt.x));
                }
            }
            if (near >= 0.5 * count) {
                return aside(dir, side);
            }
        }
        return null;
    }
}
