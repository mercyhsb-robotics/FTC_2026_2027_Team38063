package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;

/** What both picture styles share: the route, inches to pixels, and the parts of the route every style draws. */
abstract class Drawing {
    static final double SAME_POSE_IN = 0.5;

    final AutoRoute route;
    final RouteAnalysis a;
    final AllianceField f;
    final Alliance alliance;
    /** The route's ink (the alliance colour). */
    final String ink;
    // px per inch and where the field sits (px); the print inset changes them while it draws
    double s = AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN;
    double fieldPx;
    double x0;
    double yTop;
    double yBottom;
    SvgWriter w = new SvgWriter();
    /** The Driver Station menu number (0 = none). */
    final int menuNumber;
    final RouteStepList steps;
    /** The steps as drawn: a step only for "no tip seen" as its give-up plan plays it. */
    final List<RouteAnalysis.StepInfo> drawn = new ArrayList<RouteAnalysis.StepInfo>();
    private final Map<Integer, Pose2> shotStands = new HashMap<Integer, Pose2>();

    Drawing(AutoRoute route, RouteAnalysis analysis, int menuNumber) {
        this.menuNumber = menuNumber;
        this.route = route;
        this.alliance = route.alliance();
        this.a = analysis;
        this.f = a.field();
        this.ink = RouteSvgRenderer.inkFor(alliance);
        this.fieldPx = f.model().size() * s;
        this.x0 = (AutoPlanning.Diagram.RENDER_CANVAS_PX - fieldPx) / 2.0;
        this.yTop = AutoPlanning.Diagram.RENDER_FIELD_TOP_PX;
        this.yBottom = yTop + fieldPx;
        this.steps = RouteStepList.of(analysis, menuNumber);
        for (int i = 0; i < analysis.steps().size(); i++) {
            drawn.add(analysis.stepAsPlayed(i));
        }
    }

    /** True for a step only for "no tip seen": drawn light gray and dashed. */
    boolean noTip(RouteAnalysis.StepInfo info) {
        return route.giveUpOnly(info.index);
    }

    double sx(double x) {
        return x0 + x * s;
    }

    double sy(double y) {
        return yBottom - y * s;
    }

    double len(double inches) {
        return inches * s;
    }

    String pt(double x, double y) {
        return n(sx(x)) + "," + n(sy(y));
    }

    String points(ConvexPolygon poly) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < poly.size(); i++) {
            sb.append(i == 0 ? "" : " ").append(pt(poly.corner(i).x, poly.corner(i).y));
        }
        return sb.toString();
    }

    String points(Footprint fp) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            if (i > 0) {
                sb.append(' ');
            }
            sb.append(pt(fp.corner(i).x, fp.corner(i).y));
        }
        return sb.toString();
    }

    double[] pxBox(Rect r) {
        return new double[] {sx(r.minX), sy(r.maxY), sx(r.maxX), sy(r.minY)};
    }

    /** True for a FLOWER collect step. */
    boolean isFlower(RouteAnalysis.StepInfo info) {
        return info.step.kind() == StepKind.INTAKE && ((Step.Intake) info.step).source() == IntakeSource.FLOWER;
    }

    /** True if the route shoots, while it is UP, at a cell that is DOWN at match start. */
    boolean comesUpForTheRoute(Alliance h, Side side) {
        if (h != alliance) {
            return false;
        }
        for (RouteAnalysis.StepInfo info : drawn) {
            if (info.step.kind() == StepKind.SHOOT && info.targetSide == side && info.targetWasUp) {
                return true;
            }
        }
        return false;
    }

    /** Where a step number wants to sit: on its leg, or where the robot is for it. */
    double[] badgeAnchor(RouteAnalysis.StepInfo info) {
        if (info.path != null) {
            Point2 mid = info.path.pointAt(info.path.length() / 2.0);
            return new double[] {sx(mid.x), sy(mid.y)};
        }
        if (info.step.kind() == StepKind.SHOOT) {
            return new double[] {sx(shotStand(info).x), sy(shotStand(info).y)};
        }
        if (info.step.kind() == StepKind.INTAKE && info.collect != null) {
            return new double[] {sx(info.collect.collected.x), sy(info.collect.collected.y)};     // the robot driven in, not backed out
        }
        if (info.straightPickup != null) {
            return new double[] {sx(info.straightPickup.pickUp.x), sy(info.straightPickup.pickUp.y)};    // at the pick-up, not backed out
        }
        return new double[] {sx(info.to.x), sy(info.to.y)};
    }

    /** Where the robot really shoots from: the route's spot, or the one the shot planner picks ({@code info.shootPose} itself if it stays). */
    Pose2 shotStand(RouteAnalysis.StepInfo info) {
        if (!shotStands.containsKey(info.index)) {
            Pose2 moved = StepWords.plannerShotPose(a, info);
            shotStands.put(info.index, moved == null ? info.shootPose : moved);
        }
        return shotStands.get(info.index);
    }

    /** The route's lines, rings and robots, without words or step numbers. */
    void routeArt() {
        // pass 1: paths and implicit moves (under everything else)
        for (RouteAnalysis.StepInfo info : drawn) {
            if (info.path != null) {
                driveLeg(info);
            } else if (info.approach != null) {
                approach(info);
            }
        }
        noTipLegs();
        // pass 2: robot footprints, rings and shot arrows
        for (RouteAnalysis.StepInfo info : drawn) {
            switch (info.step.kind()) {
                case START:
                    start(info);
                    break;
                case INTAKE:
                    intake(info);
                    break;
                case SHOOT:
                    shoot(info);
                    break;
                case PARK:
                    finalOutline("park-outline", info, ((Step.Park) info.step).pose());
                    break;
                default:
                    break;
            }
        }
        RouteAnalysis.StepInfo last = drawn.get(drawn.size() - 1);
        if (last.step.kind() == StepKind.DRIVE) {
            finalOutline("end-outline", last, last.to);     // where the route ends, so LEAVE can be judged by eye
        }
        piecesOnTop();
    }

    // ---- what each style draws its own way ----
    abstract void driveLeg(RouteAnalysis.StepInfo info);

    /** The start robot. */
    abstract void startRobot(RouteAnalysis.StepInfo info, Pose2 p);

    abstract void intake(RouteAnalysis.StepInfo info);

    /** The arrows of a straight drive in from {@code a0} to {@code a1} and back out to {@code r1}. */
    abstract void straightLines(Pose2 a0, Pose2 a1, Pose2 r1);

    abstract String stepTitle(RouteAnalysis.StepInfo info);

    abstract String approachTitle(RouteAnalysis.StepInfo info);

    /** The colour of the dotted short moves. */
    abstract String moveInk();

    /** Where the shot arrow ends. */
    Point2 shotTip(Point2 launch, Point2 aim, Side target) {
        return aim;
    }

    String shotTitle(RouteAnalysis.StepInfo info) {
        return stepTitle(info);
    }

    /** The robot at a shot spot (print draws none). */
    void shotRobot(RouteAnalysis.StepInfo info, Pose2 stand) {
    }

    /** The shot arrow from (lx, ly) to (ax, ay); (ux, uy) is its direction (px). */
    abstract void shotLine(RouteAnalysis.StepInfo info, double lx, double ly, double ax, double ay, double ux, double uy);

    /** The robot where the route ends. */
    abstract void endRobot(RouteAnalysis.StepInfo info, Pose2 p);

    void noTipLegs() {
    }

    void piecesOnTop() {
    }

    // ---- shared shapes ----

    private void start(RouteAnalysis.StepInfo info) {
        w.open("g", "id", "start-footprint", "class", "footprint start", "data-step", "1");
        w.element("title", stepTitle(info));
        startRobot(info, info.to);
        w.close("g");
    }

    /** A straight pick-up (GARDEN, floor or FLOWER collect) as a group; {@code data} adds attributes. */
    void straightArrows(RouteAnalysis.StepInfo info, String cls, Pose2 a0, Pose2 a1, Pose2 r1, String title, String... data) {
        String[] attrs = new String[4 + data.length];
        attrs[0] = "class";
        attrs[1] = cls;
        attrs[2] = "data-step";
        attrs[3] = Integer.toString(info.index + 1);
        System.arraycopy(data, 0, attrs, 4, data.length);
        w.open("g", attrs);
        w.element("title", title);
        straightLines(a0, a1, r1);
        w.close("g");
    }

    /** A round-ended line along a leg; {@code dash} null = solid. */
    void linePath(String cls, DrivePath path, String color, String width, String dash) {
        w.empty("path", "class", cls, "d", pathData(path), "fill", "none", "stroke", color, "stroke-width", width, "stroke-dasharray", dash,
                "stroke-linecap", "round", "stroke-linejoin", "round");
    }

    /** The dotted line of a move between poses; a turn in place has none. */
    private void approach(RouteAnalysis.StepInfo info) {
        if (info.from.distanceTo(info.to) < 0.5) {
            return;
        }
        w.open("g", "class", "approach", "data-step", Integer.toString(info.index + 1));
        w.element("title", approachTitle(info));
        moveLine(null, info.from.x, info.from.y, info.to.x, info.to.y);
        w.close("g");
    }

    /** A dotted line with an arrowhead, from one point to another (in). */
    private void moveLine(String cls, double fromX, double fromY, double toX, double toY) {
        String c = moveInk();
        w.empty("line", "class", cls, "x1", n(sx(fromX)), "y1", n(sy(fromY)), "x2", n(sx(toX)), "y2", n(sy(toY)), "stroke", c,
                "stroke-width", "2", "stroke-dasharray", "2 5", "stroke-linecap", "round", "opacity", "0.85");
        double dx = sx(toX) - sx(fromX);
        double dy = sy(toY) - sy(fromY);
        double norm = Math.hypot(dx, dy);
        w.arrowhead(sx(toX), sy(toY), dx / norm, dy / norm, 8.0, c);
    }

    private void shoot(RouteAnalysis.StepInfo info) {
        CellSpec cell = f.cell(info.targetSide);
        Pose2 stand = shotStand(info);
        Point2 launch = RouteShotGeometry.launchPoint(stand);
        Point2 aim = shotTip(launch, RouteShotGeometry.aimPoint(cell), info.targetSide);
        w.open("g", "class", "shoot-pose", "data-step", Integer.toString(info.index + 1), "data-nominal",
                info.shootPoseIsNominal ? "true" : "false");
        w.element("title", shotTitle(info));
        // the route's spot is too close to an end of the shot table: the step to the spot the planner picks
        if (stand != info.shootPose) {
            moveLine("step-to-shot", info.shootPose.x, info.shootPose.y, stand.x, stand.y);
        }
        shotRobot(info, stand);
        double lx = sx(launch.x);
        double ly = sy(launch.y);
        double ax = sx(aim.x);
        double ay = sy(aim.y);
        double dx = ax - lx;
        double dy = ay - ly;
        double norm = Math.hypot(dx, dy);
        if (norm > 1.0) {
            shotLine(info, lx, ly, ax, ay, dx / norm, dy / norm);
        }
        w.close("g");
    }

    /** The final robot (PARK, or the end of the last DRIVE). */
    private void finalOutline(String cls, RouteAnalysis.StepInfo info, Pose2 p) {
        w.open("g", "class", cls, "data-step", Integer.toString(info.index + 1));
        w.element("title", stepTitle(info));
        endRobot(info, p);
        w.close("g");
    }

    /** The straight drive in and back out of a FLOWER collect. */
    void collectArrows(RouteAnalysis.StepInfo info, FlowerCollectPlan collect) {
        straightArrows(info, "collect", collect.spot, collect.collected, collect.clear,
                "puts the shovel out standing still, drives straight in slowly with the intake on, waits, then backs straight out until the front is "
                        + String.format(Locale.ROOT, "%.0f", collect.clearIn) + " in from the plate");
    }

    /** A GARDEN or floor pick-up: straight in with the intake on, straight back out. */
    void straightIn(RouteAnalysis.StepInfo info, StraightPickup pickup) {
        // the GARDEN wiggle runs on the same line (back up, in again), so it has no arrow of its own: the title says it
        String wiggle = pickup.wiggles <= 0 ? ""
                : String.format(Locale.ROOT, " until the wall, at once backs up %.1f in and drives in again until the wall (%d x), no stop", pickup.wiggleBackIn, pickup.wiggles);
        straightArrows(info, "straight-in", pickup.approach.start(), pickup.pickUp, pickup.lineUp,
                "lines up in front of the POLLEN, drives straight in slowly with the intake on" + wiggle + ", then backs straight out "
                + String.format(Locale.ROOT, "%.0f", pickup.standoffIn) + " in", "data-standoff", n(pickup.standoffIn),
                "data-wiggles", Integer.toString(pickup.wiggles));
    }

    String pathData(DrivePath path) {
        List<Point2> c = path.controlPoints();
        StringBuilder d = new StringBuilder();
        d.append("M ").append(n(sx(c.get(0).x))).append(' ').append(n(sy(c.get(0).y)));
        if (path.degree() == 1) {
            d.append(" L ").append(n(sx(c.get(1).x))).append(' ').append(n(sy(c.get(1).y)));
        } else if (path.degree() == 2) {
            d.append(" Q ").append(n(sx(c.get(1).x))).append(' ').append(n(sy(c.get(1).y))).append(' ')
                    .append(n(sx(c.get(2).x))).append(' ').append(n(sy(c.get(2).y)));
        } else if (path.degree() == 3) {
            d.append(" C ").append(n(sx(c.get(1).x))).append(' ').append(n(sy(c.get(1).y))).append(' ')
                    .append(n(sx(c.get(2).x))).append(' ').append(n(sy(c.get(2).y))).append(' ')
                    .append(n(sx(c.get(3).x))).append(' ').append(n(sy(c.get(3).y)));
        } else {
            for (Pose2 p : path.sample(1.0)) {
                d.append(" L ").append(n(sx(p.x))).append(' ').append(n(sy(p.y)));
            }
        }
        return d.toString();
    }

    /** An arrowhead on the path at arc length {@code arc} (in), pointing the way of travel. */
    void arrowAt(DrivePath path, double arc, double size, String color) {
        double ahead = Math.min(path.length(), arc + 0.5);
        double behind = Math.max(0.0, arc - 0.5);
        Point2 p = path.pointAt(arc);
        Point2 b = path.pointAt(behind);
        Point2 c = path.pointAt(ahead);
        double dx = sx(c.x) - sx(b.x);
        double dy = sy(c.y) - sy(b.y);
        double norm = Math.hypot(dx, dy);
        if (norm < 1e-9) {
            return;
        }
        w.arrowhead(sx(p.x), sy(p.y), dx / norm, dy / norm, size, color);
    }

    /** Radius (in) of the pick-up ring. */
    static double ringRadius(Step.Intake in) {
        return in.source() == IntakeSource.FLOWER ? AutoPlanning.Diagram.RENDER_INTAKE_RING_FLOWER_IN
                : in.source() == IntakeSource.GARDEN ? AutoPlanning.Diagram.RENDER_INTAKE_RING_GARDEN_IN
                : AutoPlanning.Diagram.RENDER_INTAKE_RING_FLOOR_IN;
    }
}
