package org.firstinspires.ftc.teamcode.logic.render;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;

/** What labels and step numbers keep clear of, in px at the drawing's current scale. */
final class PrintObstacles {
    /** A field piece's box. */
    static final class Piece {
        final String owner;
        final double[] box;

        Piece(String owner, double[] box) {
            this.owner = owner;
            this.box = box;
        }
    }

    /** Robot outlines (corners). */
    final List<double[][]> robots = new ArrayList<double[][]>();
    /** Words and marks already placed. */
    final List<double[]> textBoxes = new ArrayList<double[]>();
    final List<Piece> pieces = new ArrayList<Piece>();
    /** Route lines {x1, y1, x2, y2, step}. */
    final List<double[]> routeLines = new ArrayList<double[]>();
    /** Pick-up rings {cx, cy, r, step}. */
    final List<double[]> rings = new ArrayList<double[]>();
    /** Shot lines {x1, y1, x2, y2, step}. */
    final List<double[]> shotLines = new ArrayList<double[]>();
    /** Arrowhead ends of the drive legs {x, y, step}. */
    final List<double[]> legEnds = new ArrayList<double[]>();
    /** Where the robot stands to shoot {x, y, step}: no robot is drawn there. */
    final List<double[]> shotStands = new ArrayList<double[]>();
    private final PrintDrawing d;

    PrintObstacles(PrintDrawing d) {
        this.d = d;
        collectRobots();
        collectPieces();
        collectRouteLines();
    }

    /** Every robot outline the print picture draws: start and park, or the last drive's end. */
    private void collectRobots() {
        for (RouteAnalysis.StepInfo info : d.drawn) {
            if (info.step.kind() == StepKind.START) {
                addRobot(info.to);
            } else if (info.step.kind() == StepKind.PARK) {
                addRobot(((Step.Park) info.step).pose());
            }
        }
        RouteAnalysis.StepInfo last = d.drawn.get(d.drawn.size() - 1);
        if (last.step.kind() == StepKind.DRIVE) {
            addRobot(last.to);
        }
    }

    private void addRobot(Pose2 pose) {
        Footprint fp = Footprint.of(pose);
        double[][] poly = new double[4][];
        for (int i = 0; i < 4; i++) {
            poly[i] = new double[] {d.sx(fp.corner(i).x), d.sy(fp.corner(i).y)};
        }
        robots.add(poly);
    }

    private void add(String owner, Rect r) {
        pieces.add(new Piece(owner, d.pxBox(r)));
    }

    private void collectPieces() {
        AllianceField f = d.f;
        for (int i = 0; i < f.flowerPlates().size(); i++) {
            add("flower" + i, f.flowerPlates().get(i));
        }
        for (Alliance g : Alliance.values()) {
            add("garden" + g, f.garden(g));
            add("zone" + g, f.loadingZone(g));
            Side up = f.model().initialUpSide(g);
            add("cell" + g + up, f.cellPlan(g, up, true));
            add("cell" + g + up.opposite(), f.cellPlan(g, up.opposite(), false));
        }
        for (ConvexPolygon piece : f.model().hiveSolid().pieces()) {
            double[] b = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
            for (int i = 0; i < piece.size(); i++) {
                b[0] = Math.min(b[0], d.sx(piece.corner(i).x));
                b[2] = Math.max(b[2], d.sx(piece.corner(i).x));
                b[1] = Math.min(b[1], d.sy(piece.corner(i).y));
                b[3] = Math.max(b[3], d.sy(piece.corner(i).y));
            }
            pieces.add(new Piece("feet", b));
        }
    }

    private void segment(double x1, double y1, double x2, double y2, int step) {
        routeLines.add(new double[] {d.sx(x1), d.sy(y1), d.sx(x2), d.sy(y2), step});
    }

    private void path(DrivePath path, int step) {
        double length = path.length();
        int n = Math.max(1, (int) Math.ceil(length / 1.5));
        Point2 prev = path.pointAt(0.0);
        for (int i = 1; i <= n; i++) {
            Point2 p = path.pointAt(length * i / n);
            segment(prev.x, prev.y, p.x, p.y, step);
            prev = p;
        }
    }
    /** Every line the route draws: legs, moves, shots, pick-ups and the no-tip legs. */
    private void collectRouteLines() {
        for (RouteAnalysis.StepInfo info : d.drawn) {
            int k = info.index;
            if (info.path != null) {
                path(info.path, k);
            } else if (info.approach != null && info.from.distanceTo(info.to) >= 0.5) {
                segment(info.from.x, info.from.y, info.to.x, info.to.y, k);
            }
            if (info.path != null && info.path.length() > 1.0) {
                Point2 end = info.path.pointAt(info.path.length());
                legEnds.add(new double[] {d.sx(end.x), d.sy(end.y), k});
            }
            if (info.step.kind() == StepKind.SHOOT) {
                Pose2 stand = d.shotStand(info);
                shotStands.add(new double[] {d.sx(stand.x), d.sy(stand.y), k});
                if (stand != info.shootPose) {
                    segment(info.shootPose.x, info.shootPose.y, stand.x, stand.y, k);
                }
                Point2 launch = RouteShotGeometry.launchPoint(stand);
                Point2 aim = d.shotTip(launch, RouteShotGeometry.aimPoint(d.f.cell(info.targetSide)), info.targetSide);
                segment(launch.x, launch.y, aim.x, aim.y, k);
                shotLines.add(new double[] {d.sx(launch.x), d.sy(launch.y), d.sx(aim.x), d.sy(aim.y), k});
            }
            if (info.straightPickup != null) {
                StraightPickup sp = info.straightPickup;
                segment(sp.approach.start().x, sp.approach.start().y, sp.pickUp.x, sp.pickUp.y, k);
                segment(sp.pickUp.x, sp.pickUp.y, sp.lineUp.x, sp.lineUp.y, k);
            }
            if (info.step.kind() == StepKind.INTAKE) {
                Step.Intake in = (Step.Intake) info.step;
                Point2 rc = d.ringCenter(in);     // where the ring is drawn (moved in from the walls)
                rings.add(new double[] {d.sx(rc.x), d.sy(rc.y), d.len(Drawing.ringRadius(in)), k});
            }
            if (info.collect != null) {
                FlowerCollectPlan c = info.collect;
                segment(c.spot.x, c.spot.y, c.collected.x, c.collected.y, k);
                segment(c.collected.x, c.collected.y, c.clear.x, c.clear.y, k);
            }
        }
        for (RouteAnalysis.StepInfo out : d.legs.noTipLegsAfter()) {
            path(out.path, out.index);
        }
    }
}
