package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * One DRIVE leg: a line or Bezier curve (via points are control points) plus the heading along it.
 * A different heading at the start means a turn in place first.
 */
public final class DrivePath {
    private static final double TINY = 1e-9;
    private static final int MAX_CUT_DEPTH = 24;
    /** heading comparison noise (rad) */
    private static final double TINY_ANGLE = 1e-6;
    // curve table resolution
    private static final double TABLE_NODES_PER_IN = 4.0;
    private static final int TABLE_MIN_NODES = 64;
    private static final int TABLE_MAX_NODES = 4000;
    // closest-point search resolution
    private static final double NEAREST_STEP_IN = 0.5;
    private static final int NEAREST_MIN_SAMPLES = 8;
    private static final int NEAREST_REFINE_ROUNDS = 20;
    private static final double THIRD = 1.0 / 3.0;

    private final Pose2 from;
    private final List<Point2> control;
    private final HeadingMode mode;
    private final Pose2 target;
    private final Point2 facePoint;
    private final boolean faceWithBack;
    /** LINEAR only: the whole turn (rad, + = counter-clockwise). */
    private final double linearTurn;
    private final LegStop stop;
    private final PathPlan plan;
    // parameter t and arc length s (in) at each node
    private final double[] tTable;
    private final double[] sTable;
    private final double length;
    private boolean jumpKnown;
    private double jumpArc = Double.NaN;

    private DrivePath(Pose2 from, List<Point2> control, HeadingMode mode, Pose2 target, Point2 facePoint,
                      boolean faceWithBack, double linearTurn, LegStop stop, PathPlan plan) {
        this.from = from;
        this.plan = plan == null ? PathPlan.NONE : plan;
        this.linearTurn = linearTurn;
        this.stop = stop;
        this.control = Collections.unmodifiableList(new ArrayList<Point2>(control));
        this.mode = mode;
        this.target = target;
        this.facePoint = facePoint;
        this.faceWithBack = faceWithBack;

        double polyLength = 0.0;
        for (int i = 1; i < control.size(); i++) {
            polyLength += control.get(i - 1).distanceTo(control.get(i));
        }
        int n = (int) Math.max(TABLE_MIN_NODES, Math.min(TABLE_MAX_NODES, Math.ceil(polyLength * TABLE_NODES_PER_IN)));
        tTable = new double[n + 1];
        sTable = new double[n + 1];
        Point2 prev = bezier(0.0);
        for (int i = 1; i <= n; i++) {
            double t = (double) i / n;
            Point2 p = bezier(t);
            tTable[i] = t;
            sTable[i] = sTable[i - 1] + prev.distanceTo(p);
            prev = p;
        }
        length = sTable[n];
    }

    /** The path of a DRIVE step from {@code from}; a LINEAR leg turns the short way. */
    public static DrivePath of(Pose2 from, Step.Drive step) {
        return of(from, step, Double.NaN);
    }

    /**
     * As above, but a LINEAR leg turns the way closest to {@code plannedTurnRad} (NaN = short way).
     */
    public static DrivePath of(Pose2 from, Step.Drive step, double plannedTurnRad) {
        List<Point2> pts = new ArrayList<Point2>();
        pts.add(new Point2(from.x, from.y));
        pts.addAll(step.via());
        pts.add(new Point2(step.target().x, step.target().y));
        double turn = Angles.error(from.heading, step.target().heading);
        if (!Double.isNaN(plannedTurnRad)) {
            double best = turn;
            for (double k = -1.0; k <= 1.0; k += 1.0) {
                double t = turn + k * 2.0 * Math.PI;
                if (Math.abs(t - plannedTurnRad) < Math.abs(best - plannedTurnRad)) {
                    best = t;
                }
            }
            turn = best;
        }
        return new DrivePath(from, pts, step.mode(), step.target(), step.facePoint(), step.faceWithBack(), turn, step.stop(), step.plan());
    }

    /** A straight move with an even turn: the implicit move to an INTAKE, SHOOT or PARK pose. */
    public static DrivePath straight(Pose2 from, Pose2 to) {
        List<Point2> pts = new ArrayList<Point2>();
        pts.add(new Point2(from.x, from.y));
        pts.add(new Point2(to.x, to.y));
        return new DrivePath(from, pts, HeadingMode.LINEAR, to, null, false, Angles.error(from.heading, to.heading), LegStop.AUTO, PathPlan.NONE);
    }

    public double length() {
        return length;
    }

    /** FACE_POINT only, else null. */
    public Point2 facePoint() {
        return facePoint;
    }

    /** FACE_POINT only: the back (shooter) faces the point. */
    public boolean facesWithBack() {
        return faceWithBack;
    }

    public HeadingMode mode() {
        return mode;
    }

    public double linearTurnRadians() {
        return linearTurn;
    }

    public LegStop stop() {
        return stop;
    }

    public PathPlan plan() {
        return plan;
    }

    public double shareAt(double s) {
        return length < TINY ? 1.0 : Math.max(0.0, Math.min(1.0, s / length));
    }

    /** Arc length (in) of the point on the leg closest to {@code p}. */
    public double nearestArc(Point2 p) {
        if (length < TINY) {
            return 0.0;
        }
        int n = (int) Math.max(NEAREST_MIN_SAMPLES, Math.ceil(length / NEAREST_STEP_IN));
        double best = 0.0;
        double bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= n; i++) {
            double s = length * i / n;
            double d = pointAt(s).distanceTo(p);
            if (d < bestD) {
                bestD = d;
                best = s;
            }
        }
        double lo = Math.max(0.0, best - length / n);
        double hi = Math.min(length, best + length / n);
        for (int k = 0; k < NEAREST_REFINE_ROUNDS; k++) {
            double a = lo + (hi - lo) * THIRD;
            double b = hi - (hi - lo) * THIRD;
            if (pointAt(a).distanceTo(p) <= pointAt(b).distanceTo(p)) {
                hi = b;
            } else {
                lo = a;
            }
        }
        return (lo + hi) / 2.0;
    }

    /** Start point, via points, end point. */
    public List<Point2> controlPoints() {
        return control;
    }

    /** 1 = line, 2 = quadratic, 3 = cubic. */
    public int degree() {
        return control.size() - 1;
    }

    private Point2 bezier(double t) {
        int n = control.size();
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = control.get(i).x;
            ys[i] = control.get(i).y;
        }
        return deCasteljau(xs, ys, t);
    }

    private Point2 derivative(double t) {
        int n = control.size() - 1;
        if (n < 1) {
            return new Point2(0, 0);
        }
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = n * (control.get(i + 1).x - control.get(i).x);
            ys[i] = n * (control.get(i + 1).y - control.get(i).y);
        }
        return deCasteljau(xs, ys, t);
    }

    /** de Casteljau; overwrites the arrays. */
    private static Point2 deCasteljau(double[] xs, double[] ys, double t) {
        for (int level = xs.length - 1; level > 0; level--) {
            for (int i = 0; i < level; i++) {
                xs[i] += (xs[i + 1] - xs[i]) * t;
                ys[i] += (ys[i + 1] - ys[i]) * t;
            }
        }
        return new Point2(xs[0], ys[0]);
    }

    private double tAt(double s) {
        if (length < TINY) {
            return 0.0;
        }
        double c = Math.max(0.0, Math.min(length, s));
        int lo = 0;
        int hi = sTable.length - 1;
        while (hi - lo > 1) {
            int mid = (lo + hi) >>> 1;
            if (sTable[mid] <= c) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        double span = sTable[hi] - sTable[lo];
        double f = span < TINY ? 0.0 : (c - sTable[lo]) / span;
        return tTable[lo] + f * (tTable[hi] - tTable[lo]);
    }

    public Point2 pointAt(double s) {
        return bezier(tAt(s));
    }

    /** Direction of travel (rad) at arc length s. */
    public double directionAt(double s) {
        if (length < TINY) {
            return from.heading;
        }
        double t = tAt(s);
        Point2 d = derivative(t);
        if (Math.hypot(d.x, d.y) < 1e-6) {
            // control points coincide at this end: use a point slightly further along
            double back = Math.max(0.0, s - 0.5);
            double fwd = Math.min(length, s + 0.5);
            Point2 a = bezier(tAt(back));
            Point2 b = bezier(tAt(fwd));
            d = new Point2(b.x - a.x, b.y - a.y);
            if (Math.hypot(d.x, d.y) < 1e-9) {
                return from.heading;
            }
        }
        return Math.atan2(d.y, d.x);
    }

    /**
     * Robot heading (rad) at arc length s. A plan's point-towards zones and rotation targets steer
     * it like PathPlanner.
     */
    public double headingAt(double s) {
        if (!plan.steersHeading() || length < TINY) {
            return modeHeadingAt(s);
        }
        double f = shareAt(s);
        PathPlan.PointTowardsZone zone = plan.zoneAt(f);
        if (zone != null) {
            return facing(pointAt(s), zone.point, zone.withBack, modeHeadingAt(s));
        }
        double f0 = 0.0;
        double h0 = modeHeadingAt(0.0);
        double f1 = 1.0;
        double h1 = modeHeadingAt(length);
        for (PathPlan.RotationTarget t : plan.rotationTargets()) {
            if (t.at <= f && t.at >= f0) {
                f0 = t.at;
                h0 = t.headingRad;
            }
            if (t.at >= f && t.at <= f1) {
                f1 = t.at;
                h1 = t.headingRad;
            }
        }
        for (PathPlan.PointTowardsZone z : plan.pointTowardsZones()) {
            if (z.to <= f && z.to >= f0) {
                f0 = z.to;
                h0 = facing(pointAt(z.to * length), z.point, z.withBack, h0);
            }
            if (z.from >= f && z.from <= f1) {
                f1 = z.from;
                h1 = facing(pointAt(z.from * length), z.point, z.withBack, h1);
            }
        }
        double share = f1 - f0 < 1e-9 ? 1.0 : (f - f0) / (f1 - f0);
        return Angles.normalize(h0 + Angles.error(h0, h1) * share);
    }

    private static double facing(Point2 p, Point2 point, boolean withBack, double fallback) {
        if (p.distanceTo(point) < TINY) {
            return fallback;
        }
        double toPoint = Math.atan2(point.y - p.y, point.x - p.x);
        return Angles.normalize(withBack ? toPoint + Math.PI : toPoint);
    }

    private double modeHeadingAt(double s) {
        double frac = length < TINY ? 1.0 : Math.max(0.0, Math.min(1.0, s / length));
        switch (mode) {
            case TANGENT:
                return Angles.normalize(directionAt(s));
            case REVERSE_TANGENT:
                return Angles.normalize(directionAt(s) + Math.PI);
            case LINEAR:
                return Angles.normalize(from.heading + linearTurn * linearTurnShare(frac));
            case CONSTANT:
                return target.heading;
            case FACE_POINT: {
                Point2 p = pointAt(s);
                if (p.distanceTo(facePoint) < TINY) {
                    return from.heading;
                }
                double toPoint = Math.atan2(facePoint.y - p.y, facePoint.x - p.x);
                return Angles.normalize(faceWithBack ? toPoint + Math.PI : toPoint);
            }
            default:
                throw new IllegalStateException("unhandled heading mode " + mode);
        }
    }

    private static final double MIN_TURN_DONE_SHARE = 0.05;

    /**
     * Share of a LINEAR leg's turn done at {@code frac} of the leg: it ends at
     * Run.LINEAR_TURN_DONE_SHARE.
     */
    public static double linearTurnShare(double frac) {
        double done = Math.max(MIN_TURN_DONE_SHARE, Math.min(1.0, AutoPlanning.Run.LINEAR_TURN_DONE_SHARE));
        return Math.max(0.0, Math.min(1.0, frac / done));
    }

    public Pose2 poseAt(double s) {
        Point2 p = pointAt(s);
        return new Pose2(p.x, p.y, headingAt(s));
    }

    public Pose2 start() {
        return poseAt(0.0);
    }

    public Pose2 end() {
        return poseAt(length);
    }

    /** Size (rad) of the turn in place before the leg moves. */
    public double preTurnRadians() {
        return Math.abs(Angles.error(from.heading, headingAt(0.0)));
    }

    /** Poses of the turn in place, every {@code stepRadians}; empty if none. */
    public List<Pose2> turnInPlaceSamples(double stepRadians) {
        List<Pose2> out = new ArrayList<Pose2>();
        double total = preTurnSignedRadians();
        if (Math.abs(total) < TINY) {
            return out;
        }
        int n = (int) Math.ceil(Math.abs(total) / stepRadians);
        Point2 p0 = pointAt(0.0);
        for (int i = 1; i <= n; i++) {
            out.add(new Pose2(p0.x, p0.y, from.heading + total * i / n));
        }
        return out;
    }

    /** Signed turn in place (rad, + = counter-clockwise). */
    public double preTurnSignedRadians() {
        return Angles.error(from.heading, headingAt(0.0));
    }

    /** The start pose after {@code turned} radians of the pre-turn. */
    public Pose2 turnPoseAt(double turned) {
        Point2 p0 = pointAt(0.0);
        double total = preTurnSignedRadians();
        return new Pose2(p0.x, p0.y, from.heading + Math.copySign(turned, total));
    }

    /** Turn in place plus every heading change along the way (rad). */
    public double totalTurnRadians() {
        double total = preTurnRadians();
        double prev = headingAt(0.0);
        List<Pose2> samples = sample(1.0);
        for (Pose2 p : samples) {
            total += Math.abs(Angles.error(prev, p.heading));
            prev = p.heading;
        }
        return total;
    }

    /** Poses every {@code stepIn} inches, start and end included. */
    public List<Pose2> sample(double stepIn) {
        if (!(stepIn > 0.0)) {
            throw new IllegalArgumentException("sample step must be > 0");
        }
        return posesAt(sampleArcLengths(stepIn));
    }

    public List<Double> sampleArcLengths(double stepIn) {
        List<Double> out = new ArrayList<Double>();
        if (length < TINY) {
            out.add(0.0);
            return out;
        }
        int n = (int) Math.floor(length / stepIn + 1e-9);
        for (int i = 0; i <= n; i++) {
            out.add(Math.min(length, i * stepIn));
        }
        if (length - n * stepIn > 1e-6) {
            out.add(length);
        }
        return out;
    }

    /**
     * Arc lengths as above, also cut wherever the heading changes more than {@code
     * maxHeadingStepRad}.
     */
    public List<Double> sampleArcLengths(double stepIn, double maxHeadingStepRad) {
        if (!(maxHeadingStepRad > 0.0)) {
            throw new IllegalArgumentException("heading step must be > 0");
        }
        List<Double> base = sampleArcLengths(stepIn);
        List<Double> out = new ArrayList<Double>();
        out.add(base.get(0));
        for (int i = 1; i < base.size(); i++) {
            cut(base.get(i - 1), base.get(i), maxHeadingStepRad, out, 0);
            out.add(base.get(i));
        }
        return out;
    }

    /** Arc length (in) where the heading JUMPS (a path nothing can follow), or NaN. */
    public double headingJumpArc() {
        if (!jumpKnown) {
            jumpKnown = true;
            double maxStep = Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG);
            List<Double> arcs = sampleArcLengths(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN, maxStep);
            for (int i = 1; i < arcs.size(); i++) {
                double turn = Math.abs(Angles.error(headingAt(arcs.get(i - 1)), headingAt(arcs.get(i))));
                if (turn > maxStep + TINY_ANGLE) {
                    jumpArc = arcs.get(i);
                    break;
                }
            }
        }
        return jumpArc;
    }

    public List<Pose2> sample(double stepIn, double maxHeadingStepRad) {
        return posesAt(sampleArcLengths(stepIn, maxHeadingStepRad));
    }

    private List<Pose2> posesAt(List<Double> arcs) {
        List<Pose2> out = new ArrayList<Pose2>();
        for (double s : arcs) {
            out.add(poseAt(s));
        }
        return out;
    }

    private void cut(double a, double b, double maxStep, List<Double> out, int depth) {
        if (depth >= MAX_CUT_DEPTH || b - a < TINY) {
            return;
        }
        double m = (a + b) / 2.0;
        double first = Angles.error(headingAt(a), headingAt(m));
        double second = Angles.error(headingAt(m), headingAt(b));
        boolean tooBig = Math.abs(first + second) > maxStep || Math.abs(first) > maxStep || Math.abs(second) > maxStep;
        // a swing out and back inside the gap would be hidden by the ends alone
        boolean wiggle = first * second < 0.0 && Math.abs(first) + Math.abs(second) > maxStep;
        if (!tooBig && !wiggle) {
            return;
        }
        cut(a, m, maxStep, out, depth + 1);
        out.add(m);
        cut(m, b, maxStep, out, depth + 1);
    }
}
