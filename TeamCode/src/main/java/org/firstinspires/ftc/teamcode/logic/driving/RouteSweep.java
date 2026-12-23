package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Checks that a route keeps the robot's real rectangle off the walls, HIVE and FLOWER plates at EVERY point, even while turning. Used
 * while driving (auto-aim and park); the autos use logic/routes/Sweep. Gap (in): negative = overlap. Needed gap = the clearance, but at
 * most the gap at the start.
 */
public final class RouteSweep {

    /** How finely a route is sampled. */
    public static final class Settings {
        /** Longest step (in) and biggest turn (deg) between samples. */
        public double stepIn;
        public double stepDeg;
        /** A gap this much (in) too small is forgiven, for rounding. */
        public double toleranceIn;
        /** Pieces are never cut shorter than this (in). */
        public double minStepIn;

        public static Settings fromConstants() {
            Settings s = new Settings();
            s.stepIn = AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_IN;
            s.stepDeg = AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_DEG;
            s.toleranceIn = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN;
            s.minStepIn = AutoAimSettings.AutoShoot.PATH_SWEEP_MIN_STEP_IN;
            return s;
        }
    }

    /** The first place a route fails the check. */
    public static final class Violation {
        /** Inches along the route at the failing sample. */
        public final double distanceIn;
        public final Pose2 pose;
        /** What the robot got too close to. */
        public final String what;
        /** The gap there and the gap needed (in). */
        public final double gapIn;
        public final double requiredIn;

        Violation(double distanceIn, Pose2 pose, String what, double gapIn, double requiredIn) {
            this.distanceIn = distanceIn;
            this.pose = pose;
            this.what = what;
            this.gapIn = gapIn;
            this.requiredIn = requiredIn;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%.2f in along the route at %s: gap to %s is %.2f in, needs %.2f in",
                    distanceIn, pose, what, gapIn, requiredIn);
        }
    }

    /** Slack that forgives rounding (in or rad). */
    private static final double TINY = 1e-9;

    private final Rect field;
    private final double wallClearanceIn;
    private final List<Rect> obstacles;
    // Judged by their true shape (HIVE foot bars and leg stubs).
    private final List<ConvexPolygon> solids;
    private final double obstacleMarginIn;
    private final RobotShape robot;
    private final Settings settings;
    private final double reachIn;
    // One entry per thing to stay away from: the four walls, then the boxes, then the solids.
    private final int count;
    private final String[] names;
    private final double[] clearance;

    /** {@code obstacles}: the REAL boxes, not yet grown by any margin. Clearance and margin in inches. */
    public RouteSweep(Rect field, double wallClearanceIn, List<Rect> obstacles, double obstacleMarginIn,
                      RobotShape robot, Settings settings) {
        this(field, wallClearanceIn, obstacles, new ArrayList<ConvexPolygon>(), obstacleMarginIn, robot, settings);
    }

    /** The same plus convex polygon obstacles, judged by their true shape so the lane between them stays open. */
    public RouteSweep(Rect field, double wallClearanceIn, List<Rect> obstacles, List<ConvexPolygon> solids, double obstacleMarginIn,
                      RobotShape robot, Settings settings) {
        this.field = field;
        this.wallClearanceIn = wallClearanceIn;
        this.obstacles = new ArrayList<Rect>(obstacles);
        this.solids = new ArrayList<ConvexPolygon>(solids);
        this.obstacleMarginIn = obstacleMarginIn;
        this.robot = robot;
        this.settings = settings;

        Footprint upright = Footprint.of(new Pose2(0.0, 0.0, 0.0), robot);
        double reach = 0.0;
        for (int i = 0; i < 4; i++) {
            reach = Math.max(reach, Math.hypot(upright.corner(i).x, upright.corner(i).y));
        }
        this.reachIn = reach;

        count = 4 + this.obstacles.size() + this.solids.size();
        names = new String[count];
        clearance = new double[count];
        names[0] = String.format(Locale.ROOT, "wall x = %.1f", field.minX);
        names[1] = String.format(Locale.ROOT, "wall x = %.1f", field.maxX);
        names[2] = String.format(Locale.ROOT, "wall y = %.1f", field.minY);
        names[3] = String.format(Locale.ROOT, "wall y = %.1f", field.maxY);
        for (int i = 0; i < 4; i++) {
            clearance[i] = wallClearanceIn;
        }
        for (int k = 0; k < this.obstacles.size(); k++) {
            names[4 + k] = "obstacle " + k + " " + this.obstacles.get(k);
            clearance[4 + k] = obstacleMarginIn;
        }
        for (int k = 0; k < this.solids.size(); k++) {
            int at = 4 + this.obstacles.size() + k;
            names[at] = "solid " + k + " " + this.solids.get(k);
            clearance[at] = obstacleMarginIn;
        }
    }

    /** Radius (in) of the circle around the rotation center that holds the whole robot. */
    public double reachIn() {
        return reachIn;
    }

    /** True if the robot may face ANY direction with its rotation center at (x, y) and still keep the clearances. */
    public boolean anyHeadingIsSafeAt(double x, double y) {
        if (x - reachIn < field.minX + wallClearanceIn - TINY || x + reachIn > field.maxX - wallClearanceIn + TINY
                || y - reachIn < field.minY + wallClearanceIn - TINY || y + reachIn > field.maxY - wallClearanceIn + TINY) {
            return false;
        }
        for (Rect o : obstacles) {
            // The center must be outside the box grown by reach plus margin (stricter at the corners, never looser).
            if (o.inflate(reachIn + obstacleMarginIn - TINY).containsStrictly(x, y)) {
                return false;
            }
        }
        for (ConvexPolygon s : solids) {
            if (s.bounds().inflate(reachIn + obstacleMarginIn - TINY).containsStrictly(x, y)) {
                return false;
            }
        }
        return true;
    }

    /** The first violation of a route, or null if the robot stays clear everywhere. */
    public Violation check(HeadingProfile profile) {
        if (profile.isEmpty()) {
            return checkSpin(profile);
        }
        Along along = profile::poseAt;
        double[] gaps = gapsAt(along, 0.0);
        double[] need = need(gaps);
        for (int leg = 0; leg < profile.vertexCount() - 1; leg++) {
            double sA = profile.distanceAtVertex(leg);
            double length = profile.distanceAtVertex(leg + 1) - sA;
            double turn = Math.abs(profile.headingAtVertex(leg + 1) - profile.headingAtVertex(leg));
            Violation v = walk(along, sA, length, turn, turn / length, gaps, need);
            if (v != null) {
                return v;
            }
        }
        return null;
    }

    /**
     * Checks {@code length} inches from {@code sA} on in equal steps. {@code gaps}: the gaps at sA, on return those at the end.
     * {@code turn}: rad in all; {@code rate}: rad per in.
     */
    private Violation walk(Along along, double sA, double length, double turn, double rate, double[] gaps, double[] need) {
        int pieces = (int) Math.max(1.0, Math.max(Math.ceil(length / settings.stepIn - TINY),
                Math.ceil(turn / Math.toRadians(settings.stepDeg) - TINY)));
        double sPrev = sA;
        for (int k = 1; k <= pieces; k++) {
            double s = sA + length * k / pieces;
            double[] here = gapsAt(along, s);
            Violation v = piece(along, sPrev, gaps, s, here, rate, need);
            if (v != null) {
                return v;
            }
            sPrev = s;
            System.arraycopy(here, 0, gaps, 0, count);
        }
        return null;
    }

    public boolean isSafe(HeadingProfile profile) {
        return check(profile) == null;
    }

    /**
     * A route with no legs: the robot moves and turns at once, so a corner can swing through a wall. Distance (in) = the move plus the arc
     * of the farthest corner.
     */
    private Violation checkSpin(HeadingProfile profile) {
        double turn = profile.turnInPlaceRad();
        double moveIn = Math.hypot(profile.holdX() - profile.x(0), profile.holdY() - profile.y(0));
        double travel = moveIn + reachIn * Math.abs(turn);
        if (travel <= TINY) {
            return null;
        }
        double x0 = profile.x(0);
        double y0 = profile.y(0);
        double heading0 = profile.startHeading();
        double x1 = profile.holdX();
        double y1 = profile.holdY();
        Along spin = distance -> {
            double u = Math.max(0.0, Math.min(1.0, distance / travel));
            return new Pose2(x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, heading0 + turn * u);
        };
        double[] gaps = gapsAt(spin, 0.0);
        // travel already counts the corner's arc: turn rate 0
        return walk(spin, 0.0, travel, Math.abs(turn), 0.0, gaps, need(gaps));
    }

    private double[] need(double[] startGaps) {
        double[] need = new double[count];
        for (int c = 0; c < count; c++) {
            need[c] = Math.min(clearance[c], startGaps[c]) - settings.toleranceIn;
        }
        return need;
    }

    /** Where the robot is after some distance (in). */
    private interface Along {
        Pose2 poseAt(double distance);
    }

    /** Checks the piece between two samples, cutting it in half where the end gaps cannot prove it safe. {@code rate}: rad per in. */
    private Violation piece(Along along, double sA, double[] gapsA, double sB, double[] gapsB,
                            double rate, double[] need) {
        // No point of the robot moves more than this from the nearer end sample: enough gap at both ends = safe.
        double driven = sB - sA;
        double halfTravel = 0.5 * driven * (1.0 + reachIn * rate);
        boolean proven = true;
        for (int c = 0; c < count; c++) {
            if (Math.min(gapsA[c], gapsB[c]) - halfTravel < need[c]) {
                proven = false;
                break;
            }
        }
        if (proven) {
            return null;
        }
        if (driven <= settings.minStepIn) {
            for (int c = 0; c < count; c++) {
                if (gapsB[c] < need[c]) {
                    return new Violation(sB, along.poseAt(sB), names[c], gapsB[c], need[c] + settings.toleranceIn);
                }
            }
            return null;
        }
        double sM = 0.5 * (sA + sB);
        double[] gapsM = gapsAt(along, sM);
        Violation first = piece(along, sA, gapsA, sM, gapsM, rate, need);
        if (first != null) {
            return first;
        }
        return piece(along, sM, gapsM, sB, gapsB, rate, need);
    }

    private double[] gapsAt(Along along, double s) {
        Footprint f = Footprint.of(along.poseAt(s), robot);
        double[] g = new double[count];
        Rect b = f.bounds();
        g[0] = b.minX - field.minX;
        g[1] = field.maxX - b.maxX;
        g[2] = b.minY - field.minY;
        g[3] = field.maxY - b.maxY;
        for (int k = 0; k < obstacles.size(); k++) {
            g[4 + k] = gapToRect(f, obstacles.get(k));
        }
        for (int k = 0; k < solids.size(); k++) {
            g[4 + obstacles.size() + k] = f.signedGap(solids.get(k));
        }
        return g;
    }

    /**
     * Signed gap (in) between the robot and a box: the best separation along the field's and the robot's axes. Never over-states the true
     * gap.
     */
    static double gapToRect(Footprint f, Rect r) {
        Rect b = f.bounds();
        double best = Math.max(Math.max(b.minX - r.maxX, r.minX - b.maxX), Math.max(b.minY - r.maxY, r.minY - b.maxY));
        double c = Math.cos(f.pose().heading);
        double s = Math.sin(f.pose().heading);
        double[][] axes = {{c, s}, {-s, c}};
        double[] rx = {r.minX, r.maxX, r.maxX, r.minX};
        double[] ry = {r.minY, r.minY, r.maxY, r.maxY};
        double[] fx = new double[4];
        double[] fy = new double[4];
        for (int i = 0; i < 4; i++) {
            fx[i] = f.corner(i).x;
            fy[i] = f.corner(i).y;
        }
        for (double[] a : axes) {
            double fMin = Double.POSITIVE_INFINITY;
            double fMax = Double.NEGATIVE_INFINITY;
            double rMin = Double.POSITIVE_INFINITY;
            double rMax = Double.NEGATIVE_INFINITY;
            for (int i = 0; i < 4; i++) {
                double pf = fx[i] * a[0] + fy[i] * a[1];
                fMin = Math.min(fMin, pf);
                fMax = Math.max(fMax, pf);
                double pr = rx[i] * a[0] + ry[i] * a[1];
                rMin = Math.min(rMin, pr);
                rMax = Math.max(rMax, pr);
            }
            best = Math.max(best, Math.max(rMin - fMax, fMin - rMax));
        }
        return best;
    }
}
