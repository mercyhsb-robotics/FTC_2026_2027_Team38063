package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Checks that a route keeps the robot's real rectangle off the field walls, HIVE and FLOWER plates at EVERY point, even while turning.
 * Gap (in): positive = clear, 0 = touching, negative = overlap. Needed gap = wall clearance or obstacle margin, at most the start gap.
 * Used while driving (auto-aim and park plans). The route checker for the autos is a different class: logic/routes/Sweep.
 */
public final class RouteSweep {

    /** How finely a route is sampled; the values are the PATH_SWEEP_ constants in {@link AutoAimSettings.AutoShoot}. */
    public static final class Settings {
        /** Sample at least every this many inches of driving. */
        public double stepIn;
        /** Sample at least every this many degrees of turning. */
        public double stepDeg;
        /** A gap this much (inches) below the required one is forgiven, for rounding. */
        public double toleranceIn;
        /** Pieces are never cut shorter than this many inches. */
        public double minStepIn;

        /** The settings the robot runs with. */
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
        /** Inches driven from the start of the route to the failing sample. */
        public final double distanceIn;
        /** The robot's pose at the failing sample. */
        public final Pose2 pose;
        /** What the robot got too close to, for example "wall x = 0.0" or "obstacle 0 x[40.00,60.00] y[40.00,60.00]". */
        public final String what;
        /** The gap at that sample, inches (negative = the robot overlaps it by that much). */
        public final double gapIn;
        /** The gap the route had to keep, inches. */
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
    // Non-box obstacles (the HIVE foot bars and leg stubs), judged by their true shape.
    private final List<ConvexPolygon> solids;
    private final double obstacleMarginIn;
    private final RobotShape robot;
    private final Settings settings;
    // Radius (in) of the smallest circle around the rotation center that holds the robot; sets how fast a corner moves while turning.
    private final double reachIn;
    // One entry per thing to stay away from: the four walls, then the boxes, then the solids.
    private final int count;
    private final String[] names;
    private final double[] clearance;

    /**
     * @param field            the whole field (its four sides are the walls)
     * @param wallClearanceIn  empty space kept between the robot and a wall, in inches
     * @param obstacles        the REAL keep-out boxes (HIVE frame, FLOWER plates), not yet grown by any margin
     * @param obstacleMarginIn empty space kept between the robot and an obstacle, in inches
     */
    public RouteSweep(Rect field, double wallClearanceIn, List<Rect> obstacles, double obstacleMarginIn,
                      RobotShape robot, Settings settings) {
        this(field, wallClearanceIn, obstacles, new ArrayList<ConvexPolygon>(), obstacleMarginIn, robot, settings);
    }

    /**
     * As the constructor above, plus convex POLYGON obstacles (HIVE foot bars and leg stubs, {@link HiveSolid}), judged by
     * their true shape so the open lane between them stays open. They keep {@code obstacleMarginIn} like a box.
     */
    public RouteSweep(Rect field, double wallClearanceIn, List<Rect> obstacles, List<ConvexPolygon> solids, double obstacleMarginIn,
                      RobotShape robot, Settings settings) {
        this.field = field;
        this.wallClearanceIn = wallClearanceIn;
        this.obstacles = new ArrayList<Rect>(obstacles);
        this.solids = new ArrayList<ConvexPolygon>(solids);
        this.obstacleMarginIn = obstacleMarginIn;
        this.robot = robot;
        this.settings = settings;

        // Farthest corner from the center of rotation, measured on a real Footprint so all checks agree.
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

    /** Radius (in) of the smallest circle around the rotation center that holds the whole robot. */
    public double reachIn() {
        return reachIn;
    }

    /**
     * True if, with its rotation center at (x, y), the robot may face ANY direction and still keep the wall clearance and
     * obstacle margin (the circle of radius {@link #reachIn} around the point is clear). The planner uses it to find where it may turn.
     */
    public boolean anyHeadingIsSafeAt(double x, double y) {
        if (x - reachIn < field.minX + wallClearanceIn - TINY || x + reachIn > field.maxX - wallClearanceIn + TINY
                || y - reachIn < field.minY + wallClearanceIn - TINY || y + reachIn > field.maxY - wallClearanceIn + TINY) {
            return false;
        }
        for (Rect o : obstacles) {
            // The center may not be inside the box grown by reach plus margin (square corners: stricter, never looser).
            if (o.inflate(reachIn + obstacleMarginIn - TINY).containsStrictly(x, y)) {
                return false;
            }
        }
        for (ConvexPolygon s : solids) {
            // The same, using the polygon's bounding box (stricter, never looser).
            if (s.bounds().inflate(reachIn + obstacleMarginIn - TINY).containsStrictly(x, y)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Checks a whole route: null if the rectangle stays clear everywhere, otherwise the first violation. A route with NO legs
     * (see {@link HeadingProfile#isEmpty()}) is checked as a spin ({@link #checkSpin}).
     */
    public Violation check(HeadingProfile profile) {
        if (profile.isEmpty()) {
            return checkSpin(profile);
        }
        Along along = new OnRoute(profile);
        // The start gaps decide the required gaps.
        double[] startGaps = gapsAt(along, 0.0);
        double[] need = need(startGaps);
        double stepRad = Math.toRadians(settings.stepDeg);
        double[] previous = startGaps;
        for (int leg = 0; leg < profile.vertexCount() - 1; leg++) {
            double sA = profile.distanceAtVertex(leg);
            double sB = profile.distanceAtVertex(leg + 1);
            double length = sB - sA;
            double turn = Math.abs(profile.headingAtVertex(leg + 1) - profile.headingAtVertex(leg));
            // Turn rate along this leg, radians per inch (constant).
            double rate = turn / length;
            // Equal pieces, no longer than the step and with no more turning than the heading step.
            int pieces = (int) Math.max(1.0, Math.max(Math.ceil(length / settings.stepIn - TINY),
                    Math.ceil(turn / stepRad - TINY)));
            double sPrev = sA;
            for (int k = 1; k <= pieces; k++) {
                double s = sA + length * k / pieces;
                double[] here = gapsAt(along, s);
                Violation v = piece(along, sPrev, previous, s, here, rate, need);
                if (v != null) {
                    return v;
                }
                sPrev = s;
                previous = here;
            }
        }
        return null;
    }

    /** True if {@link #check} finds nothing wrong with the route. */
    public boolean isSafe(HeadingProfile profile) {
        return check(profile) == null;
    }

    /**
     * Checks a route with no legs: the robot HOLDS the pose, moving and turning at once, so a corner can swing through a wall.
     * Null if the robot does not move or the spin stays clear; distance (in) = the move plus the arc of the farthest corner.
     */
    private Violation checkSpin(HeadingProfile profile) {
        double turn = profile.turnInPlaceRad();
        double moveIn = Math.hypot(profile.holdX() - profile.x(0), profile.holdY() - profile.y(0));
        // Travel of the farthest corner: the move plus its arc while turning.
        double travel = moveIn + reachIn * Math.abs(turn);
        if (travel <= TINY) {
            return null;                    // already there and facing right: nothing to do
        }
        Along spin = new Spin(profile.x(0), profile.y(0), profile.startHeading(), profile.holdX(), profile.holdY(), turn, travel);
        double[] startGaps = gapsAt(spin, 0.0);
        double[] need = need(startGaps);
        double stepRad = Math.toRadians(settings.stepDeg);
        int pieces = (int) Math.max(1.0, Math.max(Math.ceil(travel / settings.stepIn - TINY),
                Math.ceil(Math.abs(turn) / stepRad - TINY)));
        double[] previous = startGaps;
        double sPrev = 0.0;
        for (int k = 1; k <= pieces; k++) {
            double s = travel * k / pieces;
            double[] here = gapsAt(spin, s);
            // s is corner travel, so no part of the robot moves more than ds: rate 0.
            Violation v = piece(spin, sPrev, previous, s, here, 0.0, need);
            if (v != null) {
                return v;
            }
            sPrev = s;
            previous = here;
        }
        return null;
    }

    /** The gap each wall and obstacle must keep: the clearance, but never more than the robot has at the start. */
    private double[] need(double[] startGaps) {
        double[] need = new double[count];
        for (int c = 0; c < count; c++) {
            need[c] = Math.min(clearance[c], startGaps[c]) - settings.toleranceIn;
        }
        return need;
    }

    /** Where the robot is after some distance: a route (inches driven) or a spin (inches of corner travel). */
    private interface Along {
        Pose2 poseAt(double distance);
    }

    /** A driven route, asked through its {@link HeadingProfile}. */
    private static final class OnRoute implements Along {
        private final HeadingProfile profile;

        OnRoute(HeadingProfile profile) {
            this.profile = profile;
        }

        @Override
        public Pose2 poseAt(double distance) {
            return profile.poseAt(distance);
        }
    }

    /**
     * The move of an empty route: from the start pose to the hold point while the heading turns by {@code turnRad}, spread
     * evenly over {@code travel} (the move plus the arc of the farthest corner).
     */
    private static final class Spin implements Along {
        private final double x0;
        private final double y0;
        private final double heading0;
        private final double x1;
        private final double y1;
        private final double turnRad;
        private final double travel;

        Spin(double x0, double y0, double heading0, double x1, double y1, double turnRad, double travel) {
            this.x0 = x0;
            this.y0 = y0;
            this.heading0 = heading0;
            this.x1 = x1;
            this.y1 = y1;
            this.turnRad = turnRad;
            this.travel = travel;
        }

        @Override
        public Pose2 poseAt(double distance) {
            double u = Math.max(0.0, Math.min(1.0, distance / travel));
            return new Pose2(x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, heading0 + turnRad * u);
        }
    }

    /**
     * Checks the route piece between two samples with known gaps, cutting it in half where the end gaps cannot prove it
     * safe. {@code rate} is the turn rate along the piece, radians per inch.
     */
    private Violation piece(Along along, double sA, double[] gapsA, double sB, double[] gapsB,
                            double rate, double[] need) {
        // No point moves more than (driven + corner radius x turn), so none is farther than HALF of that from the nearer end sample.
        // If both end gaps still suffice after backing off that much, the piece is safe (this also proves both ends clear).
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
            // Cannot cut finer: only the end sample is left to check (the start was checked as the end of the piece before).
            for (int c = 0; c < count; c++) {
                if (gapsB[c] < need[c]) {
                    return violation(along, sB, c, gapsB[c], need[c]);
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

    private Violation violation(Along along, double s, int c, double gap, double required) {
        return new Violation(s, along.poseAt(s), names[c], gap, required + settings.toleranceIn);
    }

    /** The gap (in) to every wall and obstacle at a distance along the route (or spin). */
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
     * Signed gap (in) between the robot's rectangle and a box: positive = clear space, negative = overlap depth. It takes the
     * best separation along the field x and y and the robot's forward and left axes. It never over-states the true gap.
     */
    static double gapToRect(Footprint f, Rect r) {
        Rect b = f.bounds();
        // Separation along the field's x and y directions.
        double best = Math.max(Math.max(b.minX - r.maxX, r.minX - b.maxX), Math.max(b.minY - r.maxY, r.minY - b.maxY));
        // Separation along the robot's own two axes: forward and left.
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
