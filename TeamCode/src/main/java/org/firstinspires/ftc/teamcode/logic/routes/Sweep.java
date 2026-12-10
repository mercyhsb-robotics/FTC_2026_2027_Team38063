package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Checks a rule against EVERY pose of a leg, not only the sampled ones, and proves nothing was missed:
 * the obstacle is grown by half the largest travel between samples ({@link #maxTravelBetweenSamples()}); unproven gaps are cut in half.
 * Used by the route checker. The check of auto-aim and park plans while driving is a different class: logic/driving/RouteSweep.
 */
final class Sweep {
    /** Rounding guard, not a tuning value. */
    private static final double TINY = 1e-9;
    /** Keeps the findings of the drive after those of the turn when sorting. */
    private static final double PHASE_SPAN = 1e6;

    private Sweep() {
    }

    /** One continuous movement of the robot, described by a parameter {@code u}. */
    interface Motion {
        /** The robot pose at {@code u} (drive: arc length, in; turn in place: radians turned). */
        Pose2 poseAt(double u);

        /** The most any point of the robot moves between {@code u0} and {@code u1}, in. */
        double travel(double u0, double u1);

        /** Distance along the path at {@code u}, in, for reports (0 for a turn in place). */
        double arc(double u);
    }

    /** How deep the robot is into what a rule keeps it out of, in: above 0 = rule broken, below 0 = clear by that much. */
    interface Depth {
        double at(Pose2 pose);
    }

    /** Everything found while sweeping one rule over a leg. */
    static final class Result {
        /** Number of tested poses that break the rule. */
        int count;
        /** Distance along the leg of the first and of the last broken pose, in. */
        double firstArc = Double.POSITIVE_INFINITY;
        double lastArc = Double.NEGATIVE_INFINITY;
        /** The first broken pose along the leg (null if none). */
        Pose2 firstPose;
        /** The largest depth found, in (negative infinity if nothing broke the rule). */
        double worst = Double.NEGATIVE_INFINITY;
        /** True if a gap is still unproven after {@code SWEEP_MAX_CUTS} cuts: the heading JUMPS there (see {@link #refine}). */
        boolean unprovable;
        /** The first unproven gap (valid only if {@link #unprovable}): distance along the leg, in, and the pose. */
        double unprovableArc;
        Pose2 unprovablePose;

        private double firstKey = Double.POSITIVE_INFINITY;

        void add(double order, double arc, Pose2 pose, double depth) {   // order: sorts findings along the leg
            count++;
            if (order < firstKey) {
                firstKey = order;
                firstArc = arc;
                firstPose = pose;
            }
            lastArc = Math.max(lastArc, arc);
            worst = Math.max(worst, depth);
        }

        boolean broken() {
            return count > 0;
        }
    }

    /** The most any point of the robot moves between two neighbouring samples, in. */
    static double maxTravelBetweenSamples() {
        return AutoPlanning.Checker.PATH_SAMPLE_STEP_IN
                + Footprint.circumscribedRadiusIn() * Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG);
    }

    /** How far an obstacle is grown for the first cheap test, in: half of {@link #maxTravelBetweenSamples()}. */
    static double obstacleGrowthIn() {
        return maxTravelBetweenSamples() / 2.0;
    }

    /** Sweeps a rule over one whole leg: the turn in place before it (if any), then the drive, both end poses included. */
    static Result run(DrivePath leg, Depth depth) {
        Result total = new Result();
        double turn = Math.abs(leg.preTurnSignedRadians());
        if (turn > 0.0) {
            // The first pose of the turn is where the previous step left the robot (already reported).
            run(new TurnMotion(leg), turnParameters(turn), depth, false, 0, total);
        }
        run(new LegMotion(leg), leg.sampleArcLengths(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN,
                Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG)), depth, true, 1, total);
        return total;
    }

    /** The coarse parameters of a turn, radians: 0, then every TURN_SAMPLE_STEP_DEG, then the full turn. */
    private static List<Double> turnParameters(double totalRadians) {
        List<Double> out = new ArrayList<Double>();
        double step = Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG);
        int n = (int) Math.ceil(totalRadians / step - TINY);
        for (int i = 0; i <= n; i++) {
            out.add(Math.min(totalRadians, i * step));
        }
        return out;
    }

    /**
     * Sweeps a rule along one motion. {@code coarse}: ascending sample parameters; {@code reportFirst}: report a broken first sample;
     * {@code phase} (0 turn, 1 drive) orders the findings, which go to {@code into}.
     */
    static void run(Motion motion, List<Double> coarse, Depth depth, boolean reportFirst, int phase, Result into) {
        int n = coarse.size();
        double[] d = new double[n];
        for (int i = 0; i < n; i++) {
            Pose2 pose = motion.poseAt(coarse.get(i));
            d[i] = depth.at(pose);
            if (d[i] > 0.0 && (i > 0 || reportFirst)) {
                into.add(phase * PHASE_SPAN + coarse.get(i), motion.arc(coarse.get(i)), pose, d[i]);
            }
        }
        for (int i = 1; i < n; i++) {
            refine(motion, depth, coarse.get(i - 1), d[i - 1], coarse.get(i), d[i], phase, into, 0);
        }
    }

    /** The proof step: show that no pose between {@code ua} and {@code ub} breaks the rule, or cut the gap in half and test both halves. */
    private static void refine(Motion motion, Depth depth, double ua, double da, double ub, double db, int phase,
                               Result into, int cuts) {
        if (into.unprovable) {
            return;
        }
        double bound = (da + db + motion.travel(ua, ub)) / 2.0;    // no pose between can be deeper than this
        double known = Math.max(Math.max(da, db), 0.0);            // the deepest the two ends already show
        if (bound <= known + AutoPlanning.Checker.SWEEP_RESOLUTION_IN) {
            return;
        }
        double um = (ua + ub) / 2.0;
        if (cuts >= AutoPlanning.Checker.SWEEP_MAX_CUTS) {
            // A gap that stays unproven however small means the heading JUMPS inside it (a cusp): stop and say so.
            into.unprovable = true;
            into.unprovableArc = motion.arc(um);
            into.unprovablePose = motion.poseAt(um);
            return;
        }
        Pose2 pose = motion.poseAt(um);
        double dm = depth.at(pose);
        if (dm > 0.0) {
            into.add(phase * PHASE_SPAN + um, motion.arc(um), pose, dm);
        }
        refine(motion, depth, ua, da, um, dm, phase, into, cuts + 1);
        refine(motion, depth, um, dm, ub, db, phase, into, cuts + 1);
    }

    /** Turning in place at the start of a leg; the parameter is the angle turned so far, radians. */
    private static final class TurnMotion implements Motion {
        private final DrivePath leg;
        private final double radius = Footprint.circumscribedRadiusIn();

        TurnMotion(DrivePath leg) {
            this.leg = leg;
        }

        @Override
        public Pose2 poseAt(double u) {
            return leg.turnPoseAt(u);
        }

        @Override
        public double travel(double u0, double u1) {
            return radius * Math.abs(u1 - u0);       // the center stays put: only the corners move
        }

        @Override
        public double arc(double u) {
            return 0.0;
        }
    }

    /** Driving along a leg; the parameter is the distance along the path, in. */
    private static final class LegMotion implements Motion {
        private final DrivePath leg;
        private final double radius = Footprint.circumscribedRadiusIn();

        LegMotion(DrivePath leg) {
            this.leg = leg;
        }

        @Override
        public Pose2 poseAt(double u) {
            return leg.poseAt(u);
        }

        @Override
        public double travel(double u0, double u1) {
            double middle = (u0 + u1) / 2.0;
            double h0 = leg.headingAt(u0);
            double hm = leg.headingAt(middle);
            double h1 = leg.headingAt(u1);
            // the turning between the ends, counted through the middle so a swing out and back is not hidden
            double turned = Math.max(Math.abs(Angles.error(h0, h1)), Math.abs(Angles.error(h0, hm)) + Math.abs(Angles.error(hm, h1)));
            return Math.abs(u1 - u0) + radius * turned;
        }

        @Override
        public double arc(double u) {
            return u;
        }
    }
}
