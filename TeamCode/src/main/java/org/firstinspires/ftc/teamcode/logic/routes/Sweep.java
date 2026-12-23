package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Checks a rule against EVERY pose of a leg, not just samples: gaps that are not proven clear are
 * cut in half.
 */
final class Sweep {
    private static final double TINY = 1e-9;
    /** orders drive findings after turn findings */
    private static final double PHASE_SPAN = 1e6;

    private Sweep() {
    }

    /** One continuous movement, parameter {@code u}. */
    interface Motion {
        /** Drive: arc length (in); turn in place: radians turned. */
        Pose2 poseAt(double u);

        /** The most any robot point moves between {@code u0} and {@code u1} (in). */
        double travel(double u0, double u1);

        /** Distance along the path (in) for reports. */
        double arc(double u);
    }

    /** Depth (in) into what a rule forbids: above 0 = broken. */
    interface Depth {
        double at(Pose2 pose);
    }

    /** What one rule found over a leg. */
    static final class Result {
        int count;
        /** First and last broken pose (in along the leg). */
        double firstArc = Double.POSITIVE_INFINITY;
        double lastArc = Double.NEGATIVE_INFINITY;
        Pose2 firstPose;
        double worst = Double.NEGATIVE_INFINITY;
        /** A gap is still unproven after {@code SWEEP_MAX_CUTS}: the heading jumps there. */
        boolean unprovable;
        double unprovableArc;
        Pose2 unprovablePose;

        private double firstKey = Double.POSITIVE_INFINITY;

        void add(double order, double arc, Pose2 pose, double depth) {   // {@code order} sorts findings along the leg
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

    /** Sweeps a rule over one leg: the turn in place (if any), then the drive. */
    static Result run(DrivePath leg, Depth depth) {
        Result total = new Result();
        double turn = Math.abs(leg.preTurnSignedRadians());
        if (turn > 0.0) {
            // the first pose of the turn was reported by the previous step
            run(new TurnMotion(leg), turnParameters(turn), depth, false, 0, total);
        }
        run(new LegMotion(leg), leg.sampleArcLengths(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN,
                Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG)), depth, true, 1, total);
        return total;
    }

    private static List<Double> turnParameters(double totalRadians) {
        List<Double> out = new ArrayList<Double>();
        double step = Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG);
        int n = (int) Math.ceil(totalRadians / step - TINY);
        for (int i = 0; i <= n; i++) {
            out.add(Math.min(totalRadians, i * step));
        }
        return out;
    }

    /** {@code phase} 0 = turn, 1 = drive; findings go {@code into}. */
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

    /**
     * Proves no pose between {@code ua} and {@code ub} breaks the rule, or cuts the gap in half.
     */
    private static void refine(Motion motion, Depth depth, double ua, double da, double ub, double db, int phase,
                               Result into, int cuts) {
        if (into.unprovable) {
            return;
        }
        double bound = (da + db + motion.travel(ua, ub)) / 2.0;    // no pose between can be deeper than this
        double known = Math.max(Math.max(da, db), 0.0);
        if (bound <= known + AutoPlanning.Checker.SWEEP_RESOLUTION_IN) {
            return;
        }
        double um = (ua + ub) / 2.0;
        if (cuts >= AutoPlanning.Checker.SWEEP_MAX_CUTS) {
            // a gap that stays unproven means the heading jumps inside it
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
            return radius * Math.abs(u1 - u0);       // only the corners move
        }

        @Override
        public double arc(double u) {
            return 0.0;
        }
    }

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
            // counted through the middle so a swing out and back is not hidden
            double turned = Math.max(Math.abs(Angles.error(h0, h1)), Math.abs(Angles.error(h0, hm)) + Math.abs(Angles.error(hm, h1)));
            return Math.abs(u1 - u0) + radius * turned;
        }

        @Override
        public double arc(double u) {
            return u;
        }
    }
}
