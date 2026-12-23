package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/** Finds legal and best AUTO start poses (RED; blue is the half turn). */
public final class StartPoseSearch {
    private static final double EPS = 1e-9;
    private static final int BISECTIONS = 40;

    private StartPoseSearch() {
    }

    /** A stretch along one wall (in: x for the audience and rear walls, y for the others). */
    public static final class Interval {
        public final Wall wall;
        public final double fromIn;
        public final double toIn;

        Interval(Wall wall, double fromIn, double toIn) {
            this.wall = wall;
            this.fromIn = fromIn;
            this.toIn = toIn;
        }

        public double lengthIn() {
            return toIn - fromIn;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%s %.2f to %.2f in", wall.plainName(), fromIn, toIn);
        }
    }

    // ---- the legal starts ----

    public static List<Pose2> legalStarts(Alliance alliance) {
        return legalStarts(alliance, AutoPlanning.Checker.START_SEARCH_STEP_IN, AutoPlanning.Checker.START_SEARCH_HEADING_STEP_DEG);
    }

    /** Every legal and clear start on the own walls, at each grid heading. */
    public static List<Pose2> legalStarts(Alliance alliance, double stepIn, double headingStepDeg) {
        if (!(stepIn > 0.0) || !(headingStepDeg > 0.0)) {
            throw new IllegalArgumentException("the steps must be positive: " + stepIn + " in, " + headingStepDeg + " degrees");
        }
        FieldModel model = new FieldModel();
        AllianceField field = new AllianceField(model, alliance);
        double size = model.size();
        List<Pose2> out = new ArrayList<Pose2>();
        Set<String> seen = new HashSet<String>();
        for (double heading : headingGrid(headingStepDeg)) {
            for (Wall wall : Wall.own(alliance)) {
                double[] range = alongRange(wall, heading, size);
                for (double along : positions(range[0], range[1], stepIn, alliance == Alliance.BLUE, size)) {
                    Pose2 p = seatedAt(wall, along, heading, size);
                    if (StartRules.isLegalAndClear(field, p) && seen.add(key(p))) {
                        out.add(p);
                    }
                }
            }
        }
        return out;
    }

    /** Robot pushed against {@code wall}, {@code alongIn} (in) along it, facing {@code headingRad}. */
    public static Pose2 seatedAt(Wall wall, double alongIn, double headingRad, double fieldSize) {
        Pose2 loose = wall.runsAlongX() ? new Pose2(alongIn, 0.0, headingRad) : new Pose2(0.0, alongIn, headingRad);
        return wall.seated(loose, Footprint.of(loose).bounds(), fieldSize);
    }

    public static Pose2 seatedAt(Wall wall, double alongIn, double headingDeg) {
        return seatedAt(wall, alongIn, Math.toRadians(headingDeg), FieldGeometry.SIZE_IN);
    }

    // ---- the legal region, as stretches of wall ----

    /** Where along each own wall a robot with this heading may stand. */
    public static List<Interval> legalIntervals(Alliance alliance, double headingDeg) {
        return legalIntervals(alliance, headingDeg, AutoPlanning.Checker.START_SEARCH_STEP_IN);
    }

    public static List<Interval> legalIntervals(Alliance alliance, double headingDeg, double stepIn) {
        if (!(stepIn > 0.0)) {
            throw new IllegalArgumentException("the step must be positive: " + stepIn + " in");
        }
        FieldModel model = new FieldModel();
        AllianceField field = new AllianceField(model, alliance);
        double size = model.size();
        double heading = Math.toRadians(headingDeg);
        List<Interval> out = new ArrayList<Interval>();
        for (Wall wall : Wall.own(alliance)) {
            double[] range = alongRange(wall, heading, size);
            List<Double> at = positions(range[0], range[1], stepIn, alliance == Alliance.BLUE, size);
            boolean[] legal = new boolean[at.size()];
            for (int i = 0; i < legal.length; i++) {
                legal[i] = StartRules.isLegalAndClear(field, seatedAt(wall, at.get(i), heading, size));
            }
            int i = 0;
            while (i < legal.length) {
                if (!legal[i]) {
                    i++;
                    continue;
                }
                int j = i;
                while (j + 1 < legal.length && legal[j + 1]) {
                    j++;
                }
                double from = i == 0 ? at.get(0) : boundary(field, wall, heading, size, at.get(i - 1), at.get(i));
                double to = j == legal.length - 1 ? at.get(j) : boundary(field, wall, heading, size, at.get(j + 1), at.get(j));
                out.add(new Interval(wall, from, to));
                i = j + 1;
            }
        }
        return Collections.unmodifiableList(out);
    }

    // ---- the best start for a route ----

    /** How bestStart searches: grid, placement margin and timing. */
    public static final class Settings {
        public final double stepIn;
        public final double headingStepDeg;
        public final double marginIn;
        public final double marginDeg;
        public final TimingModel timing;
        public final int maxValidations;

        private Settings(double stepIn, double headingStepDeg, double marginIn, double marginDeg, TimingModel timing, int maxValidations) {
            this.stepIn = stepIn;
            this.headingStepDeg = headingStepDeg;
            this.marginIn = marginIn;
            this.marginDeg = marginDeg;
            this.timing = timing;
            this.maxValidations = maxValidations;
        }

        public static Settings standard() {
            return new Settings(AutoPlanning.Checker.START_SEARCH_STEP_IN, AutoPlanning.Checker.START_SEARCH_HEADING_STEP_DEG,
                    AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN, AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG, new TimingModel(),
                    AutoPlanning.Checker.START_SEARCH_MAX_VALIDATIONS);
        }

        public Settings withResolution(double newStepIn, double newHeadingStepDeg) {
            return new Settings(newStepIn, newHeadingStepDeg, marginIn, marginDeg, timing, maxValidations);
        }

        public Settings withMargin(double newMarginIn, double newMarginDeg) {
            return new Settings(stepIn, headingStepDeg, newMarginIn, newMarginDeg, timing, maxValidations);
        }

        public Settings withMaxValidations(int newMax) {
            return new Settings(stepIn, headingStepDeg, marginIn, marginDeg, timing, newMax);
        }

        public Settings withTiming(TimingModel newTiming) {
            return new Settings(stepIn, headingStepDeg, marginIn, marginDeg, newTiming, maxValidations);
        }
    }

    /** The answer of bestStart. */
    public static final class Best {
        public final boolean found;
        public final Pose2 start;
        public final AutoRoute route;
        /** Time estimate (s), NaN if none. */
        public final double seconds;
        /** The fastest valid standard start. */
        public final Pose2 standardStart;
        public final AutoRoute standardRoute;
        public final double standardSeconds;
        /** Starts on the grid, those that keep the margin, and those fully validated. */
        public final int legalStarts;
        public final int keepingTheMargin;
        public final int validated;
        public final StartRobustness.Report placement;
        /** Why nothing was found; empty otherwise. */
        public final String reason;

        Best(boolean found, Pose2 start, AutoRoute route, double seconds, Pose2 standardStart, AutoRoute standardRoute, double standardSeconds, int legalStarts,
             int keepingTheMargin, int validated, StartRobustness.Report placement, String reason) {
            this.found = found;
            this.start = start;
            this.route = route;
            this.seconds = seconds;
            this.standardStart = standardStart;
            this.standardRoute = standardRoute;
            this.standardSeconds = standardSeconds;
            this.legalStarts = legalStarts;
            this.keepingTheMargin = keepingTheMargin;
            this.validated = validated;
            this.placement = placement;
            this.reason = reason;
        }

        public double secondsSaved() {
            return standardSeconds - seconds;
        }
    }

    public static Best bestStart(RouteTemplate template, List<Pose2> standardStarts) {
        return bestStart(template, standardStarts, Settings.standard());
    }

    /** The fastest legal start whose route has no ERROR and keeps the placement margin. */
    public static Best bestStart(RouteTemplate template, List<Pose2> standardStarts, Settings settings) {
        FieldModel model = new FieldModel();
        AllianceField field = new AllianceField(model, Alliance.RED);
        RouteValidator validator = new RouteValidator(model, settings.timing);

        // the fastest valid start among the standard ones
        Pose2 standardStart = null;
        AutoRoute standardRoute = null;
        double standardSeconds = Double.NaN;
        for (Pose2 p : standardStarts) {
            AutoRoute r = template.build(p);
            double sec = RouteAnalysis.of(r, model, settings.timing).totalSeconds();
            if (validator.firstError(r) == null && (standardStart == null || sec < standardSeconds)) {
                standardStart = p;
                standardRoute = r;
                standardSeconds = sec;
            }
        }

        // legal starts that keep the margin, with the route time
        List<Pose2> legal = legalStarts(Alliance.RED, settings.stepIn, settings.headingStepDeg);
        List<Candidate> candidates = new ArrayList<Candidate>();
        for (Pose2 p : legal) {
            if (StartRobustness.startsStayLegal(field, p, settings.marginIn, settings.marginDeg)) {
                candidates.add(new Candidate(p, RouteAnalysis.of(template.build(p), model, settings.timing).totalSeconds()));
            }
        }
        final double tie = AutoPlanning.Checker.START_SEARCH_TIE_SEC;
        Collections.sort(candidates, new Comparator<Candidate>() {
            @Override
            public int compare(Candidate a, Candidate b) {
                int byTime = tie > 0.0 ? Long.compare(Math.round(a.seconds / tie), Math.round(b.seconds / tie)) : Double.compare(a.seconds, b.seconds);
                if (byTime != 0) {
                    return byTime;
                }
                int byAlignment = Double.compare(a.misalignmentRad(), b.misalignmentRad());
                if (byAlignment != 0) {
                    return byAlignment;
                }
                int byX = Double.compare(a.start.x, b.start.x);
                if (byX != 0) {
                    return byX;
                }
                int byY = Double.compare(a.start.y, b.start.y);
                return byY != 0 ? byY : Double.compare(a.start.heading, b.start.heading);
            }
        });

        // a slower start saves nothing over a safe standard start
        StartRobustness.Report standardPlacement = null;
        if (standardStart != null) {
            standardPlacement = StartRobustness.check(template, standardStart, Alliance.RED, settings.timing, settings.marginIn, settings.marginDeg);
        }
        boolean standardIsSafe = standardPlacement != null && standardPlacement.placementSafe();

        // fastest first, until one is valid and keeps its margin
        int validated = 0;
        String firstProblem = "";
        for (Candidate c : candidates) {
            if (validated >= settings.maxValidations) {
                break;
            }
            if (standardIsSafe && c.seconds > standardSeconds + tie) {
                // the standard start is the best there is
                return new Best(true, standardStart, standardRoute, standardSeconds, standardStart, standardRoute, standardSeconds, legal.size(), candidates.size(),
                        validated, standardPlacement, "");
            }
            validated++;
            AutoRoute route = template.build(c.start);
            String error = firstError(validator, route);
            if (!error.isEmpty()) {
                firstProblem = firstProblem.isEmpty() ? "the start " + c.start + " gives " + error : firstProblem;
                continue;
            }
            if (!StartRobustness.passes(template, c.start, Alliance.RED, settings.timing, settings.marginIn, settings.marginDeg)) {
                if (firstProblem.isEmpty()) {
                    // explain only the fastest failing start (the report is slow)
                    StartRobustness.Report why = StartRobustness.check(template, c.start, Alliance.RED, settings.timing, settings.marginIn, settings.marginDeg);
                    firstProblem = "the start " + c.start + " fails when placed " + settings.marginIn + " in or " + settings.marginDeg + " degrees off: " + why.newErrors();
                }
                continue;
            }
            StartRobustness.Report placement = StartRobustness.check(template, c.start, Alliance.RED, settings.timing, settings.marginIn, settings.marginDeg);
            return new Best(true, c.start, route, c.seconds, standardStart, standardRoute, standardSeconds, legal.size(), candidates.size(), validated, placement, "");
        }
        String reason = legal.isEmpty() ? "no legal start on the grid"
                : candidates.isEmpty() ? "none of the " + legal.size() + " legal starts keeps the placement margin of " + settings.marginIn + " in and " + settings.marginDeg
                        + " degrees (the gap between the FLOWERS, the LOADING ZONE and the center line is too narrow for it)"
                : "none of the " + validated + " fastest starts gives a route the validator accepts with the margin; the first: " + firstProblem;
        return new Best(false, null, null, Double.NaN, standardStart, standardRoute, standardSeconds, legal.size(), candidates.size(), validated, null, reason);
    }

    private static final class Candidate {
        final Pose2 start;
        final double seconds;

        Candidate(Pose2 start, double seconds) {
            this.start = start;
            this.seconds = seconds;
        }

        /** Radians off the nearest straight-at-a-wall heading. */
        double misalignmentRad() {
            double quarter = Math.PI / 2.0;
            double r = Math.abs(start.heading % quarter);
            return Math.min(r, quarter - r);
        }
    }

    /** The first ERROR as text, empty if none. */
    private static String firstError(RouteValidator validator, AutoRoute route) {
        Issue i = validator.firstError(route);
        return i == null ? "" : i.toString();
    }

    /** The start on this wall and heading nearest {@code alongIn} (in) that keeps the margin, or null. */
    public static Pose2 nearestSafeStart(Alliance alliance, Wall wall, double headingDeg, double alongIn, double marginIn, double marginDeg) {
        if (!Wall.own(alliance).contains(wall)) {
            throw new IllegalArgumentException("the " + wall.plainName() + " is not a wall of the " + alliance + " half, no start can touch it");
        }
        FieldModel model = new FieldModel();
        AllianceField field = new AllianceField(model, alliance);
        double size = model.size();
        double heading = Math.toRadians(headingDeg);
        double[] range = alongRange(wall, heading, size);
        Pose2 best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (double along : positions(range[0], range[1], AutoPlanning.Checker.START_SEARCH_STEP_IN, alliance == Alliance.BLUE, size)) {
            Pose2 p = seatedAt(wall, along, heading, size);
            if (StartRobustness.startsStayLegal(field, p, marginIn, marginDeg) && Math.abs(along - alongIn) < bestDistance) {
                bestDistance = Math.abs(along - alongIn);
                best = p;
            }
        }
        return best;
    }

    // ---- helpers ----

    /** Headings (rad), {@code stepDeg} apart, in (-180, 180]. */
    private static List<Double> headingGrid(double stepDeg) {
        double step = Math.toRadians(stepDeg);
        List<Double> out = new ArrayList<Double>();
        for (int k = 1; -Math.PI + k * step <= Math.PI + EPS; k++) {
            out.add(Math.min(Math.PI, -Math.PI + k * step));    // the last one is exactly a half turn
        }
        return out;
    }

    /** First and last position (in) on the wall for a robot with this heading. */
    private static double[] alongRange(Wall wall, double heading, double size) {
        Rect box = Footprint.of(new Pose2(0.0, 0.0, heading)).bounds();
        return wall.runsAlongX() ? new double[] {-box.minX, size - box.maxX} : new double[] {-box.minY, size - box.maxY};
    }

    /** Both ends and every multiple of {@code step} between. */
    private static List<Double> positions(double lo, double hi, double step, boolean fromFarEnd, double size) {
        List<Double> out = new ArrayList<Double>();
        out.add(lo);
        if (fromFarEnd) {
            // multiples counted from the far end
            for (long k = (long) Math.floor((size - hi) / step) + 1; size - k * step > lo + EPS; k++) {
                out.add(size - k * step);
            }
        } else {
            for (long k = (long) Math.floor(lo / step) + 1; k * step < hi - EPS; k++) {
                if (k * step > lo + EPS) {
                    out.add(k * step);
                }
            }
        }
        if (hi > lo + EPS) {
            out.add(hi);
        }
        Collections.sort(out);
        return out;
    }

    /** Where legal turns illegal between two positions (bisection). */
    private static double boundary(AllianceField field, Wall wall, double heading, double size, double illegal, double legal) {
        double bad = illegal;
        double good = legal;
        for (int i = 0; i < BISECTIONS; i++) {
            double mid = (bad + good) / 2.0;
            if (StartRules.isLegalAndClear(field, seatedAt(wall, mid, heading, size))) {
                good = mid;
            } else {
                bad = mid;
            }
        }
        return good;
    }

    /** Equal for equal poses, so a pose touching two walls is listed once. */
    private static String key(Pose2 p) {
        return Double.doubleToLongBits(p.x) + "/" + Double.doubleToLongBits(p.y) + "/" + Double.doubleToLongBits(p.heading);
    }
}
