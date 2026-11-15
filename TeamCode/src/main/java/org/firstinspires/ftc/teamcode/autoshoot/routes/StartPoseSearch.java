package org.firstinspires.ftc.teamcode.autoshoot.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.FieldModel;
import org.firstinspires.ftc.teamcode.autoshoot.core.Footprint;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Rect;

/**
 * Finds legal and best AUTO start poses (alliance frame; blue is the half turn of red). Rule G304 itself is in {@link StartRules}.
 * {@link #legalStarts} lists legal poses on a grid (in, deg); {@link #legalIntervals} gives them as stretches of wall for the diagrams.
 */
public final class StartPoseSearch {
    private static final double EPS = 1e-9;
    /** Times a boundary between a legal and an illegal place is cut in half; far finer than any field measurement. */
    private static final int BISECTIONS = 40;

    private StartPoseSearch() {
    }

    /** From where to where along one wall (inches: x for the audience and rear walls, y for the red and blue walls) a robot may stand. */
    public static final class Interval {
        public final Wall wall;
        public final double fromIn;
        public final double toIn;

        Interval(Wall wall, double fromIn, double toIn) {
            this.wall = wall;
            this.fromIn = fromIn;
            this.toIn = toIn;
        }

        /** Length of the stretch in inches. */
        public double lengthIn() {
            return toIn - fromIn;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%s %.2f to %.2f in", wall.plainName(), fromIn, toIn);
        }
    }

    // ---- the legal starts ----

    /** Every legal start of the alliance at the standard resolution. See {@link #legalStarts(Alliance, double, double)}. */
    public static List<Pose2> legalStarts(Alliance alliance) {
        return legalStarts(alliance, BioBuzzConstants.Auto.START_SEARCH_STEP_IN, BioBuzzConstants.Auto.START_SEARCH_HEADING_STEP_DEG);
    }

    /**
     * Every start that {@link StartRules#isLegalAndClear} accepts, on each own wall, at each heading ({@code headingStepDeg} deg apart).
     * Positions: every {@code stepIn} (in) plus both ends, pushed against the wall. A pose touching two walls is listed once.
     */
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

    /**
     * Robot pushed against {@code wall}: {@code alongIn} (in) along it, facing {@code headingRad} (rad), footprint touching the wall.
     * The pose point is not the middle: 9.77 in from the wall facing it, 8.03 in facing away, 8.81 in sideways, about 13 in at 45 deg.
     */
    public static Pose2 seatedAt(Wall wall, double alongIn, double headingRad, double fieldSize) {
        Pose2 loose = wall.runsAlongX() ? new Pose2(alongIn, 0.0, headingRad) : new Pose2(0.0, alongIn, headingRad);
        return wall.seated(loose, Footprint.of(loose).bounds(), fieldSize);
    }

    /** As {@link #seatedAt(Wall, double, double, double)} for the real field and a heading in degrees. */
    public static Pose2 seatedAt(Wall wall, double alongIn, double headingDeg) {
        return seatedAt(wall, alongIn, Math.toRadians(headingDeg), BioBuzzConstants.Field.SIZE_IN);
    }

    // ---- the legal region, as stretches of wall ----

    /**
     * Legal region for one heading as stretches of the own walls: where along each wall the robot, facing {@code headingDeg}, may stand.
     * Ends are found by cutting in half. Order: {@link Wall#own}, each wall from the small end to the large end.
     */
    public static List<Interval> legalIntervals(Alliance alliance, double headingDeg) {
        return legalIntervals(alliance, headingDeg, BioBuzzConstants.Auto.START_SEARCH_STEP_IN);
    }

    /** As {@link #legalIntervals(Alliance, double)} with positions {@code stepIn} apart. A stretch narrower than that can be missed. */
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

    /** Stretches of each own wall where a robot facing ANY grid heading may stand (merged {@link #legalIntervals(Alliance, double)}). */
    public static List<Interval> legalIntervalsAnyHeading(Alliance alliance) {
        List<Interval> all = new ArrayList<Interval>();
        for (double heading : headingGrid(BioBuzzConstants.Auto.START_SEARCH_HEADING_STEP_DEG)) {
            all.addAll(legalIntervals(alliance, Math.toDegrees(heading)));
        }
        List<Interval> merged = new ArrayList<Interval>();
        for (Wall wall : Wall.own(alliance)) {
            List<Interval> mine = new ArrayList<Interval>();
            for (Interval in : all) {
                if (in.wall == wall) {
                    mine.add(in);
                }
            }
            Collections.sort(mine, new Comparator<Interval>() {
                @Override
                public int compare(Interval a, Interval b) {
                    return Double.compare(a.fromIn, b.fromIn);
                }
            });
            Interval run = null;
            for (Interval in : mine) {
                if (run != null && in.fromIn <= run.toIn + EPS) {
                    run = new Interval(wall, run.fromIn, Math.max(run.toIn, in.toIn));
                } else {
                    if (run != null) {
                        merged.add(run);
                    }
                    run = in;
                }
            }
            if (run != null) {
                merged.add(run);
            }
        }
        return Collections.unmodifiableList(merged);
    }

    // ---- the best start for a route ----

    /** How {@link #bestStart} searches: grid, placement margin and timing. */
    public static final class Settings {
        public final double stepIn;
        public final double headingStepDeg;
        public final double marginIn;
        public final double marginDeg;
        public final TimingModel timing;
        /** Starts checked with the full validator before the search gives up ({@code Auto.START_SEARCH_MAX_VALIDATIONS} unless changed). */
        public final int maxValidations;

        private Settings(double stepIn, double headingStepDeg, double marginIn, double marginDeg, TimingModel timing, int maxValidations) {
            this.stepIn = stepIn;
            this.headingStepDeg = headingStepDeg;
            this.marginIn = marginIn;
            this.marginDeg = marginDeg;
            this.timing = timing;
            this.maxValidations = maxValidations;
        }

        /** The grid, placement margin and timing of {@link BioBuzzConstants}. */
        public static Settings standard() {
            return new Settings(BioBuzzConstants.Auto.START_SEARCH_STEP_IN, BioBuzzConstants.Auto.START_SEARCH_HEADING_STEP_DEG,
                    BioBuzzConstants.Auto.START_PLACEMENT_MARGIN_IN, BioBuzzConstants.Auto.START_PLACEMENT_MARGIN_DEG, new TimingModel(),
                    BioBuzzConstants.Auto.START_SEARCH_MAX_VALIDATIONS);
        }

        /** The same with another grid (coarser = quicker). */
        public Settings withResolution(double newStepIn, double newHeadingStepDeg) {
            return new Settings(newStepIn, newHeadingStepDeg, marginIn, marginDeg, timing, maxValidations);
        }

        /** The same with another placement margin (0 and 0 = best start if the robot could be placed exactly). */
        public Settings withMargin(double newMarginIn, double newMarginDeg) {
            return new Settings(stepIn, headingStepDeg, newMarginIn, newMarginDeg, timing, maxValidations);
        }

        /** The same, giving up after this many full validations. */
        public Settings withMaxValidations(int newMax) {
            return new Settings(stepIn, headingStepDeg, marginIn, marginDeg, timing, newMax);
        }

        /** The same for a robot with other timing and wiggle numbers. */
        public Settings withTiming(TimingModel newTiming) {
            return new Settings(stepIn, headingStepDeg, marginIn, marginDeg, newTiming, maxValidations);
        }
    }

    /** The answer of {@link #bestStart}: the best start, what it saves, and how hard the search looked. */
    public static final class Best {
        /** True if some legal start gave a route that validates and keeps the placement margin. */
        public final boolean found;
        /** The best start (null if none) and the route built from it. */
        public final Pose2 start;
        public final AutoRoute route;
        /** Time estimate of that route in s (NaN if none). */
        public final double seconds;
        /** The standard start with the fastest valid route (null if none), its route and its time in s (NaN). */
        public final Pose2 standardStart;
        public final AutoRoute standardRoute;
        public final double standardSeconds;
        /** Legal starts on the grid, how many keep the placement margin, and how many were checked with the full validator. */
        public final int legalStarts;
        public final int keepingTheMargin;
        public final int validated;
        /** Placement check of the best start (null if none). */
        public final StartRobustness.Report placement;
        /** Empty when a start was found; else the plain reason why not. */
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

        /** Seconds the best start saves over the standard start (NaN if there is no best start or no valid standard start). */
        public double secondsSaved() {
            return standardSeconds - seconds;
        }
    }

    /** {@link #bestStart(RouteTemplate, List, Settings)} with the standard settings. */
    public static Best bestStart(RouteTemplate template, List<Pose2> standardStarts) {
        return bestStart(template, standardStarts, Settings.standard());
    }

    /**
     * The legal start with the fastest route that has no ERROR and passes {@link StartRobustness} ({@code marginIn}, {@code marginDeg}).
     * Red frame. Ties go to the easier start (straight before turned). Also gives the seconds saved over the best {@code standardStarts}.
     */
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
            if (!hasError(validator, r) && (standardStart == null || sec < standardSeconds)) {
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
        final double tie = BioBuzzConstants.Auto.START_SEARCH_TIE_SEC;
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
            if (standardIsSafe && c.seconds > standardSeconds + BioBuzzConstants.Auto.START_SEARCH_TIE_SEC) {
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
                    // explain the fastest failing start once (the report is slow)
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

    /** A legal start with the time of its route, for sorting. */
    private static final class Candidate {
        final Pose2 start;
        final double seconds;

        Candidate(Pose2 start, double seconds) {
            this.start = start;
            this.seconds = seconds;
        }

        /** Radians between the heading and the nearest straight-at-a-wall heading; a straight robot is the easiest to place. */
        double misalignmentRad() {
            double quarter = Math.PI / 2.0;
            double r = Math.abs(start.heading % quarter);
            return Math.min(r, quarter - r);
        }
    }

    private static boolean hasError(RouteValidator validator, AutoRoute route) {
        return validator.firstError(route) != null;
    }

    /** The first ERROR the validator finds, as text; empty if none. */
    private static String firstError(RouteValidator validator, AutoRoute route) {
        Issue i = validator.firstError(route);
        return i == null ? "" : i.toString();
    }

    /**
     * The start on {@code wall}, facing {@code headingDeg}, nearest {@code alongIn} (in) that keeps the placement margin; null if none.
     * @throws IllegalArgumentException if the wall is not one of the alliance's own walls
     */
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
        for (double along : positions(range[0], range[1], BioBuzzConstants.Auto.START_SEARCH_STEP_IN, alliance == Alliance.BLUE, size)) {
            Pose2 p = seatedAt(wall, along, heading, size);
            if (StartRobustness.startsStayLegal(field, p, marginIn, marginDeg) && Math.abs(along - alongIn) < bestDistance) {
                bestDistance = Math.abs(along - alongIn);
                best = p;
            }
        }
        return best;
    }

    // ---- helpers ----

    /** The grid headings in radians: {@code stepDeg} apart, from -180 (exclusive) to 180 (inclusive). */
    static List<Double> headingGrid(double stepDeg) {
        double step = Math.toRadians(stepDeg);
        List<Double> out = new ArrayList<Double>();
        for (int k = 1; -Math.PI + k * step <= Math.PI + EPS; k++) {
            out.add(Math.min(Math.PI, -Math.PI + k * step));       // the last one is exactly a half turn
        }
        return out;
    }

    /** First and last position (in) on {@code wall} where the robot, facing {@code heading}, pushed against it, still fits the field. */
    private static double[] alongRange(Wall wall, double heading, double size) {
        Rect box = Footprint.of(new Pose2(0.0, 0.0, heading)).bounds();
        return wall.runsAlongX() ? new double[] {-box.minX, size - box.maxX} : new double[] {-box.minY, size - box.maxY};
    }

    /**
     * Positions between {@code lo} and {@code hi}: both ends and every multiple of {@code step}. For blue ({@code fromFarEnd}) multiples
     * count from the far end, so a blue start is exactly the half turn of a red one.
     */
    private static List<Double> positions(double lo, double hi, double step, boolean fromFarEnd, double size) {
        List<Double> out = new ArrayList<Double>();
        out.add(lo);
        if (fromFarEnd) {
            // multiples counted from the far end, strictly between the two ends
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

    /** The place between an illegal and a legal position where it changes, found by cutting the gap in half. */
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

    /** A key that is equal for equal poses, so a pose touching two walls is listed once. */
    private static String key(Pose2 p) {
        return Double.doubleToLongBits(p.x) + "/" + Double.doubleToLongBits(p.y) + "/" + Double.doubleToLongBits(p.heading);
    }
}
