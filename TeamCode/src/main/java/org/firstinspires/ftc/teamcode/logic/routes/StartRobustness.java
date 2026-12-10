package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Placement check for a start set down by hand, a little off: moves it by the placement margin (in, deg) every way and validates each.
 * An ERROR means the margin is too small. A wall start is pushed back against the wall (G304.C): only the slide along it and the turn stay.
 */
public final class StartRobustness {
    private StartRobustness() {
    }

    /** One way the robot may be set down away from the start. */
    public static final class Move {
        /** Hand move in x and y before the wall stopped it, in. */
        public final double dxIn;
        public final double dyIn;
        /** Hand turn, deg (counter-clockwise positive). */
        public final double dHeadingDeg;
        /** Where the robot ends up, pushed back against the wall. */
        public final Pose2 start;

        Move(double dxIn, double dyIn, double dHeadingDeg, Pose2 start) {
            this.dxIn = dxIn;
            this.dyIn = dyIn;
            this.dHeadingDeg = dHeadingDeg;
            this.start = start;
        }

        public String describe() {
            return String.format(Locale.ROOT, "x %+.1f in, y %+.1f in, heading %+.1f deg", dxIn, dyIn, dHeadingDeg);
        }
    }

    /** Validator result for one placement. */
    public static final class Case {
        public final Move move;
        /** ERRORs for this start (empty = fine). */
        public final List<Issue> errors;
        /** Time estimate, s. */
        public final double seconds;

        Case(Move move, List<Issue> errors, double seconds) {
            this.move = move;
            this.errors = Collections.unmodifiableList(errors);
            this.seconds = seconds;
        }

        public boolean failed() {
            return !errors.isEmpty();
        }
    }

    /** Result for one start. */
    public static final class Report {
        public final Pose2 start;
        /** ERRORs of the unmoved start. */
        public final List<Issue> nominalErrors;
        public final double nominalSeconds;
        /** One case per different end pose (the start itself is not included). */
        public final List<Case> cases;

        Report(Pose2 start, List<Issue> nominalErrors, double nominalSeconds, List<Case> cases) {
            this.start = start;
            this.nominalErrors = Collections.unmodifiableList(nominalErrors);
            this.nominalSeconds = nominalSeconds;
            this.cases = Collections.unmodifiableList(cases);
        }

        public List<Case> failedCases() {
            List<Case> out = new ArrayList<Case>();
            for (Case c : cases) {
                if (c.failed()) {
                    out.add(c);
                }
            }
            return out;
        }

        /** True if the start and every placement are free of ERRORs. */
        public boolean placementSafe() {
            return nominalErrors.isEmpty() && failedCases().isEmpty();
        }

        /** ERRORs that appear only after moving the robot: the margin is too small. */
        public List<Issue> newErrors() {
            Set<String> known = new HashSet<String>();
            for (Issue i : nominalErrors) {
                known.add(errorKey(i));
            }
            List<Issue> out = new ArrayList<Issue>();
            Set<String> seen = new HashSet<String>();
            for (Case c : cases) {
                for (Issue i : c.errors) {
                    String k = errorKey(i);
                    if (!known.contains(k) && seen.add(k)) {
                        out.add(i);
                    }
                }
            }
            return out;
        }

        public double minSeconds() {
            double m = nominalSeconds;
            for (Case c : cases) {
                m = Math.min(m, c.seconds);
            }
            return m;
        }

        public double maxSeconds() {
            double m = nominalSeconds;
            for (Case c : cases) {
                m = Math.max(m, c.seconds);
            }
            return m;
        }

        /** Difference between the best and the worst time estimate, s. */
        public double spreadSeconds() {
            return maxSeconds() - minSeconds();
        }

        /** One line: placements tried, failed, and the time spread. */
        public String summary() {
            return String.format(Locale.ROOT, "%d placements tried, %d with an ERROR (%d new), time %.1f to %.1f s (spread %.2f s)",
                    cases.size(), failedCases().size(), newErrors().size(), minSeconds(), maxSeconds(), spreadSeconds());
        }
    }

    /** Every pose when the robot is set down off by {@code marginIn} (in) and {@code marginDeg} (deg), pushed back against its walls. */
    public static List<Move> moves(AllianceField field, Pose2 start, double marginIn, double marginDeg) {
        double size = field.fieldRect().maxX;
        Rect home = Footprint.of(start).bounds();
        List<Wall> touched = new ArrayList<Wall>();
        for (Wall wall : Wall.values()) {
            if (wall.gapIn(home, size) <= AutoPlanning.Checker.START_WALL_CONTACT_TOLERANCE_IN) {
                touched.add(wall);
            }
        }
        List<Move> out = new ArrayList<Move>();
        Set<String> seen = new HashSet<String>();
        seen.add(key(start));
        for (int ix = -1; ix <= 1; ix++) {
            for (int iy = -1; iy <= 1; iy++) {
                for (int ih = -1; ih <= 1; ih++) {
                    if (ix == 0 && iy == 0 && ih == 0) {
                        continue;
                    }
                    Pose2 moved = new Pose2(start.x + ix * marginIn, start.y + iy * marginIn, start.heading + Math.toRadians(ih * marginDeg));
                    for (Wall wall : touched) {
                        moved = wall.seated(moved, Footprint.of(moved).bounds(), size);
                    }
                    if (seen.add(key(moved))) {
                        out.add(new Move(ix * marginIn, iy * marginIn, ih * marginDeg, moved));
                    }
                }
            }
        }
        return Collections.unmodifiableList(out);
    }

    /** {@link #moves} with the default placement margins. */
    public static List<Move> moves(AllianceField field, Pose2 start) {
        return moves(field, start, AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN, AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG);
    }

    /** Quick check without a route: the start and every {@link #moves} pose are legal and clear ({@link StartRules}). */
    public static boolean startsStayLegal(AllianceField field, Pose2 start, double marginIn, double marginDeg) {
        if (!StartRules.isLegalAndClear(field, start)) {
            return false;
        }
        for (Move m : moves(field, start, marginIn, marginDeg)) {
            if (!StartRules.isLegalAndClear(field, m.start)) {
                return false;
            }
        }
        return true;
    }

    /** Checks a finished route with the default margin and timing. */
    public static Report check(AutoRoute route) {
        return check(route, new TimingModel());
    }

    /** As {@link #check(AutoRoute)} with other timing numbers. */
    public static Report check(AutoRoute route, TimingModel timing) {
        return check(RouteTemplate.keeping(route), route.startPose(), route.alliance(), timing, AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN,
                AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG);
    }

    /** Builds and validates the template at the start and at every placement off it; collects ERRORs and times. */
    public static Report check(RouteTemplate template, Pose2 start, Alliance alliance, TimingModel timing, double marginIn, double marginDeg) {
        FieldModel model = new FieldModel();
        RouteValidator validator = new RouteValidator(model, timing);
        AllianceField field = new AllianceField(model, alliance);
        AutoRoute home = template.build(start);
        List<Case> cases = new ArrayList<Case>();
        for (Move move : moves(field, start, marginIn, marginDeg)) {
            AutoRoute route = template.build(move.start);
            cases.add(new Case(move, errorsOf(validator, route), RouteAnalysis.of(route, model, timing).totalSeconds()));
        }
        return new Report(start, errorsOf(validator, home), RouteAnalysis.of(home, model, timing).totalSeconds(), cases);
    }

    /** Fast yes or no: valid from every placement? Stops at the first ERROR; use {@link #check} for the report. */
    public static boolean passes(RouteTemplate template, Pose2 start, Alliance alliance, TimingModel timing, double marginIn, double marginDeg) {
        FieldModel model = new FieldModel();
        RouteValidator validator = new RouteValidator(model, timing);
        if (validator.firstError(template.build(start)) != null) {
            return false;
        }
        for (Move move : moves(new AllianceField(model, alliance), start, marginIn, marginDeg)) {
            if (validator.firstError(template.build(move.start)) != null) {
                return false;
            }
        }
        return true;
    }

    private static List<Issue> errorsOf(RouteValidator validator, AutoRoute route) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : validator.validate(route)) {
            if (i.isError()) {
                out.add(i);
            }
        }
        return out;
    }

    /** Same rule at the same step = the same ERROR. */
    private static String errorKey(Issue i) {
        return i.rule + "/" + i.stepIndex;
    }

    /** Equal for poses that match to 1e-6 (heading as cos and sin, so -180 and 180 deg match). */
    private static String key(Pose2 p) {
        return String.format(Locale.ROOT, "%.6f/%.6f/%.6f/%.6f", p.x, p.y, Math.cos(p.heading), Math.sin(p.heading));
    }
}
