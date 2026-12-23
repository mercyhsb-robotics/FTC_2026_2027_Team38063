package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Checks a route against the field and the AUTO rules (TU12) and reports each finding as an {@link
 * Issue}. Never throws.
 */
public final class RouteValidator {
    private static final double EPS = 1e-9;

    private final FieldModel model;
    private final TimingModel timing;

    public RouteValidator() {
        this(new FieldModel(), new TimingModel());
    }

    public RouteValidator(FieldModel model, TimingModel timing) {
        this.model = model;
        this.timing = timing;
    }

    public List<Issue> validate(AutoRoute route) {
        RouteAnalysis a = RouteAnalysis.of(route, model, timing);
        List<Issue> out = new ArrayList<Issue>();
        checkStart(a, out);
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (!info.skipped) {      // a "no tip seen" step is checked with its branch
                checkStep(a, info, out);
            }
        }
        TipRules.check(a, out);
        checkTime(a, out);
        checkEnd(a, out);
        checkLateBranch(a, out);
        checkGiveUpBranch(a, out);
        Collections.sort(out, new Comparator<Issue>() {
            @Override
            public int compare(Issue x, Issue y) {
                int ix = x.stepIndex < 0 ? Integer.MAX_VALUE : x.stepIndex;
                int iy = y.stepIndex < 0 ? Integer.MAX_VALUE : y.stepIndex;
                if (ix != iy) {
                    return ix < iy ? -1 : 1;
                }
                return x.severity.compareTo(y.severity);
            }
        });
        return Collections.unmodifiableList(out);
    }

    /** The first ERROR of the route, or null; much quicker than {@link #validate}. */
    public Issue firstError(AutoRoute route) {
        RouteAnalysis a = RouteAnalysis.of(route, model, timing);
        List<Issue> out = new ArrayList<Issue>();
        checkStart(a, out);
        checkTime(a, out);
        checkEnd(a, out);
        Issue found = firstErrorOf(out);
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (found != null) {
                return found;
            }
            if (!info.skipped) {
                checkStep(a, info, out);
            }
            found = firstErrorOf(out);
        }
        if (found != null) {
            return found;
        }
        TipRules.check(a, out);
        checkLateBranch(a, out);
        checkGiveUpBranch(a, out);
        return firstErrorOf(out);
    }

    private void checkStep(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        LegRules.check(a, info, out);
        checkPollen(a, info, out);
        checkShoot(a, info, out);
        checkPark(a, info, out);
        checkUnplannedMove(info, out);
    }

    private static Issue firstErrorOf(List<Issue> issues) {
        for (Issue i : issues) {
            if (i.isError()) {
                return i;
            }
        }
        return null;
    }

    public static List<Issue> check(AutoRoute route) {
        return new RouteValidator().validate(route);
    }

    public static boolean isRunnable(List<Issue> issues) {
        return firstErrorOf(issues) == null;
    }

    // ---- 1. START (G304) ----

    private void checkStart(RouteAnalysis a, List<Issue> out) {
        boolean overTheLine = false;
        for (StartRules.Finding finding : StartRules.check(a.field(), a.route().startPose())) {
            out.add(finding.error ? error(0, Rule.START_G304, finding.message) : warn(0, Rule.START_G304, finding.message));
            overTheLine |= finding.part == StartRules.Part.OWN_SIDE;
        }
        // G304.A: touching the line from our side is legal at the start; inside the margin the
        // first move must leave it.
        Pose2 start = a.route().startPose();
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        double past = a.field().bodyPastCenterLine(Footprint.of(start));
        if (!overTheLine && past > EPS) {
            out.add(error(0, Rule.SIDE_G402, "START: the robot outline reaches " + in(past) + " past the center line into the opponent half at "
                    + pose(start) + "; set the edge ON the line, never over it. Going into the other side in AUTO is a MAJOR FOUL"));
        } else if (LegRules.startInsideLineMargin(a)) {
            double gap = -a.field().bodyPastCenterLine(Footprint.of(start));
            out.add(warn(0, Rule.SIDE_G402, "START: the robot outline is only " + in(Math.max(0.0, gap)) + " from the center line at "
                    + pose(start) + ", inside the " + in(margin) + " margin (AutoPlanning.Checker.SIDE_LINE_MARGIN_IN). Legal at the start "
                    + "(G304.A: touching the line from our side is on our side): set the edge ON the line, never over it. The first move "
                    + "must take the robot " + in(margin) + " or more off the line; over the line in AUTO is a MAJOR FOUL"));
        }
    }

    // ---- 4. POLLEN (G407, G402). A FLOWER collect takes all of a FLOWER, so the robot must come
    // EMPTY. ----

    private void checkPollen(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (info.step instanceof Step.Intake) {
            Step.Intake intake = (Step.Intake) info.step;
            if (info.pollenAfter > GameRules.POLLEN_CAPACITY) {
                out.add(error(info.index, Rule.CAPACITY_G407, describe(info) + ": the robot would hold " + info.pollenAfter
                        + " POLLEN (" + info.pollenBefore + " + " + intake.expectedCount() + "); at most "
                        + GameRules.POLLEN_CAPACITY + " may be controlled at once"));
            }
            if (intake.source() == IntakeSource.FLOWER && info.pollenBefore > 0 && !info.skipped) {
                out.add(error(info.index, Rule.CAPACITY_G407, flowerNotEmptyMessage(describe(info), info.pollenBefore)));
            }
            if (intake.source() == IntakeSource.FLOOR) {
                boolean shotBefore = false;
                for (int i = 0; i < info.index; i++) {
                    shotBefore |= a.step(i).step instanceof Step.Shoot;
                }
                if (!shotBefore) {
                    out.add(warn(info.index, Rule.SOURCE, describe(info) + ": no POLLEN lies on the floor at match start"
                            + " (all 40 are in FLOWERS, GARDENS or robots); a floor intake only finds POLLEN that earlier"
                            + " shots missed or a HIVE tip spilled"));
                }
            } else if (info.sourceName == null) {
                out.add(warn(info.index, Rule.SOURCE, describe(info) + ": the target point " + intake.target() + " is not within "
                        + in(AutoPlanning.Checker.INTAKE_TARGET_MATCH_RADIUS_IN) + " of any "
                        + (intake.source() == IntakeSource.FLOWER ? "FLOWER; there is nothing to collect" : "GARDEN; there is nothing to take")));
            }
            if (info.sourceOffLimits) {
                out.add(error(info.index, Rule.SOURCE, describe(info) + ": takes POLLEN from " + info.sourceName
                        + ", which lies on the opposing side; controlling elements there in AUTO is a MAJOR FOUL (G402)"));
            } else if (info.sourceName != null && info.sourceRemainingBefore >= 0
                    && info.sourceRemainingBefore < intake.expectedCount()) {
                out.add(warn(info.index, Rule.SOURCE, describe(info) + (intake.source() == IntakeSource.FLOWER ? ": expects to collect " : ": expects +")
                        + intake.expectedCount() + " from "
                        + info.sourceName + " but only " + info.sourceRemainingBefore + " POLLEN are left there"));
            }
        } else if (info.step instanceof Step.Shoot) {
            Step.Shoot sh = (Step.Shoot) info.step;
            if (info.pollenBefore <= 0) {
                out.add(error(info.index, Rule.CAPACITY_G407, describe(info) + ": fires " + sh.count()
                        + " POLLEN but the robot holds none"));
            } else if (sh.count() > info.pollenBefore) {
                out.add(error(info.index, Rule.CAPACITY_G407, describe(info) + ": fires " + sh.count()
                        + " POLLEN but the robot holds only " + info.pollenBefore));
            }
        }
    }

    static String flowerNotEmptyMessage(String what, int held) {
        return what + ": collects a FLOWER while the robot still holds " + held + " POLLEN. A FLOWER holds " + GameRules.FLOWER_POLLEN
                + " and the shovel takes them all at once, so the robot could control more than " + GameRules.POLLEN_CAPACITY
                + " (G407). Come empty: shoot first (the runner skips a collect while the robot holds POLLEN)";
    }

    // ---- 5. time ----

    private void checkTime(RouteAnalysis a, List<Issue> out) {
        double total = a.totalSeconds();
        double limit = GameRules.AUTO_DURATION_SEC;
        double margin = AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
        // the FLOWER collects after the last volley run SHORT when late, so the park still fits
        double shortSaving = 0.0;
        for (int i = a.steps().size() - 1; i >= 0 && !(a.step(i).step instanceof Step.Shoot); i--) {
            if (a.step(i).collect != null) {
                shortSaving += a.timing().collectShortSavingSec(a.step(i).collect);
            }
        }
        if (total > limit && total - shortSaving <= limit) {
            out.add(warn(-1, Rule.TIME_G401, "the estimated time " + sec(total) + " is longer than the " + sec(limit)
                    + " AUTO period, but the last FLOWER collect runs SHORT when late (" + sec(total - shortSaving) + "), so the robot still parks"));
        } else if (total > limit) {
            out.add(error(-1, Rule.TIME_G401, "the estimated time " + sec(total) + " is longer than the " + sec(limit)
                    + " AUTO period (manual 10.4); the robot would be stopped mid-route"));
        } else if (total > limit - margin) {
            out.add(warn(-1, Rule.TIME_G401, "the estimated time " + sec(total) + " is inside the " + sec(margin)
                    + " safety margin before the " + sec(limit) + " limit; the timing numbers are placeholders"));
        }
    }

    // ---- 5b and 5c. the late branch and the no-tip branch ----

    private void checkLateBranch(RouteAnalysis a, List<Issue> out) {
        RouteAnalysis late = a.latePlan();
        if (late == null) {
            return;
        }
        List<Issue> found = new ArrayList<Issue>();
        checkBranchSteps(a, late, found);
        checkEnd(late, found);
        warnLostPoints(a, late, "the late branch", "a late tip", found);
        String switchText = sec(a.lateAfterSec(a.lateBranchWait()));
        for (Issue i : found) {
            boolean same = false;
            for (Issue o : out) {
                same |= o.stepIndex == i.stepIndex && o.message.equals(i.message);
            }
            if (!same) {
                out.add(new Issue(i.severity, i.stepIndex, i.rule, "LATE BRANCH (tip seen after " + switchText + "): " + i.message));
            }
        }
    }

    private void checkGiveUpBranch(RouteAnalysis a, List<Issue> out) {
        RouteAnalysis g = a.route().hasGiveUpOnlySteps() ? a.giveUpPlan() : null;
        if (g == null) {
            return;
        }
        List<Issue> found = new ArrayList<Issue>();
        checkBranchSteps(a, g, found);
        TipRules.checkBranch(g, found);
        checkEnd(g, found);
        warnLostPoints(a, g, "the no-tip branch", "no tip", found);
        String giveUpText = "";
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip && giveUpText.isEmpty()) {
                giveUpText = sec(a.effectiveGiveUpSec(info));
            }
        }
        for (Issue i : found) {
            boolean same = false;
            for (Issue o : out) {
                same |= o.stepIndex == i.stepIndex && o.message.endsWith(i.message);
            }
            if (!same) {
                out.add(new Issue(i.severity, i.stepIndex, i.rule, "NO TIP BRANCH (no tip seen by " + giveUpText + "): " + i.message));
            }
        }
    }

    /** Checks the branch steps the full plan did not: moved legs and "no tip seen" steps. */
    private void checkBranchSteps(RouteAnalysis a, RouteAnalysis branch, List<Issue> found) {
        for (RouteAnalysis.StepInfo info : branch.steps()) {
            RouteAnalysis.StepInfo full = a.step(info.index);
            boolean moved = info.from.distanceTo(full.from) > 1e-6 || Math.abs(info.from.heading - full.from.heading) > 1e-6;
            if (!info.skipped && (moved || a.route().giveUpOnly(info.index))) {
                checkStep(branch, info, found);
            }
        }
    }

    private static void warnLostPoints(RouteAnalysis a, RouteAnalysis branch, String name, String cause, List<Issue> found) {
        if ((a.park() && !branch.park()) || (a.leave() && !branch.leave())) {
            found.add(warn(branch.steps().size() - 1, Rule.END_POSE, name + " ends at " + pose(branch.endPose()) + " without the "
                    + (a.park() && !branch.park() ? "PARK" : "LEAVE") + " the full plan earns: " + cause + " must never cost the PARK"));
        }
    }

    // ---- 6. end pose ----

    private void checkEnd(RouteAnalysis a, List<Issue> out) {
        AllianceField f = a.field();
        int last = a.steps().size() - 1;
        Pose2 end = a.endPose();
        Footprint fp = Footprint.of(end);
        if (fp.overlaps(f.hiveFrame())) {
            out.add(error(last, Rule.END_POSE, "the route ends at " + pose(end) + " inside the HIVE frame footprint "
                    + f.hiveFrame() + "; team rule: do not end AUTO inside the HIVE frame box, TELEOP would start next to the legs (G417 if it touches them)"));
        }
        if (a.park() && !a.leave()) {
            // QA21: touching any wall at the end loses LEAVE
            double margin = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN;
            out.add(warn(last, Rule.LEAVE_QA21, "the robot ends at " + pose(end) + " in the LOADING ZONE but only " + in(Math.max(0.0, a.endWallGapIn()))
                    + " from the " + a.endNearestWall() + ": PARK (" + GameRules.PARK_POINTS + ") still counts, but a robot that touches ANY wall at the end of AUTO,"
                    + " the one inside the LOADING ZONE too, loses its LEAVE (" + GameRules.LEAVE_POINTS + ", FIRST's Q&A QA21). To claim both, end"
                    + " " + in(margin) + " or more off every wall: the zone is " + in(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - FieldGeometry.RED_LOADING_ZONE_X_MIN_IN)
                    + " deep, so a robot standing " + in(margin) + " off its wall still reaches " + in(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - margin)
                    + " into it"));
        }
    }

    // ---- 7. SHOOT pose and target ----

    private void checkShoot(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.Shoot)) {
            return;
        }
        Step.Shoot sh = (Step.Shoot) info.step;
        if (sh.isAutoPose()) {
            return;     // the solver picks a pose inside the standoff band
        }
        CellSpec cell = a.field().cell(info.targetSide);
        Pose2 p = info.shootPose;
        String what = describe(info) + " from " + pose(p);
        if (!RouteShotGeometry.onOpeningSide(p, cell)) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the launch point is on the wrong side of the HIVE; the "
                    + cell + " opens toward " + (cell.side == Side.AUDIENCE ? "the audience wall" : "the rear wall")));
        }
        double d = RouteShotGeometry.standoff(p, cell);
        boolean outsideStandoff = d < AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN || d > AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN;
        if (outsideStandoff) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the launch point is " + in(d) + " from the aim point of the "
                    + cell + "; the standoff band is " + in(AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN) + " to "
                    + in(AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN) + " for the fixed-angle shooter"));
        }
        // in the standoff band but outside the robot's own range band it first steps to a spot of
        // its own
        ScoringPlanner planner = new ScoringPlanner(a.field().model(), ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        double range = planner.standAt(p, cell, p).rangeIn;
        if (!outsideStandoff && !planner.inBand(range)) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the ball leaves " + in(range) + " from the " + cell + ", outside the band the"
                    + " robot shoots from (the shot table less " + in(BioBuzzConstants.Shooter.RANGE_MARGIN_IN) + " at each end), so the volley"
                    + " first steps to a spot of its own: a move the plan leaves out. Move the shooting pose into the band"));
        }
        double aim = Math.toDegrees(RouteShotGeometry.aimError(p, cell));
        if (aim > AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the back of the robot is " + String.format(Locale.ROOT, "%.0f", aim)
                    + " deg away from the aim point of the " + cell + " (tolerance "
                    + String.format(Locale.ROOT, "%.0f", AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG) + " deg)"));
        }
    }

    // ---- 8. PARK ----

    private void checkPark(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.Park)) {
            return;
        }
        Pose2 p = ((Step.Park) info.step).pose();
        Rect zone = a.field().ownLoadingZone();
        Rect clipped = Footprint.of(p).clippedBounds(zone);
        if (clipped == null) {
            out.add(error(info.index, Rule.PARK_ZONE, describe(info) + ": the robot at " + pose(p)
                    + " is not even partly inside the own LOADING ZONE " + zone + "; that earns no PARK (10.5.4)"));
            return;
        }
        double depth = Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
        if (depth < AutoPlanning.Checker.PARK_MIN_OVERLAP_IN) {
            out.add(warn(info.index, Rule.PARK_ZONE, describe(info) + ": the robot at " + pose(p) + " overlaps the LOADING ZONE"
                    + " by only " + in(depth) + "; with the +/-1 in field tolerance a PARK needs at least "
                    + in(AutoPlanning.Checker.PARK_MIN_OVERLAP_IN) + " to be safe (Fig 10-7)"));
        }
    }

    // ---- 9. unplanned moves: an explicit pose far from the robot needs a DRIVE ----

    private void checkUnplannedMove(RouteAnalysis.StepInfo info, List<Issue> out) {
        if (info.approach == null) {
            return;
        }
        // a FLOWER collect has a planned leg
        boolean explicit = (info.step instanceof Step.Intake && info.collect == null) || info.step instanceof Step.Park
                || (info.step instanceof Step.Shoot && !info.shootPoseIsNominal);
        Pose2 target = info.approach.end();
        double d = info.from.distanceTo(target);
        if (explicit && d > AutoPlanning.Checker.IMPLICIT_MOVE_WARN_IN) {
            String what = info.straightPickup != null ? "the line-up pose in front of the POLLEN " : "the pose ";
            out.add(warn(info.index, Rule.IMPLICIT_MOVE, describe(info) + ": " + what + pose(target) + " is " + in(d)
                    + " from where the previous step leaves the robot " + pose(info.from)
                    + "; add a DRIVE so that the path is planned and checked"));
        }
    }

    // ---- helpers ----

    static String describeStep(RouteAnalysis.StepInfo info) {
        return "step " + (info.index + 1) + " (" + info.step.kind() + ")";
    }

    static String describe(RouteAnalysis.StepInfo info) {
        String label = info.step instanceof Step.Drive && !((Step.Drive) info.step).label().isEmpty()
                ? " '" + ((Step.Drive) info.step).label() + "'" : "";
        String suffix = info.path == null && info.approach != null ? ", the move to its pose" : "";
        return "step " + (info.index + 1) + " (" + info.step.kind() + label + suffix + ")";
    }

    static String pose(Pose2 p) {
        return String.format(Locale.ROOT, "(%.1f, %.1f, %.0f deg)", p.x, p.y, p.headingDegrees());
    }

    static String in(double v) {
        return String.format(Locale.ROOT, "%.1f in", v);
    }

    static String sec(double v) {
        return String.format(Locale.ROOT, "%.1f s", v);
    }

    static Issue error(int step, Rule rule, String message) {
        return new Issue(Severity.ERROR, step, rule, message);
    }

    private static Issue warn(int step, Rule rule, String message) {
        return new Issue(Severity.WARN, step, rule, message);
    }
}
