package org.firstinspires.ftc.teamcode.dashboard;

import java.util.List;
import java.util.Locale;

import com.kinetic.Kinetic;
import com.kinetic.RoutePlan;

import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.Point2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.routes.DrivePath;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Issue;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.autoshoot.routes.ShotGeometry;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Step;
import org.firstinspires.ftc.teamcode.autoshoot.run.RouteExecutor;

/**
 * One autonomous route as a Kinetic {@link RoutePlan} (topic "Field/Auto"), drawn on the dashboard's Field widget, plus the
 * table that turns the {@link RouteExecutor}'s step index into the index of the plan step to highlight.
 * <p>
 * A route step can become two plan steps: the implicit straight move to an INTAKE, SHOOT, or PARK pose (a "drive") and the
 * action itself. How each {@link RouteAnalysis.StepInfo} maps:
 * <ul>
 *   <li>START: {@code start} at the start pose.</li>
 *   <li>DRIVE: {@code drive}, the leg sampled every {@link #SAMPLE_IN} inches (at most {@link #MAX_POINTS} points).</li>
 *   <li>INTAKE: {@code drive} for the approach (if it moves), then {@code intake} at the stance pose (FLOWER: where the
 *       wiggle starts, {@code press.start}; else the step's robot pose), target = the step target, count = expected count.</li>
 *   <li>SHOOT: {@code drive} for the approach, then {@code score} at the shooting pose, aim = the targeted cell's aim point,
 *       count = POLLEN fired, nominal when the solver picks the real pose at run time.</li>
 *   <li>WAIT and WAIT_FOR_TIP: {@code wait} at the pose with the planned seconds.</li>
 *   <li>PARK: {@code drive} for the approach, then {@code park}.</li>
 *   <li>After the last step: {@code end} at {@link RouteAnalysis#endPose()}.</li>
 * </ul>
 * Times come from {@code startSec} and {@code endSec()}: an approach drive takes the first part of its step (its planned
 * move time) and the action the rest, so plan steps never overlap. A step with a checker ERROR is flagged with
 * {@code error}. Pure Java
 * (no Android), so it is unit tested on a PC. Coordinates are the route's own: Pedro frame inches, in the frame of the
 * route's alliance.
 */
public final class AutoPlan {
    /** Inches between the points sent for a drive leg. */
    public static final double SAMPLE_IN = 2.0;
    /** Upper bound on points sent for one leg. */
    public static final int MAX_POINTS = 200;
    /** An approach shorter than this (a turn in place) gets no drive step of its own. */
    private static final double MIN_APPROACH_IN = 0.5;

    /** The plan, ready to {@link RoutePlan#send()}. */
    public final RoutePlan plan;
    /** Route step index to the plan index of the step's action (or its drive leg). */
    private final int[] mainIndex;
    /** Route step index to the plan index of its approach drive, or -1 if it has none. */
    private final int[] approachIndex;
    /** Plan index of the final {@code end} step. */
    private final int endIndex;

    private AutoPlan(RoutePlan plan, int[] mainIndex, int[] approachIndex, int endIndex) {
        this.plan = plan;
        this.mainIndex = mainIndex;
        this.approachIndex = approachIndex;
        this.endIndex = endIndex;
    }

    /**
     * Builds the plan for an analyzed route.
     *
     * @param topic    the topic name under "Field/", e.g. "Auto"
     * @param a        the route played through, in the frame of {@code alliance}
     * @param issues   the route checker's findings (null = none)
     * @param alliance the alliance the route is drawn for (path ink)
     */
    public static AutoPlan of(String topic, RouteAnalysis a, List<Issue> issues, Alliance alliance) {
        RoutePlan p = Kinetic.route(topic);
        List<RouteAnalysis.StepInfo> infos = a.steps();
        int[] main = new int[infos.size()];
        int[] approach = new int[infos.size()];
        p.name(a.route().title()).id(a.route().id()).alliance(alliance == null ? null : alliance.name())
                .totalSec(a.totalSeconds());
        boolean red = alliance == Alliance.RED;
        for (int i = 0; i < infos.size(); i++) {
            RouteAnalysis.StepInfo info = infos.get(i);
            approach[i] = -1;
            boolean error = hasError(issues, info.index);
            String note = note(info, issues, red);
            double approachSec = Double.NaN;      // planned seconds of the approach drive, if the step has one
            switch (info.step.kind()) {
                case START: {
                    Pose2 s = info.to;
                    p.start(s.x, s.y, s.heading);
                    break;
                }
                case DRIVE: {
                    Step.Drive d = (Step.Drive) info.step;
                    String label = d.label().isEmpty() ? "Drive to " + xy(info.to.x, info.to.y) : d.label();
                    p.drive(sample(info.path != null ? info.path : DrivePath.straight(info.from, info.to)), label);
                    break;
                }
                case INTAKE: {
                    Step.Intake in = (Step.Intake) info.step;
                    // the move takes the step's time minus the pick-up (FLOWER) or the dwell at the pose (GARDEN, floor)
                    approachSec = info.durationSec - (info.press != null ? info.pickupSec : in.dwellSec());
                    approach[i] = addApproach(p, info, info.press != null ? "Line up at the FLOWER" : "Move to the intake pose",
                            approachSec);
                    Pose2 stance = info.press != null ? info.press.start : in.robotPose();
                    if (stance == null) {
                        stance = info.to;
                    }
                    String source = info.sourceName != null ? info.sourceName : in.source().name();
                    Point2 t = in.target();
                    p.intake(stance.x, stance.y, stance.heading, t.x, t.y, in.expectedCount(),
                            "Intake " + source + " (+" + in.expectedCount() + ")");
                    break;
                }
                case SHOOT: {
                    Step.Shoot sh = (Step.Shoot) info.step;
                    approachSec = Double.isNaN(info.launchSec) ? Double.NaN
                            : info.launchSec - info.confirmWaitSec - info.startSec;
                    approach[i] = addApproach(p, info, "Move to the shooting pose", approachSec);
                    if (approach[i] >= 0 && info.shootPoseIsNominal) {
                        p.nominal();   // the move ends at a pose the solver picks at run time
                    }
                    Pose2 pose = info.shootPose != null ? info.shootPose : info.to;
                    Point2 aim = info.targetSide != null ? ShotGeometry.aimPoint(a.field().cell(info.targetSide))
                            : new Point2(pose.x, pose.y);
                    p.score(pose.x, pose.y, pose.heading, aim.x, aim.y, sh.count(),
                            "Shoot " + sh.count() + " at the " + sh.target()
                                    + (sh.target().isUpCell() && info.targetSide != null ? " (" + info.targetSide + ")" : ""));
                    if (info.shootPoseIsNominal) {
                        p.nominal();
                    }
                    break;
                }
                case WAIT:
                case WAIT_FOR_TIP: {
                    Pose2 w = info.to;
                    p.waitAt(w.x, w.y, w.heading, info.durationSec);
                    break;
                }
                case PARK: {
                    approachSec = info.durationSec;
                    approach[i] = addApproach(p, info, "Move to the park pose", approachSec);
                    Pose2 k = ((Step.Park) info.step).pose();
                    p.park(k.x, k.y, k.heading);
                    break;
                }
                default:
                    // a step kind this converter does not know yet: a labeled pin keeps the step numbers in line
                    p.marker(info.to.x, info.to.y, info.step.kind().name());
                    break;
            }
            // the action starts where its approach drive ends, so the two plan steps do not overlap in time
            double t0 = approach[i] >= 0 && validSec(approachSec) ? info.startSec + approachSec : info.startSec;
            p.times(t0, info.endSec());
            if (error) {
                p.error();
            }
            p.note(note);
            main[i] = p.size() - 1;
        }
        Pose2 end = a.endPose();
        p.end(end.x, end.y, end.heading).times(a.totalSeconds(), a.totalSeconds());
        return new AutoPlan(p, main, approach, p.size() - 1);
    }

    /** Adds the approach drive of an INTAKE, SHOOT, or PARK step; returns its plan index, or -1 if there is none. */
    private static int addApproach(RoutePlan p, RouteAnalysis.StepInfo info, String label, double seconds) {
        DrivePath leg = info.approach;
        if (leg == null || leg.length() < MIN_APPROACH_IN) {
            return -1;
        }
        p.drive(sample(leg), label);
        if (validSec(seconds)) {
            p.times(info.startSec, info.startSec + seconds);
        }
        return p.size() - 1;
    }

    /** True for a usable planned duration: finite and not negative. */
    private static boolean validSec(double seconds) {
        return !Double.isNaN(seconds) && !Double.isInfinite(seconds) && seconds >= 0.0;
    }

    /** True if the route checker found an ERROR at this route step. */
    private static boolean hasError(List<Issue> issues, int stepIndex) {
        if (issues == null) {
            return false;
        }
        for (Issue i : issues) {
            if (i != null && i.isError() && i.stepIndex == stepIndex) {
                return true;
            }
        }
        return false;
    }

    /**
     * The tooltip note: the checker's ERROR messages for the step, what a WAIT_FOR_TIP waits for, and the route's own note
     * (written in RED words, so a BLUE plan leaves it out, as the route diagrams do). Null if there is nothing to say.
     */
    private static String note(RouteAnalysis.StepInfo info, List<Issue> issues, boolean red) {
        StringBuilder s = new StringBuilder();
        if (info.step instanceof Step.WaitForTip) {
            s.append("Waits for the partner's HIVE tip; gives up at ")
                    .append(String.format(Locale.ROOT, "%.1f", ((Step.WaitForTip) info.step).giveUpSec())).append(" s");
        }
        if (red && !info.step.note().isEmpty()) {
            s.append(s.length() == 0 ? "" : ". ").append(info.step.note());
        }
        if (issues != null) {
            for (Issue i : issues) {
                if (i != null && i.isError() && i.stepIndex == info.index) {
                    s.append(s.length() == 0 ? "" : ". ").append("ERROR: ").append(i.message);
                }
            }
        }
        return s.length() == 0 ? null : s.toString();
    }

    /** A leg as [x0, y0, x1, y1, ...], one point every {@link #SAMPLE_IN} inches (2 to {@link #MAX_POINTS} points). */
    public static double[] sample(DrivePath leg) {
        double length = leg.length();
        int n = (int) Math.min(MAX_POINTS, Math.max(2, Math.ceil(length / SAMPLE_IN) + 1));
        double[] xy = new double[n * 2];
        for (int i = 0; i < n; i++) {
            Point2 q = leg.pointAt(length * i / (n - 1));
            xy[2 * i] = q.x;
            xy[2 * i + 1] = q.y;
        }
        return xy;
    }

    private static String xy(double x, double y) {
        return String.format(Locale.ROOT, "(%.0f, %.0f)", x, y);
    }

    /**
     * The plan step to highlight while the executor runs route step {@code routeIndex}: its approach drive while the robot
     * moves to an INTAKE, SHOOT, PARK, or FLOWER line-up pose (phase MOVING, PARKING, or FLOWER_LINE_UP), else the step's
     * action; the {@code end} step once every step is done (FINISHED, or an index past the last step); the {@code start} step in phase
     * START. A STOPPED route keeps the step it stopped in. -1 for a negative index.
     */
    public int planIndex(int routeIndex, RouteExecutor.Phase phase) {
        if (routeIndex < 0) {
            return -1;
        }
        if (routeIndex >= mainIndex.length || phase == RouteExecutor.Phase.FINISHED) {
            return endIndex;
        }
        if (phase == RouteExecutor.Phase.START) {
            // the first loop: the executor has already moved its index to step 1 but has not begun it yet
            return mainIndex[0];
        }
        // PARKING: a PARK step is nothing but the drive to its pose (the park marker's planned time is the arrival)
        boolean approaching = phase == RouteExecutor.Phase.MOVING || phase == RouteExecutor.Phase.FLOWER_LINE_UP
                || phase == RouteExecutor.Phase.PARKING;
        return approaching && approachIndex[routeIndex] >= 0 ? approachIndex[routeIndex] : mainIndex[routeIndex];
    }

    /** Plan index of the action (or drive leg) of route step {@code routeIndex}; -1 if out of range. */
    public int mainIndex(int routeIndex) {
        return routeIndex >= 0 && routeIndex < mainIndex.length ? mainIndex[routeIndex] : -1;
    }

    /** Plan index of the approach drive of route step {@code routeIndex}; -1 if it has none. */
    public int approachIndex(int routeIndex) {
        return routeIndex >= 0 && routeIndex < approachIndex.length ? approachIndex[routeIndex] : -1;
    }

    /** Plan index of the final {@code end} step. */
    public int endIndex() {
        return endIndex;
    }
}
