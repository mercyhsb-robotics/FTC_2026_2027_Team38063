package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The ONE function that picks the flat wheel for a FLOWER pick-up ({@link #choose}); the validator, diagrams and timing all use its answer.
 * AUTO tries both wheels, keeps the LEGAL ones (G402), then the quickest, then the roomiest, then LEFT. None legal: the quickest.
 */
public final class WheelChoice {
    /** Costs closer than this, s, are equal (a rounding guard, not a tuning value). */
    private static final double TIE_SEC = 1e-6;
    /** Clearances closer than this, in, are equal. */
    private static final double TIE_IN = 1e-6;
    /** Positions closer than this, in, are the same place. */
    private static final double SAME_SPOT_IN = 1e-6;
    /** Headings closer than this, rad, are the same. */
    private static final double SAME_HEADING_RAD = 1e-9;

    private WheelChoice() {
    }

    /** What happens right after the pick-up, for the wheel cost: the leg to the first pose of the next step only. */
    public static final class Lookahead {
        private enum Kind { NONE, DRIVE, POSE, FLOWER }

        private final Kind kind;
        private final Step.Drive drive;
        private final Pose2 pose;
        private final Step.Intake flower;

        private Lookahead(Kind kind, Step.Drive drive, Pose2 pose, Step.Intake flower) {
            this.kind = kind;
            this.drive = drive;
            this.pose = pose;
            this.flower = flower;
        }

        /** No next step that moves the robot: the retreat pose costs nothing more. */
        public static Lookahead none() {
            return new Lookahead(Kind.NONE, null, null, null);
        }

        /** The next step is a DRIVE: its path starts at the retreat pose, so the wheel changes its length and turning. */
        public static Lookahead drive(Step.Drive next) {
            return new Lookahead(Kind.DRIVE, next, null, null);
        }

        /** The next step moves the robot to this pose (a SHOOT, a PARK or a GARDEN or floor INTAKE). */
        public static Lookahead pose(Pose2 next) {
            return new Lookahead(Kind.POSE, null, next, null);
        }

        /** The next step is another FLOWER pick-up: the robot goes to its line-up pose (no deeper look-ahead). */
        public static Lookahead flower(Step.Intake next) {
            return new Lookahead(Kind.FLOWER, null, null, next);
        }

        /** Seconds for the leg from {@code retreat} to the next step's first pose. */
        double seconds(Pose2 retreat, AllianceField field, TimingModel timing) {
            switch (kind) {
                case DRIVE:
                    return timing.legSeconds(DrivePath.of(retreat, drive), drive.speedFraction());
                case POSE:
                    return timing.moveSeconds(retreat, pose);
                case FLOWER: {
                    int f = field.nearestFlower(flower.target());
                    if (f < 0) {
                        return 0.0;
                    }
                    double best = Double.POSITIVE_INFINITY;
                    for (IntakeWheel w : wheelsToTry(flower.wheel())) {
                        FlowerPress next = FlowerPress.plan(field, timing.flowerSpec(), f, w, flower.wheel(), flower.expectedCount(),
                                flower.retreatLengthIn());
                        best = Math.min(best, timing.moveSeconds(retreat, next.lineUp));
                    }
                    return best;
                }
                default:
                    return 0.0;
            }
        }
    }

    /** One wheel considered: its pick-up, whether it is legal and what it costs. */
    public static final class Option {
        /** LEFT or RIGHT. */
        public final IntakeWheel wheel;
        /** The whole pick-up planned for this wheel. */
        public final FlowerPress press;
        /** True if the wheel reaches the ball and no rule is broken on any leg. */
        public final boolean legal;
        /** If not legal: the first problem in plain words; empty when legal. */
        public final String problem;
        /** Seconds from the robot's pose to the line-up pose (0 if unknown or already there). */
        public final double moveInSec;
        /** Seconds of the pick-up itself: slow approach, wiggle, slow retreat. */
        public final double pickupSec;
        /** Seconds from the retreat pose to the first pose of the next step. */
        public final double moveOutSec;
        /** Smallest gap, in, to a wall, the HIVE keep-out or the center line over the whole pick-up (bigger = roomier). */
        public final double clearanceIn;

        Option(IntakeWheel wheel, FlowerPress press, boolean legal, String problem, double moveInSec, double pickupSec, double moveOutSec,
               double clearanceIn) {
            this.wheel = wheel;
            this.press = press;
            this.legal = legal;
            this.problem = problem;
            this.moveInSec = moveInSec;
            this.pickupSec = pickupSec;
            this.moveOutSec = moveOutSec;
            this.clearanceIn = clearanceIn;
        }

        /** The cost the choice compares: move in + pick-up + move out, s. */
        public double costSec() {
            return moveInSec + pickupSec + moveOutSec;
        }
    }

    /** The result of {@link #choose}: every option looked at and the one picked. */
    public static final class Choice {
        /** What the route asked for: AUTO, LEFT or RIGHT. */
        public final IntakeWheel requested;
        private final List<Option> options;
        private final Option chosen;

        Choice(IntakeWheel requested, List<Option> options, Option chosen) {
            this.requested = requested;
            this.options = Collections.unmodifiableList(options);
            this.chosen = chosen;
        }

        /** The options considered, LEFT first: both wheels for AUTO, else the one asked for. */
        public List<Option> options() {
            return options;
        }

        /** The option picked: the best legal one, or if none is legal the cheapest ({@link Option#legal} is false). */
        public Option chosen() {
            return chosen;
        }

        public FlowerPress press() {
            return chosen.press;
        }

        public IntakeWheel wheel() {
            return chosen.wheel;
        }

        /** True if at least one option is legal (if not, the route cannot pick up from this FLOWER). */
        public boolean anyLegal() {
            for (Option o : options) {
                if (o.legal) {
                    return true;
                }
            }
            return false;
        }

        /** The other legal option, or null (only one wheel asked for, or the other is not legal). */
        public Option otherLegal() {
            for (Option o : options) {
                if (o != chosen && o.legal) {
                    return o;
                }
            }
            return null;
        }

        /** The option that was not picked, or null if only one wheel was considered. */
        public Option other() {
            for (Option o : options) {
                if (o != chosen) {
                    return o;
                }
            }
            return null;
        }

        /** Seconds the chosen wheel saves against the other legal one (NaN if there is none to compare). */
        public double savedSec() {
            Option o = otherLegal();
            return o == null || !chosen.legal ? Double.NaN : o.costSec() - chosen.costSec();
        }

        /** Why this wheel, in plain words for the gallery. */
        public String reason() {
            if (!requested.isAuto()) {
                return "the route asked for the " + chosen.wheel + " wheel" + (chosen.legal ? "" : ", but it is not legal: " + chosen.problem);
            }
            if (!anyLegal()) {
                // the two wheels are mirror images, so they usually fail for the same reason: say it once
                String first = flatProblem(options.get(0));
                boolean same = true;
                for (Option o : options) {
                    same &= flatProblem(o).equals(first);
                }
                if (same) {
                    return "neither wheel is legal: " + first;
                }
                StringBuilder sb = new StringBuilder("neither wheel is legal");
                for (Option o : options) {
                    sb.append("; ").append(o.wheel).append(": ").append(o.problem);
                }
                return sb.toString();
            }
            Option o = other();
            if (o == null) {
                return "chosen automatically";
            }
            if (!o.legal) {
                return "the " + chosen.wheel + " wheel is the only legal one (the " + o.wheel + " wheel: " + o.problem + ")";
            }
            double saved = savedSec();
            if (saved > TIE_SEC) {
                return "chosen automatically: " + String.format(Locale.ROOT, "%.1f", saved) + " s shorter than the " + o.wheel + " wheel";
            }
            if (chosen.clearanceIn > o.clearanceIn + TIE_IN) {
                return "chosen automatically: the same time as the " + o.wheel + " wheel but more room around the robot";
            }
            return "chosen automatically: the " + o.wheel + " wheel is just as good, " + chosen.wheel + " wins a tie";
        }

        /** The option's problem with its wheel name (LEFT or RIGHT) replaced by "flat". */
        private static String flatProblem(Option o) {
            return o.problem.replace(o.wheel.name(), "flat");
        }
    }

    /** The wheels a request stands for: LEFT then RIGHT for AUTO, else the one wheel. */
    static IntakeWheel[] wheelsToTry(IntakeWheel requested) {
        if (requested == null || requested.isAuto()) {
            return IntakeWheel.physical();
        }
        return new IntakeWheel[] {requested};
    }

    /**
     * Picks the wheel for the pick-up {@code step} at FLOWER number {@code flower}, for a robot at {@code from} (null = unknown: no
     * move-in cost) whose next step is {@code next}. {@code timing} also gives the wiggle numbers ({@link TimingModel#flowerSpec()}).
     */
    public static Choice choose(AllianceField field, TimingModel timing, Step.Intake step, int flower, Pose2 from, Lookahead next) {
        IntakeWheel requested = step.wheel() == null ? IntakeWheel.AUTO : step.wheel();
        List<Option> options = new ArrayList<Option>();
        for (IntakeWheel w : wheelsToTry(requested)) {
            options.add(evaluate(field, timing, step, flower, w, requested, from, next));
        }
        Option best = null;
        for (Option o : options) {
            if (best == null || better(o, best)) {
                best = o;
            }
        }
        return new Choice(requested, options, best);
    }

    /** True if option a beats b: legal first, then cheaper, then roomier; an exact tie keeps b (tried first, the LEFT wheel). */
    private static boolean better(Option a, Option b) {
        if (a.legal != b.legal) {
            return a.legal;
        }
        if (Math.abs(a.costSec() - b.costSec()) > TIE_SEC) {
            return a.costSec() < b.costSec();
        }
        if (Math.abs(a.clearanceIn - b.clearanceIn) > TIE_IN) {
            return a.clearanceIn > b.clearanceIn;
        }
        return false;
    }

    private static Option evaluate(AllianceField field, TimingModel timing, Step.Intake step, int flower, IntakeWheel wheel, IntakeWheel requested,
                                   Pose2 from, Lookahead next) {
        FlowerPress press = FlowerPress.plan(field, timing.flowerSpec(), flower, wheel, requested, step.expectedCount(), step.retreatLengthIn());
        String problem = "";
        if (!press.reaches()) {
            problem = "the wheel cannot reach the POLLEN: " + press.solution.shortfallText();
        }
        // every leg of the pick-up; the move in is checked against every plate
        List<LegSweeps> sweeps = new ArrayList<LegSweeps>();
        DrivePath moveIn = from == null ? null : moveBetween(from, press.lineUp);
        if (moveIn != null) {
            sweeps.add(LegSweeps.run(field, moveIn, null, false));
        }
        sweeps.add(LegSweeps.run(field, press.approach, press, false));
        sweeps.add(LegSweeps.run(field, press.swing, press, false));
        sweeps.add(LegSweeps.run(field, press.retreatPath, press, false));
        for (LegSweeps s : sweeps) {
            if (problem.isEmpty() && s.broken()) {
                problem = s.firstProblem();
            }
        }
        double moveInSec = from == null ? 0.0 : timing.moveSeconds(from, press.lineUp);
        return new Option(wheel, press, problem.isEmpty(), problem, moveInSec, timing.flowerSeconds(press),
                next.seconds(press.retreat, field, timing), clearance(field, press));
    }

    /** The straight move from one pose to another, or null if the robot is already there. */
    private static DrivePath moveBetween(Pose2 from, Pose2 to) {
        boolean sameSpot = from.distanceTo(to) < SAME_SPOT_IN;
        boolean sameHeading = Math.abs(Angles.error(from.heading, to.heading)) < SAME_HEADING_RAD;
        return sameSpot && sameHeading ? null : DrivePath.straight(from, to);
    }

    /** Room the pick-up leaves, in: smallest gap to a wall, the HIVE keep-out or the center line (G402). Below 0 = collision. */
    private static double clearance(AllianceField field, FlowerPress press) {
        double least = Double.POSITIVE_INFINITY;
        List<Pose2> poses = new ArrayList<Pose2>();
        poses.addAll(press.approach.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
        poses.addAll(press.swing.turnInPlaceSamples(Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG)));
        poses.addAll(press.swing.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));       // a slide moves; a turn adds only its start
        poses.addAll(press.retreatPath.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
        for (Pose2 p : poses) {
            Footprint fp = Footprint.of(p);
            least = Math.min(least, -fp.signedOvershoot(field.fieldRect()));
            least = Math.min(least, fp.signedGap(field.hiveKeepOut()));
            least = Math.min(least, -field.pastCenterLine(p.x));
        }
        return least;
    }
}
