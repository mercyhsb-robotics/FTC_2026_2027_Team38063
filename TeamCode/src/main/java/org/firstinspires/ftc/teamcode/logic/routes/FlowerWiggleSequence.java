package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The wiggle of a FLOWER pick-up, one loop at a time: call {@link #update}, drive to the {@link Command#hold} pose.
 * Cycle ({@code press.cycles} times): TURN_IN, HOLD_PUSH, TURN_BACK, HOLD_RELEASE (a slide push uses the same phases).
 * Then RETREAT, also when full (G407) or a push times out.
 */
public final class FlowerWiggleSequence {
    /** Where in the cycle the robot is. */
    public enum Phase {
        /** Turning toward the ball. */
        TURN_IN,
        /** Turned in, the wheel pressed on the ball. */
        HOLD_PUSH,
        /** Turning back to straight. */
        TURN_BACK,
        /** Straight again, waiting for the next POLLEN to drop. */
        HOLD_RELEASE,
        /** The wiggle is over: drive straight back out. */
        RETREAT
    }

    /** What the runner is to do this loop. */
    public static final class Command {
        /** Pose for the follower to hold: same position, the target heading of this phase (or the retreat pose). */
        public final Pose2 hold;
        /** True while the intake motor and corner servos should run. */
        public final boolean intakeOn;
        /** The phase this command belongs to. */
        public final Phase phase;

        Command(Pose2 hold, boolean intakeOn, Phase phase) {
            this.hold = hold;
            this.intakeOn = intakeOn;
            this.phase = phase;
        }
    }

    private final FlowerPress press;
    private final int pollenHeldAtStart;
    private final double toleranceRad;
    private final double toleranceIn;
    private Phase phase = Phase.TURN_IN;
    private double phaseStartSec;
    private int cyclesDone;
    private boolean failed;

    /**
     * @param press             the pick-up being run
     * @param pollenHeldAtStart POLLEN the robot holds when the wiggle begins
     * @param startSec          clock time in s when the robot stands at the start pose
     */
    public FlowerWiggleSequence(FlowerPress press, int pollenHeldAtStart, double startSec) {
        this.press = press;
        this.pollenHeldAtStart = pollenHeldAtStart;
        this.toleranceRad = Math.toRadians(BioBuzzConstants.Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG);
        this.toleranceIn = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
        this.phaseStartSec = startSec;
    }

    /** The phase the sequence is in. */
    public Phase phase() {
        return phase;
    }

    /** How many full push-and-release cycles are done. */
    public int cyclesDone() {
        return cyclesDone;
    }

    /** POLLEN taken so far (never more than asked for or than fit in the robot). */
    public int pollenTaken() {
        int byCycles = FlowerWiggle.pollenFor(press.spec, cyclesDone);
        int room = Math.max(0, GameRules.POLLEN_CAPACITY - pollenHeldAtStart);
        return Math.min(Math.min(byCycles, press.count), room);
    }

    /**
     * Safety: true if a push never reached its pose within {@code Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC} (robot blocked?): fail closed.
     * The robot turns back, retreats and skips the rest of this pick-up.
     */
    public boolean failed() {
        return failed;
    }

    /** True once the robot is to retreat (finished, full, or gave up). */
    public boolean finished() {
        return phase == Phase.RETREAT;
    }

    /** Safety: true if the robot holds as many POLLEN as it may (G407). The intake then switches off and it retreats. */
    private boolean full() {
        return pollenHeldAtStart + pollenTaken() >= GameRules.POLLEN_CAPACITY;
    }

    /** As {@link #update(double, Pose2)} with only the heading: for a turning push. A slide needs the position, so it throws. */
    public Command update(double nowSec, double headingRad) {
        if (press.slides()) {
            throw new IllegalStateException("a slide push needs the robot position: call update(nowSec, pose)");
        }
        return update(nowSec, null, headingRad);
    }

    /**
     * Advances the sequence and says what to do. Call it every loop.
     *
     * @param nowSec clock in s (any origin, must run forward)
     * @param pose   robot pose (in, rad)
     */
    public Command update(double nowSec, Pose2 pose) {
        return update(nowSec, pose, pose.heading);
    }

    private Command update(double nowSec, Pose2 pose, double headingRad) {
        double waited = nowSec - phaseStartSec;
        switch (phase) {
            case TURN_IN:
                if (arrived(pose, headingRad, press.pushed)) {
                    enter(Phase.HOLD_PUSH, nowSec);
                } else if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC) {
                    failed = true;
                    enter(Phase.TURN_BACK, nowSec);
                }
                break;
            case HOLD_PUSH:
                if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC) {
                    enter(Phase.TURN_BACK, nowSec);
                }
                break;
            case TURN_BACK:
                if (arrived(pose, headingRad, press.start)) {
                    if (failed) {
                        enter(Phase.RETREAT, nowSec);
                    } else {
                        cyclesDone++;
                        enter(Phase.HOLD_RELEASE, nowSec);
                    }
                } else if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC) {
                    failed = true;
                    enter(Phase.RETREAT, nowSec);
                }
                break;
            case HOLD_RELEASE:
                if (waited >= BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC) {
                    if (cyclesDone >= press.cycles || full()) {
                        enter(Phase.RETREAT, nowSec);
                    } else {
                        enter(Phase.TURN_IN, nowSec);
                    }
                }
                break;
            default:
                break;
        }
        return command();
    }

    private void enter(Phase next, double nowSec) {
        phase = next;
        phaseStartSec = nowSec;
    }

    /** True if the heading is within tolerance of the target and, for a slide, the position too. */
    private boolean arrived(Pose2 pose, double headingRad, Pose2 target) {
        boolean heading = Math.abs(Angles.error(headingRad, target.heading)) <= toleranceRad;
        return heading && (!press.slides() || Math.hypot(pose.x - target.x, pose.y - target.y) <= toleranceIn);
    }

    /** The command for the current phase. */
    public Command command() {
        boolean intake = phase != Phase.RETREAT && !full() && !failed;
        switch (phase) {
            case TURN_IN:
            case HOLD_PUSH:
                return new Command(press.pushed, intake, phase);
            case RETREAT:
                return new Command(press.retreat, false, phase);
            default:
                return new Command(press.start, intake, phase);
        }
    }
}
