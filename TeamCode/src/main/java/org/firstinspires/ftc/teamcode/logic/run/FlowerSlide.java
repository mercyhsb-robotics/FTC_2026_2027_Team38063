package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;

/**
 * The OLD wiggle slide rule ({@link #power}, kept so tests can show its problem) and the turn law the FLOWER moves share
 * ({@link #turnPower}). Since 2026-12-09 the wiggle and the seating use {@link FlowerSeat} (it brakes, so it does not overshoot).
 * Drives one sideways slide of a FLOWER wiggle with robot-centric power (forward +, strafe + = left, turn + = counter-clockwise).
 * A Pedro hold was too weak for a 2 in slide: the robot stood still. Pure Java, so a unit test can run it.
 * The sideways power stops on the same test {@link FlowerWiggleSequence} uses to call a slide done, so the two always agree.
 */
public final class FlowerSlide {
    /** Turn power per radian of heading error, and the most turn power (0-1). */
    private static final double TURN_KP_PER_RAD = 1.5;
    /** FlowerSeat's turn: power per radian of heading error and braking per rad/s of turning (2026-12-09: a fast strafe turned the robot 5 deg). */
    private static final double SEAT_TURN_KP_PER_RAD = 2.5;
    private static final double SEAT_TURN_KD_PER_RAD_S = 0.1;
    private static final double MAX_TURN = 0.3;
    /** The OLD rule's own numbers (frozen 2026-12-09, when the Auto settings changed for FlowerSeat): forward gain, most forward and sideways power. */
    private static final double OLD_DEPTH_KP_PER_IN = 0.15;
    private static final double OLD_DEPTH_MAX_POWER = 0.15;
    private static final double OLD_SLIDE_MAX_POWER = 0.45;
    /** Least turn power (0-1) while the heading is off by more than the heading tolerance: less does not move the robot. */
    private static final double MIN_TURN = 0.1;

    private FlowerSlide() {
    }

    /**
     * Wiggle power to move from {@code pose} toward {@code target} (in, rad): {forward, strafe, turn}, each -1..1.
     * Sideways is the slide: at least {@code Auto.FLOWER_SLIDE_MIN_POWER}, zero once within {@code toleranceIn} (the motors brake).
     * Forward/back only holds the wall line, gently: OLD_DEPTH_KP_PER_IN per inch, at most OLD_DEPTH_MAX_POWER, no least power (the robot looped like a figure 8; in a sim, a 0.25 push overshot the line both ways).
     * Turned more than {@code Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG}: at least {@link #MIN_TURN}.
     */
    public static double[] power(Pose2 pose, Pose2 target, double toleranceIn) {
        double ahead = pose.forwardOf(target.x, target.y);                          // inches to go along the robot's front
        double forward = clamp(OLD_DEPTH_KP_PER_IN * ahead, OLD_DEPTH_MAX_POWER);
        return new double[] {forward, strafe(pose, target, toleranceIn), turnPower(pose, target)};
    }

    /**
     * The OLD drive in to the wiggle start: {forward, strafe, turn}, each -1..1, at least {@code Auto.FLOWER_SLIDE_MIN_POWER} forward
     * until within {@code toleranceIn}. It arrived fast and rocked back and forth; {@link FlowerSeat} replaced it (2026-12-09). Kept
     * only so a test can show the old problem on a laggy drive.
     */
    public static double[] approachPower(Pose2 pose, Pose2 target, double toleranceIn) {
        double ahead = pose.forwardOf(target.x, target.y);
        double forward = clamp(OLD_DEPTH_KP_PER_IN * ahead, OLD_DEPTH_MAX_POWER);
        if (Math.abs(ahead) > toleranceIn) {
            forward = Math.copySign(Math.max(Math.abs(forward), BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER), ahead);
        }
        return new double[] {forward, strafe(pose, target, toleranceIn), turnPower(pose, target)};
    }

    /** Sideways power (0-1, + = left): zero within {@code toleranceIn}, else per inch to go, between SLIDE_MIN and SLIDE_MAX. */
    private static double strafe(Pose2 pose, Pose2 target, double toleranceIn) {
        double left = FlowerWiggleSequence.sidewaysErrorIn(pose, target);            // inches to go to the robot's left
        if (Math.abs(left) <= toleranceIn) {
            return 0.0;
        }
        double p = BioBuzzConstants.Auto.FLOWER_SLIDE_KP_PER_IN * Math.abs(left);
        p = Math.max(BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER, Math.min(OLD_SLIDE_MAX_POWER, p));
        return Math.copySign(p, left);
    }

    /** Turn power (0-1, + = counter-clockwise) back to the target heading. */
    /** As {@link #turnPower(Pose2, Pose2)} with a firmer gain that brakes on the turning speed {@code omegaRadS} (FlowerSeat). */
    static double turnPower(Pose2 pose, Pose2 target, double omegaRadS) {
        double headingError = Angles.error(pose.heading, target.heading);
        double turn = clamp(SEAT_TURN_KP_PER_RAD * headingError - SEAT_TURN_KD_PER_RAD_S * omegaRadS, MAX_TURN);
        if (Math.abs(headingError) > Math.toRadians(BioBuzzConstants.Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG)) {
            turn = Math.copySign(Math.max(Math.abs(turn), MIN_TURN), headingError);
        }
        return turn;
    }

    static double turnPower(Pose2 pose, Pose2 target) {
        double headingError = Angles.error(pose.heading, target.heading);
        double turn = clamp(TURN_KP_PER_RAD * headingError, MAX_TURN);
        if (Math.abs(headingError) > Math.toRadians(BioBuzzConstants.Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG)) {
            turn = Math.copySign(Math.max(Math.abs(turn), MIN_TURN), headingError);
        }
        return turn;
    }

    private static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}
