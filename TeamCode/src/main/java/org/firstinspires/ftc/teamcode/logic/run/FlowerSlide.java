package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;

/**
 * Drives one sideways slide of a FLOWER wiggle with robot-centric power (forward +, strafe + = left, turn + = counter-clockwise).
 * A Pedro hold was too weak for a 2 in slide: the robot stood still. Pure Java, so a unit test can run it.
 * The sideways power stops on the same test {@link FlowerWiggleSequence} uses to call a slide done, so the two always agree.
 */
public final class FlowerSlide {
    /** Most forward power from the small proportional term (0-1): the slide is sideways, forward only corrects drift. */
    private static final double MAX_FORWARD = 0.15;
    /** Forward correction per inch off the line (0-1 per in). */
    private static final double FORWARD_KP_PER_IN = 0.1;
    /** Turn power per radian of heading error, and the most turn power (0-1). */
    private static final double TURN_KP_PER_RAD = 1.5;
    private static final double MAX_TURN = 0.3;
    /** Least turn power (0-1) while the heading is off by more than the heading tolerance: less does not move the robot. */
    private static final double MIN_TURN = 0.1;

    private FlowerSlide() {
    }

    /**
     * Power to move from {@code pose} toward {@code target} (in, rad): {forward, strafe, turn}, each -1..1.
     * Zero sideways power once the robot is within {@code toleranceIn} sideways (the motors brake).
     * More than {@code toleranceIn} off along its front: at least {@code Auto.FLOWER_SLIDE_MIN_POWER} forward or back, so a small
     * error still moves the robot (keeps the chassis off the plate). Turned more than {@code Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG}:
     * at least {@link #MIN_TURN}.
     */
    public static double[] power(Pose2 pose, Pose2 target, double toleranceIn) {
        double dx = target.x - pose.x;
        double dy = target.y - pose.y;
        double ahead = dx * Math.cos(pose.heading) + dy * Math.sin(pose.heading);   // inches to go along the robot's front
        double left = FlowerWiggleSequence.sidewaysErrorIn(pose, target);            // inches to go to the robot's left
        double strafe = 0.0;
        if (Math.abs(left) > toleranceIn) {
            double p = BioBuzzConstants.Auto.FLOWER_SLIDE_KP_PER_IN * Math.abs(left);
            p = Math.max(BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER, Math.min(BioBuzzConstants.Auto.FLOWER_SLIDE_MAX_POWER, p));
            strafe = Math.copySign(p, left);
        }
        double forward = clamp(FORWARD_KP_PER_IN * ahead, MAX_FORWARD);
        if (Math.abs(ahead) > toleranceIn) {
            forward = Math.copySign(Math.max(Math.abs(forward), BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER), ahead);
        }
        double headingError = Angles.error(pose.heading, target.heading);
        double turn = clamp(TURN_KP_PER_RAD * headingError, MAX_TURN);
        if (Math.abs(headingError) > Math.toRadians(BioBuzzConstants.Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG)) {
            turn = Math.copySign(Math.max(Math.abs(turn), MIN_TURN), headingError);
        }
        return new double[] {forward, strafe, turn};
    }

    private static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}
