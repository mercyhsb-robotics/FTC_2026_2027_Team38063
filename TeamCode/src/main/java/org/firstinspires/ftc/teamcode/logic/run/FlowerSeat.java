package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;

/**
 * Seats the robot on a FLOWER wiggle start with robot power (forward +, strafe + = left, turn + = counter-clockwise), so the wiggle
 * starts on the spot and from rest. Used by the AUTO release and the TeleOp FLOWER assist. Pure Java, so a unit test can run it.
 * Robot report (2026-12-09): the old rule (at least 0.25 power until within the tolerance) arrived at 12 in/s, rocked back and forth
 * and made the wiggle loop. Here the power shrinks near the spot and brakes on the robot's own speed; a robot stuck short (friction)
 * gets a push that grows to {@code Auto.FLOWER_SLIDE_MIN_POWER}.
 */
public final class FlowerSeat {
    /** Braking power per in/s of speed toward the spot. */
    private static final double KD_PER_IN_S = 0.01;
    /** Most forward or sideways power (0-1). */
    private static final double MAX_POWER = 0.3;
    /** Slower than this (in/s) counts as stopped. */
    private static final double STOPPED_IN_S = 2.0;
    /** A stuck robot's push grows from Auto.FLOWER_SEAT_MIN_POWER to Auto.FLOWER_SLIDE_MIN_POWER over this long (s). */
    private static final double PUSH_RAMP_SEC = 0.5;
    /** Seated only after this long (s) on the spot and stopped: the pose is a few loops old, so one loop could still be moving. */
    private static final double SEATED_HOLD_SEC = 0.1;

    // Last loop: time (s), and the inches still to go ahead and to the left; their change per second.
    private double lastSec = Double.NaN;
    private double lastAhead;
    private double lastLeft;
    private double aheadRate;
    private double leftRate;
    // When the robot stopped short of the spot (s), NaN while it moves or is seated.
    private double stuckSince = Double.NaN;
    // Since when (s) it has stood on the spot, stopped and turned to it; NaN while it does not.
    private double onSpotSince = Double.NaN;

    /** Power {forward, strafe, turn} (each -1..1) toward {@code target} from {@code pose} at time {@code nowSec} (s). Call every loop. */
    public double[] power(double nowSec, Pose2 pose, Pose2 target, double toleranceIn) {
        double ahead = pose.forwardOf(target.x, target.y);
        double left = FlowerWiggleSequence.sidewaysErrorIn(pose, target);
        if (!Double.isNaN(lastSec) && nowSec > lastSec) {
            aheadRate = (ahead - lastAhead) / (nowSec - lastSec);
            leftRate = (left - lastLeft) / (nowSec - lastSec);
        }
        lastSec = nowSec;
        lastAhead = ahead;
        lastLeft = left;
        boolean off = Math.abs(ahead) > toleranceIn || Math.abs(left) > toleranceIn;
        boolean stopped = Math.abs(aheadRate) < STOPPED_IN_S && Math.abs(leftRate) < STOPPED_IN_S;
        if (off && stopped) {
            if (Double.isNaN(stuckSince)) {
                stuckSince = nowSec;
            }
        } else {
            stuckSince = Double.NaN;
        }
        boolean onSpot = !off && stopped
                && Math.toDegrees(Angles.distance(pose.heading, target.heading)) <= BioBuzzConstants.Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG;
        if (!onSpot) {
            onSpotSince = Double.NaN;
        } else if (Double.isNaN(onSpotSince)) {
            onSpotSince = nowSec;
        }
        double push = push(nowSec);
        return new double[] {axis(ahead, aheadRate, toleranceIn, push), axis(left, leftRate, toleranceIn, push),
                FlowerSlide.turnPower(pose, target)};
    }

    /**
     * True when the robot has stood on the target for SEATED_HOLD_SEC: ahead and sideways within the tolerance, stopped and turned to it
     * (as judged by the last {@link #power} call; call that first in the same loop).
     */
    public boolean seated() {
        return !Double.isNaN(onSpotSince) && lastSec - onSpotSince >= SEATED_HOLD_SEC;
    }

    // The least push (0-1) for a robot stopped short: grows while it stays stuck.
    private double push(double nowSec) {
        double low = BioBuzzConstants.Auto.FLOWER_SEAT_MIN_POWER;
        double high = Math.max(low, BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER);
        if (Double.isNaN(stuckSince)) {
            return low;
        }
        return Math.min(high, low + (high - low) * (nowSec - stuckSince) / PUSH_RAMP_SEC);
    }

    // One axis: inches to go {@code e}, their change per second {@code rate} (negative while closing in).
    private static double axis(double e, double rate, double toleranceIn, double push) {
        if (Math.abs(e) <= toleranceIn && Math.abs(rate) < STOPPED_IN_S) {
            return 0.0;
        }
        double p = BioBuzzConstants.Auto.FLOWER_SEAT_KP_PER_IN * e + KD_PER_IN_S * rate;
        p = Math.max(-MAX_POWER, Math.min(MAX_POWER, p));
        // stopped short and the push points at the spot: at least the least push, or friction holds the robot
        if (Math.abs(e) > toleranceIn && Math.abs(rate) < STOPPED_IN_S && p * e >= 0.0 && Math.abs(p) < push) {
            p = Math.copySign(push, e);
        }
        return p;
    }
}
