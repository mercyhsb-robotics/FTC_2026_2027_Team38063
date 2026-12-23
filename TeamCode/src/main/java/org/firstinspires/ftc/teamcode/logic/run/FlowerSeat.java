package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Slides the robot slowly onto a spot (a FLOWER collect spot, or the line-up of a GARDEN seat). Each axis slows down near the target
 * and brakes on the robot's own speed, so it does not overshoot; a robot stuck short (friction) gets a growing push.
 */
public final class FlowerSeat {
    /** Slower than this (in/s) counts as stopped. */
    private static final double STOPPED_IN_S = 2.0;
    /** A stuck robot's push grows to this (0-1) over PUSH_RAMP_SEC (s). */
    private static final double STUCK_PUSH_POWER = 0.25;
    private static final double PUSH_RAMP_SEC = 0.5;
    /** Seated only after this long (s) on the spot: the pose is a few loops old. */
    private static final double SEATED_HOLD_SEC = 0.1;
    /** Braking power per in/s, and the most power on each axis (0-1). */
    private static final double KD_PER_IN_S = 0.01;
    private static final double MAX_POWER = 0.3;
    /** Turning: power per rad off, braking per rad/s, the most power, and the least while off by more than the tolerance. */
    private static final double TURN_KP_PER_RAD = 2.5;
    private static final double TURN_KD_PER_RAD_S = 0.1;
    private static final double MAX_TURN = 0.3;
    private static final double MIN_TURN = 0.1;

    private double lastSec = Double.NaN;
    private Pose2 lastPose;
    /** The robot's own speeds from the pose change (in/s, rad/s). */
    private double speedAhead;
    private double speedLeft;
    private double turnRate;
    /** Since when (s) it is stopped short of the target; NaN = it is not. */
    private double stuckSince = Double.NaN;
    private final SteadyTimer onSpotFor = new SteadyTimer();
    private boolean seated;

    /** A new seating (TeleOp and AUTO). */
    public static FlowerSeat seat() {
        return new FlowerSeat();
    }

    /** Power {forward, strafe, turn} (each -1..1) toward {@code target} at time {@code nowSec} (s). Call every loop. */
    public double[] power(double nowSec, Pose2 pose, Pose2 target, double toleranceIn) {
        if (lastPose != null && nowSec > lastSec) {
            double vx = (pose.x - lastPose.x) / (nowSec - lastSec);
            double vy = (pose.y - lastPose.y) / (nowSec - lastSec);
            speedAhead = vx * Math.cos(pose.heading) + vy * Math.sin(pose.heading);
            speedLeft = -vx * Math.sin(pose.heading) + vy * Math.cos(pose.heading);
            turnRate = Angles.error(lastPose.heading, pose.heading) / (nowSec - lastSec);
        }
        lastSec = nowSec;
        lastPose = pose;
        double ahead = pose.forwardOf(target.x, target.y);
        double left = pose.leftOf(target.x, target.y);
        boolean off = Math.abs(ahead) > toleranceIn || Math.abs(left) > toleranceIn;
        boolean stopped = Math.abs(speedAhead) < STOPPED_IN_S && Math.abs(speedLeft) < STOPPED_IN_S;
        if (!off || !stopped) {
            stuckSince = Double.NaN;
        } else if (Double.isNaN(stuckSince)) {
            stuckSince = nowSec;
        }
        boolean square = Math.toDegrees(Angles.distance(pose.heading, target.heading)) <= Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG;
        seated = onSpotFor.held(!off && stopped && square, nowSec, SEATED_HOLD_SEC);
        double push = push(nowSec);
        return new double[] {axis(ahead, speedAhead, toleranceIn, push), axis(left, speedLeft, toleranceIn, push), turnPower(pose, target)};
    }

    /** True once the robot has stood on the target, stopped and square, for SEATED_HOLD_SEC (as of the last {@link #power} call). */
    public boolean seated() {
        return seated;
    }

    private double turnPower(Pose2 pose, Pose2 target) {
        double error = Angles.error(pose.heading, target.heading);
        double turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, TURN_KP_PER_RAD * error - TURN_KD_PER_RAD_S * turnRate));
        if (Math.abs(error) > Math.toRadians(Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG)) {
            turn = Math.copySign(Math.max(Math.abs(turn), MIN_TURN), error);
        }
        return turn;
    }

    /** The least power (0-1) for a robot stopped short; it grows while it stays stuck. */
    private double push(double nowSec) {
        double base = Auto.FLOWER_SEAT_MIN_POWER;
        double high = Math.max(base, STUCK_PUSH_POWER);
        return Double.isNaN(stuckSince) ? base : Math.min(high, base + (high - base) * (nowSec - stuckSince) / PUSH_RAMP_SEC);
    }

    /** One axis: {@code e} inches to go, moving at {@code speed} (in/s) toward it. */
    private static double axis(double e, double speed, double toleranceIn, double push) {
        boolean slow = Math.abs(speed) < STOPPED_IN_S;
        if (Math.abs(e) <= toleranceIn && slow) {
            return 0.0;
        }
        double p = Math.max(-MAX_POWER, Math.min(MAX_POWER, Auto.FLOWER_SEAT_KP_PER_IN * e - KD_PER_IN_S * speed));
        if (Math.abs(e) > toleranceIn && slow && p * e >= 0.0 && Math.abs(p) < push) {
            p = Math.copySign(push, e);
        }
        return p;
    }
}
