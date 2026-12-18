package org.firstinspires.ftc.teamcode.logic.position;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * Compares the Pinpoint heading with the Control Hub IMU, as changes since the moment it was armed. Pure Java (no FTC SDK).
 * <p>
 * Why: a Pinpoint gyro zeroed while the robot moved drifts steadily while it still says READY, and Pedro turns the real robot to
 * follow the drift. The Pinpoint's own turn rate then reads about 0, so no Pinpoint-only check can see it; a second gyro can.
 * <p>
 * Trips when the two changes differ by more than {@code tripDeg} for {@code tripLoops} loops in a row. The hub IMU is the weaker
 * gyro (its BHI260AP can reset or freeze after static), so a hub IMU that jumps more than {@code imuJumpDeg} in one loop, drops to
 * exactly 0, or reads exactly the same value for 3 loops while the Pinpoint turns more than {@code tripDeg}, turns this check off
 * instead of tripping it.
 */
public final class HeadingCrossCheck {
    /** Loops of an exactly repeated hub IMU reading that, with a Pinpoint turn, mean the hub IMU froze. */
    static final int FROZEN_LOOPS = 3;
    /** A hub IMU reading that drops to exactly 0 by more than this (rad, 2 deg) is a reset (the identity quaternion). */
    static final double RESET_TO_ZERO_RAD = Math.toRadians(2.0);

    private final double tripRad;
    private final int tripLoops;
    private final double imuJumpRad;

    private boolean armed;
    private double pinpointStart;
    private double imuStart;
    private boolean imuTrusted = true;
    private double lastImu = Double.NaN;
    private double pinpointAtImuChange;
    private int sameImuLoops;
    private int overLoops;
    private double lastDiffRad;
    private String note = "";

    public HeadingCrossCheck(double tripDeg, int tripLoops, double imuJumpDeg) {
        if (!(tripDeg > 0) || tripLoops < 1 || !(imuJumpDeg > tripDeg)) {
            throw new IllegalArgumentException("HeadingCrossCheck: trip above 0, loops >= 1, IMU jump limit above the trip");
        }
        this.tripRad = Math.toRadians(tripDeg);
        this.tripLoops = tripLoops;
        this.imuJumpRad = Math.toRadians(imuJumpDeg);
    }

    /**
     * One loop with a good Pinpoint reading. The first loop with a hub IMU reading arms the check.
     *
     * @param pinpointRad the Pinpoint heading (rad)
     * @param imuRad      the hub IMU yaw (rad, any zero), NaN if it could not be read
     * @return true if the two headings disagree: one gyro is wrong, stop the drive
     */
    public boolean update(double pinpointRad, double imuRad) {
        if (!imuTrusted || Double.isNaN(imuRad) || Double.isNaN(pinpointRad)) {
            return false;
        }
        if (!armed) {
            armed = true;
            pinpointStart = pinpointRad;
            imuStart = imuRad;
            lastImu = imuRad;
            pinpointAtImuChange = pinpointRad;
            return false;
        }
        double imuStep = Math.abs(Angles.error(lastImu, imuRad));
        if (imuStep > imuJumpRad || (imuRad == 0.0 && imuStep > RESET_TO_ZERO_RAD)) {
            return distrust(String.format(Locale.ROOT, "the hub IMU jumped %.0f deg in one loop (reset?): heading cross-check off",
                    Math.toDegrees(imuStep)));
        }
        if (imuRad == lastImu) {
            sameImuLoops++;
            if (sameImuLoops >= FROZEN_LOOPS && Math.abs(Angles.error(pinpointAtImuChange, pinpointRad)) > tripRad) {
                return distrust("the hub IMU reads the same value while the Pinpoint turns (frozen?): heading cross-check off");
            }
        } else {
            sameImuLoops = 0;
            pinpointAtImuChange = pinpointRad;
        }
        lastImu = imuRad;
        lastDiffRad = Angles.normalize((pinpointRad - pinpointStart) - (imuRad - imuStart));
        overLoops = Math.abs(lastDiffRad) > tripRad ? overLoops + 1 : 0;
        return overLoops >= tripLoops;
    }

    /** The last difference of the two heading changes (rad); positive = the Pinpoint turned more counter-clockwise. */
    public double lastDiffRad() {
        return lastDiffRad;
    }

    /** True while the hub IMU is trusted (false once it jumped or froze). */
    public boolean active() {
        return imuTrusted;
    }

    /** Why the check turned itself off; "" while it is on. */
    public String note() {
        return note;
    }

    private boolean distrust(String why) {
        imuTrusted = false;
        note = why;
        return false;
    }
}
