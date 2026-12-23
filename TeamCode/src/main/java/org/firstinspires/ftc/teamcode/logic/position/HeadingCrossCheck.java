package org.firstinspires.ftc.teamcode.logic.position;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * Compares the turns of the Pinpoint and the Control Hub IMU since it was armed: a Pinpoint that drifts still says READY, only a second
 * gyro can see it. The hub IMU is the weaker gyro: if it jumps, resets to 0 or freezes, this check turns itself off instead of tripping.
 */
public final class HeadingCrossCheck {
    /** An IMU reading repeated this many loops while the Pinpoint turns = frozen. */
    static final int FROZEN_LOOPS = 3;
    /** A drop to exactly 0 by more than this (rad) = reset. */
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
     * One loop with a good Pinpoint reading (rad; {@code imuRad} NaN = not read); the first arms the check. True = the headings disagreed
     * for {@code tripLoops} loops in a row: stop the drive.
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

    /** The last difference of the two turns (rad); positive = the Pinpoint turned more counter-clockwise. */
    public double lastDiffRad() {
        return lastDiffRad;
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
