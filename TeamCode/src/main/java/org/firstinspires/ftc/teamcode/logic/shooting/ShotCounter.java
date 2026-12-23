package org.firstinspires.ftc.teamcode.logic.shooting;

/**
 * Counts POLLEN launched by the flywheel speed dip each ball makes (no ball sensor). After a counted dip it waits for a quiet time and
 * for the speed to climb back, so one ball counts once. Speeds are in ticks/s, times in s.
 */
public final class ShotCounter {
    /** A dip counts if the feeder ran within this (s): a one-loop feeder pause must not lose a ball. */
    private static final double FEED_GRACE_SEC = 0.3;

    private final double dipFrac;
    private final double floorTps;
    private final double refractorySec;
    private final double armBelowFrac;
    private int count;
    // Armed = the next dip is counted. The top speed and whether the feeder ran since then.
    private boolean armed;
    private double armedTopTps;
    private boolean fedSinceArmed;
    private double lastShotSec;
    private double lastFeedSec;

    /**
     * @param dipFrac       dip below the target that counts as a ball, as a fraction of the target
     * @param floorTps      extra slack for encoder noise, ticks/s
     * @param refractorySec quiet time after a counted ball, s
     * @param armBelowFrac  how far below the target the flywheel still counts as at speed ({@link FlywheelReady}): it may arm there
     */
    public ShotCounter(double dipFrac, double floorTps, double refractorySec, double armBelowFrac) {
        this.dipFrac = dipFrac;
        this.floorTps = floorTps;
        this.refractorySec = refractorySec;
        this.armBelowFrac = armBelowFrac;
        start(0.0);
    }

    /** Starts a new volley: zero shots, disarmed until the flywheel is at speed (the time is not used). */
    public void start(double nowSec) {
        count = 0;
        armed = false;
        lastShotSec = Double.NEGATIVE_INFINITY;
        lastFeedSec = Double.NEGATIVE_INFINITY;
    }

    /** True if a ball fed now would be counted: armed, or it would arm on this loop (same inputs as {@link #update}). */
    public boolean canCount(double nowSec, boolean atSpeed, double targetTps, double measuredTps) {
        double armLine = Math.min(dipLine(targetTps), targetTps * (1.0 - armBelowFrac) - floorTps);
        return armed || (atSpeed && nowSec - lastShotSec >= refractorySec && measuredTps >= armLine);
    }

    /** Call once per loop; true on the loop in which a new shot was counted. */
    public boolean update(double nowSec, boolean feeding, boolean atSpeed, double targetTps, double measuredTps) {
        if (!armed) {
            if (canCount(nowSec, atSpeed, targetTps, measuredTps)) {
                armed = true;
                armedTopTps = measuredTps;
                fedSinceArmed = false;
            }
            return false;
        }
        armedTopTps = Math.max(armedTopTps, measuredTps);
        if (feeding) {
            fedSinceArmed = true;
            lastFeedSec = nowSec;
        }
        // A flywheel that settles under the dip line: a ball is one full dip below its top speed. That dip leaves the at-speed window
        // (the feeder pauses) before it is deep enough, so any feed since arming is enough.
        double line = dipLine(targetTps);
        boolean settledLow = armedTopTps < line;
        boolean fed = settledLow ? fedSinceArmed : nowSec - lastFeedSec <= FEED_GRACE_SEC;
        double ballLine = settledLow ? armedTopTps - (targetTps - line) : line;
        if (fed && targetTps > 0.0 && measuredTps < ballLine) {
            count++;
            lastShotSec = nowSec;
            armed = false;
            return true;
        }
        return false;
    }

    /** Shots counted since {@link #start}. */
    public int count() {
        return count;
    }

    private double dipLine(double targetTps) {
        return targetTps * (1.0 - dipFrac) - floorTps;
    }
}
