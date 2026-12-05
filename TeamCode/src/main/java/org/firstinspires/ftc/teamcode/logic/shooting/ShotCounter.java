package org.firstinspires.ftc.teamcode.logic.shooting;

/**
 * Counts POLLEN launched by watching the flywheel speed dip each time a ball is pulled through it (no ball sensor).
 * A dip counts only if the shooter was at speed and the feeder runs. Then it waits for ready speed, for the speed to climb back
 * above the dip line, and for a quiet time: one ball counts once.
 */
public final class ShotCounter {
    private final double dipFrac;
    private final double floorTps;
    private final double refractorySec;

    // Shots counted since start().
    private int count;
    // True when the next dip will be counted as a shot.
    private boolean armed;
    // Time (seconds) of the last counted shot; NaN until there is one.
    private double lastShotSec = Double.NaN;
    // Time (seconds) when start() was called; NaN before the first start().
    private double startSec = Double.NaN;

    /**
     * @param dipFrac       dip size below the target speed, as a fraction of the target (must be smaller than the
     *                      at-speed window of {@link FlywheelReady})
     * @param floorTps      extra slack, ticks/s (covers encoder noise)
     * @param refractorySec seconds after a counted shot during which the counter stays disarmed
     */
    public ShotCounter(double dipFrac, double floorTps, double refractorySec) {
        this.dipFrac = dipFrac;
        this.floorTps = floorTps;
        this.refractorySec = refractorySec;
    }

    /** Starts a new volley: zero shots, disarmed until the shooter reports ready. */
    public void start(double nowSec) {
        count = 0;
        armed = false;
        lastShotSec = Double.NaN;
        startSec = nowSec;
    }

    /** Speed (ticks/s) below which a feeding flywheel has just launched a ball. */
    public double dipThreshold(double targetTps) {
        return targetTps * (1.0 - dipFrac) - floorTps;
    }

    /**
     * Call once per loop. Returns true on the loop in which a new shot was counted.
     *
     * @param nowSec      logic clock, s
     * @param feeding     true while the feeder pushes a ball
     * @param atSpeed     debounced ready flag from {@link FlywheelReady}
     * @param targetTps   commanded flywheel speed, ticks/s
     * @param measuredTps measured flywheel speed, ticks/s
     */
    public boolean update(double nowSec, boolean feeding, boolean atSpeed, double targetTps, double measuredTps) {
        boolean refractoryOver = Double.isNaN(lastShotSec) || nowSec - lastShotSec >= refractorySec;
        // Disarmed: wait for ready speed, speed back above the dip line, and the quiet time.
        if (!armed) {
            if (atSpeed && refractoryOver && measuredTps >= dipThreshold(targetTps)) {
                armed = true;
            }
            return false;
        }
        // Armed: a dip while feeding means a ball just left.
        if (feeding && targetTps > 0.0 && measuredTps < dipThreshold(targetTps)) {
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

    /** Seconds since the last counted shot (or since the volley started). Used to detect an empty hopper. */
    public double secondsSinceLastShot(double nowSec) {
        double from = Double.isNaN(lastShotSec) ? startSec : lastShotSec;
        return Double.isNaN(from) ? 0.0 : nowSec - from;
    }

    /** True if the next dip would be counted. */
    public boolean armed() {
        return armed;
    }

    /**
     * True if a ball fed now would be counted: armed, or it would arm on this loop (same inputs as {@link #update}).
     * A flywheel that sits at speed but under the dip line never arms, so a ball fed then would leave uncounted.
     */
    public boolean canCount(double nowSec, boolean atSpeed, double targetTps, double measuredTps) {
        boolean refractoryOver = Double.isNaN(lastShotSec) || nowSec - lastShotSec >= refractorySec;
        return armed || (atSpeed && refractoryOver && measuredTps >= dipThreshold(targetTps));
    }
}
