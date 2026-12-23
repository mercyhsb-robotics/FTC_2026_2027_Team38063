package org.firstinspires.ftc.teamcode.logic.shooting;

/** Says whether the flywheel is "at speed": inside a window around the target for long enough. Speeds are in ticks/s. */
public final class FlywheelReady {
    private final double belowFrac;
    private final double aboveFrac;
    private final double floorTps;
    private final Debounce debounce;

    /**
     * @param belowFrac how far below the target still counts, as a fraction of the target
     * @param aboveFrac how far above it still counts
     * @param floorTps  slack added to both ends of the window, ticks/s
     * @param riseSec   time inside the window before "ready", s
     * @param fallSec   time outside it before "not ready", s
     */
    public FlywheelReady(double belowFrac, double aboveFrac, double floorTps, double riseSec, double fallSec) {
        this.belowFrac = belowFrac;
        this.aboveFrac = aboveFrac;
        this.floorTps = floorTps;
        this.debounce = new Debounce(riseSec, fallSec);
    }

    /** Lowest speed inside the window. */
    public double lowerBound(double targetTps) {
        return targetTps * (1.0 - belowFrac) - floorTps;
    }

    /** Highest speed inside the window. */
    public double upperBound(double targetTps) {
        return targetTps * (1.0 + aboveFrac) + floorTps;
    }

    /** True if the speed is inside the window right now (no debounce). */
    public boolean rawInWindow(double targetTps, double measuredTps) {
        return targetTps > 0.0 && measuredTps >= lowerBound(targetTps) && measuredTps <= upperBound(targetTps);
    }

    /** Call once per loop; true = at speed. {@code running} false = the flywheel is not asked to spin. */
    public boolean update(double nowSec, boolean running, double targetTps, double measuredTps) {
        return debounce.update(running && rawInWindow(targetTps, measuredTps), nowSec);
    }

    /** Back to "not ready". */
    public void reset() {
        debounce.reset();
    }
}
