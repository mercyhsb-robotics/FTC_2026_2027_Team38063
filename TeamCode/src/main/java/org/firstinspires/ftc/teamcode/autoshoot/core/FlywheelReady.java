package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Says whether the flywheel is "at speed": measured speed inside a window around the target for long enough, so no ball leaves
 * a flywheel that is still spinning up. Speeds are in ticks per second (tps). {@link Debounce} stops flicker.
 */
public final class FlywheelReady {
    private final double belowFrac;
    private final double aboveFrac;
    private final double floorTps;
    private final Debounce debounce;

    /**
     * @param belowFrac how far BELOW the target still counts as ready, as a fraction of the target
     * @param aboveFrac how far ABOVE the target still counts as ready, as a fraction of the target
     * @param floorTps  slack added to both ends of the window, in ticks per second
     * @param riseSec   seconds inside the window before "ready"
     * @param fallSec   seconds outside the window before "not ready" (keep short)
     */
    public FlywheelReady(double belowFrac, double aboveFrac, double floorTps, double riseSec, double fallSec) {
        this.belowFrac = belowFrac;
        this.aboveFrac = aboveFrac;
        this.floorTps = floorTps;
        this.debounce = new Debounce(riseSec, fallSec);
    }

    /** Lowest speed that still counts as inside the window for this target, in ticks per second. */
    public double lowerBound(double targetTps) {
        return targetTps * (1.0 - belowFrac) - floorTps;
    }

    /** Highest speed that still counts as inside the window for this target, in ticks per second. */
    public double upperBound(double targetTps) {
        return targetTps * (1.0 + aboveFrac) + floorTps;
    }

    /** True if the speed is inside the window right now (no debounce). */
    public boolean rawInWindow(double targetTps, double measuredTps) {
        return targetTps > 0.0 && measuredTps >= lowerBound(targetTps) && measuredTps <= upperBound(targetTps);
    }

    /**
     * Call once per loop; returns the debounced answer (true = at speed).
     * {@code running} false = the flywheel is not asked to spin (the answer heads to "not ready").
     */
    public boolean update(double nowSec, boolean running, double targetTps, double measuredTps) {
        boolean raw = running && rawInWindow(targetTps, measuredTps);
        return debounce.update(raw, nowSec);
    }

    /** The answer from the last {@link #update}. */
    public boolean isAtSpeed() {
        return debounce.get();
    }

    /** Back to "not ready" until the speed has been inside the window for the rise time again. */
    public void reset() {
        debounce.reset();
    }
}
