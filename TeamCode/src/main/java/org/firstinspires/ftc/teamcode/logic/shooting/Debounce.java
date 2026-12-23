package org.firstinspires.ftc.teamcode.logic.shooting;

/** Debouncer for a noisy yes/no signal: the output follows once the input was true for riseSec, or false for fallSec, without a break. */
public final class Debounce {
    private final double riseSec;
    private final double fallSec;
    private boolean output;
    // Since when the input disagrees with the output (s); NaN = it agrees.
    private double pendingSince = Double.NaN;

    /** Delays in seconds; a negative value counts as 0. */
    public Debounce(double riseSec, double fallSec) {
        this.riseSec = Math.max(0.0, riseSec);
        this.fallSec = Math.max(0.0, fallSec);
    }

    /** Call once per loop with the raw value; returns the debounced one. */
    public boolean update(boolean raw, double nowSec) {
        if (raw == output) {
            pendingSince = Double.NaN;
            return output;
        }
        if (Double.isNaN(pendingSince)) {
            pendingSince = nowSec;
        }
        if (nowSec - pendingSince >= (raw ? riseSec : fallSec)) {
            output = raw;
            pendingSince = Double.NaN;
        }
        return output;
    }

    /** Output back to false; any wait is cancelled. */
    public void reset() {
        output = false;
        pendingSince = Double.NaN;
    }
}
