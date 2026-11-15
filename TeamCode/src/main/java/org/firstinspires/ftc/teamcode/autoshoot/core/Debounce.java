package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Debouncer for a noisy yes/no signal: the output goes true after the input was true for {@code riseSec} seconds, and false after it
 * was false for {@code fallSec} seconds. Time is passed in (no clock), so tests repeat exactly.
 */
public final class Debounce {
    private final double riseSec;
    private final double fallSec;
    // The debounced answer callers see.
    private boolean output;
    // True while the input disagrees with the output and we wait to see if it stays that way.
    private boolean pending;
    // When the input first disagreed with the output.
    private double pendingSince;

    /** Delays in seconds; a negative value counts as 0. */
    public Debounce(double riseSec, double fallSec) {
        this.riseSec = Math.max(0.0, riseSec);
        this.fallSec = Math.max(0.0, fallSec);
    }

    /**
     * Feeds in the latest raw value and returns the debounced output; call once per loop.
     * {@code nowSec} is the time in seconds (any clock that only moves forward).
     */
    public boolean update(boolean raw, double nowSec) {
        // Input agrees with the output: cancel any wait (so a brief flicker is harmless).
        if (raw == output) {
            pending = false;
            return output;
        }
        // Input just started to disagree: note when.
        if (!pending) {
            pending = true;
            pendingSince = nowSec;
        }
        double needed = raw ? riseSec : fallSec;
        if (nowSec - pendingSince >= needed) {
            output = raw;
            pending = false;
        }
        return output;
    }

    /** The output as of the last {@link #update} (false before the first call). */
    public boolean get() {
        return output;
    }

    /** Output back to false; any wait is cancelled. */
    public void reset() {
        output = false;
        pending = false;
    }
}
