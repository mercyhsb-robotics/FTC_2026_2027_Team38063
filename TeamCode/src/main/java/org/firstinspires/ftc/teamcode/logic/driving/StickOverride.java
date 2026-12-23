package org.firstinspires.ftc.teamcode.logic.driving;

/** The driver takes over from an assist: the translation stick pushed hard for a moment (a short bump does not count). */
final class StickOverride {
    /** Since when (s) the stick is pushed hard; NaN = it is not. */
    private double since = Double.NaN;

    /** Call every loop: true once {@code stick} (0 to 1) has been above {@code limit} for {@code holdSec} (s). */
    boolean pushed(double nowSec, double stick, double limit, double holdSec) {
        if (!(stick > limit)) {
            since = Double.NaN;
            return false;
        }
        if (Double.isNaN(since)) {
            since = nowSec;
        }
        return nowSec - since >= holdSec;
    }

    void clear() {
        since = Double.NaN;
    }
}
