package org.firstinspires.ftc.teamcode.logic.run;

/** How long something has been true without a break. */
final class SteadyTimer {
    private double sinceSec = Double.NaN;

    /** Call every loop: true once {@code on} has been true for {@code sec} (s). */
    boolean held(boolean on, double nowSec, double sec) {
        if (!on) {
            sinceSec = Double.NaN;
            return false;
        }
        if (Double.isNaN(sinceSec)) {
            sinceSec = nowSec;
        }
        return nowSec - sinceSec >= sec;
    }
}
