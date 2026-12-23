package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/** The last odometry headings, to know how far the robot turned since a camera image was taken. Units: s, rad (counter-clockwise +). */
final class HeadingHistory {
    private static final int SIZE = 64;
    /** The turn rate is measured over this long (s). */
    private static final double RATE_WINDOW_SEC = 0.06;
    private final double[] sec = new double[SIZE];
    /** Unwrapped: no jump at +-180 deg. */
    private final double[] heading = new double[SIZE];
    private int count;
    private int next;
    private double lastWrapped;

    /** Call once per loop. A heading that is not a number is skipped. */
    void record(double nowSec, double headingRad) {
        if (!isFinite(headingRad)) {
            return;
        }
        double unwrapped = count == 0 ? headingRad : heading[newest()] + Angles.error(lastWrapped, headingRad);
        lastWrapped = headingRad;
        sec[next] = nowSec;
        heading[next] = unwrapped;
        next = (next + 1) % SIZE;
        count = Math.min(count + 1, SIZE);
    }

    /** The turn made in the last {@code ageSec}; before there is any history: turn rate x age. */
    double turnOver(double nowSec, double ageSec, double measuredRate) {
        if (count < 2) {
            return isFinite(measuredRate) ? measuredRate * ageSec : 0.0;
        }
        return headingAt(nowSec) - headingAt(nowSec - ageSec);
    }

    /** The turn rate now (rad/s); the measured one before there is any history. */
    double turnRate(double measuredRate) {
        if (count < 2) {
            return isFinite(measuredRate) ? measuredRate : 0.0;
        }
        double tNow = sec[newest()];
        double oldest = sec[(next + SIZE - count) % SIZE];
        double tThen = Math.max(tNow - RATE_WINDOW_SEC, oldest);
        double span = tNow - tThen;
        return span > 1e-9 ? (heading[newest()] - headingAt(tThen)) / span : 0.0;
    }

    private int newest() {
        return (next + SIZE - 1) % SIZE;
    }

    /** The heading at time {@code t}, on a straight line between two samples; the oldest one if {@code t} is older. */
    private double headingAt(double t) {
        int i = newest();
        if (t >= sec[i]) {
            return heading[i];
        }
        for (int k = 1; k < count; k++) {
            int older = (i + SIZE - 1) % SIZE;
            if (sec[older] <= t) {
                double span = sec[i] - sec[older];
                double f = span > 1e-9 ? (t - sec[older]) / span : 1.0;
                return heading[older] + f * (heading[i] - heading[older]);
            }
            i = older;
        }
        return heading[i];
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
