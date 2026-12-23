package org.firstinspires.ftc.teamcode.logic.position;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * INIT check of the Pinpoint gyro zero: fed once per INIT loop, it says when to zero the gyro again. A zero taken while the robot moved
 * makes the heading drift for the whole AUTO while the Pinpoint still says READY. So: zero after every still window that follows a
 * movement, then measure the drift; too many drifting zeros in a row = REFUSED until the robot is moved.
 */
public final class GyroStillCheck {

    /** Where the check stands, for the screen. */
    public enum State { WAITING_FOR_STILL, ZEROING, MEASURING, GOOD, REFUSED }

    /** Readings are ignored this long after a zero request (s; the Pinpoint calibrates for about 0.25 s). */
    static final double ZERO_SETTLE_SEC = 0.4;
    /** At PLAY, pods still this long (s) are enough for a missing zero. */
    static final double PLAY_ZERO_STILL_SEC = 0.1;

    private final int stillTicks;
    private final double stillSec;
    private final double driftMaxRadS;
    private final int maxAttempts;

    private State state = State.WAITING_FOR_STILL;
    private boolean haveAnchor;
    private int anchorX;
    private int anchorY;
    private double anchorHeading;
    private double anchorSec;
    /** The robot moved, or the Pinpoint restarted, since the last zero. */
    private boolean needZero = true;
    private double zeroAtSec = Double.NEGATIVE_INFINITY;
    private int badZeros;
    private int zeroCount;
    private double lastDriftRadS = Double.NaN;

    /**
     * {@code stillTicks}: both pods within this many ticks over a window of {@code stillSec} (s) = still; {@code maxAttempts}: drifting
     * zeros in a row before REFUSED.
     */
    public GyroStillCheck(int stillTicks, double stillSec, double driftMaxDegS, int maxAttempts) {
        if (stillTicks < 0 || !(stillSec > 0) || !(driftMaxDegS > 0) || maxAttempts < 1) {
            throw new IllegalArgumentException("GyroStillCheck: ticks >= 0, time > 0, drift > 0 and attempts >= 1");
        }
        this.stillTicks = stillTicks;
        this.stillSec = stillSec;
        this.driftMaxRadS = Math.toRadians(driftMaxDegS);
        this.maxAttempts = maxAttempts;
    }

    /** One INIT loop: raw pod counts (ticks), heading (rad), and if the Pinpoint is READY. True = zero the gyro now. */
    public boolean update(double nowSec, int encoderX, int encoderY, double headingRad, boolean ready) {
        if (state == State.ZEROING && nowSec - zeroAtSec < ZERO_SETTLE_SEC) {
            return false;
        }
        if (!ready || Double.isNaN(headingRad)) {
            haveAnchor = false;
            return false;
        }
        if (!haveAnchor) {
            anchor(nowSec, encoderX, encoderY, headingRad);
            if (state == State.ZEROING) {
                state = State.MEASURING;
            }
            return false;
        }
        if (moved(encoderX, encoderY)) {
            // Moved: zero again once it is still, and a REFUSED gets a new try.
            needZero = true;
            badZeros = 0;
            state = State.WAITING_FOR_STILL;
            anchor(nowSec, encoderX, encoderY, headingRad);
            return false;
        }
        double held = nowSec - anchorSec;
        if (held < stillSec) {
            return false;
        }
        lastDriftRadS = Math.abs(Angles.error(anchorHeading, headingRad)) / held;
        anchor(nowSec, encoderX, encoderY, headingRad);
        if (state == State.REFUSED) {
            return false;
        }
        if (needZero) {
            needZero = false;
            return requestZero(nowSec);
        }
        if (lastDriftRadS <= driftMaxRadS) {
            state = State.GOOD;
            badZeros = 0;
            return false;
        }
        badZeros++;
        if (badZeros >= maxAttempts) {
            state = State.REFUSED;
            return false;
        }
        return requestZero(nowSec);
    }

    /**
     * One loop of the hold at PLAY, after {@link #update}: true = zero the gyro now (a robot still waiting for its zero does not wait for
     * a full still window).
     */
    public boolean zeroNowAtPlay(double nowSec, int encoderX, int encoderY, boolean ready) {
        if (state != State.WAITING_FOR_STILL || !needZero || !ready || !haveAnchor) {
            return false;
        }
        if (moved(encoderX, encoderY) || nowSec - anchorSec < PLAY_ZERO_STILL_SEC) {
            return false;
        }
        needZero = false;
        return requestZero(nowSec);
    }

    /**
     * True while PLAY should still hold the first drive for the gyro: no zero since the last movement (at most {@code maxHoldSec}, s; 0 =
     * never), or a zero still settling (driving would spoil it).
     */
    public boolean holdAtPlay(double nowSec, double sincePlaySec, double maxHoldSec) {
        if (!(maxHoldSec > 0.0)) {
            return false;
        }
        return zeroing(nowSec) || (sincePlaySec < maxHoldSec && state == State.WAITING_FOR_STILL);
    }

    /** The Pinpoint restarted: zero again at the next still window. */
    public void markRestart() {
        needZero = true;
        if (state != State.REFUSED) {
            state = State.WAITING_FOR_STILL;
        }
        haveAnchor = false;
    }

    public State state() {
        return state;
    }

    /** True while a zero this check asked for may still be running. */
    public boolean zeroing(double nowSec) {
        return state == State.ZEROING && nowSec - zeroAtSec < ZERO_SETTLE_SEC;
    }

    public int zeroCount() {
        return zeroCount;
    }

    /** Drift of the last still window (deg/s); NaN before the first. */
    public double lastDriftDegS() {
        return Math.toDegrees(lastDriftRadS);
    }

    /** Null if a route may run; otherwise why not. */
    public String refusal() {
        if (state != State.REFUSED) {
            return null;
        }
        return String.format(Locale.ROOT, "the Pinpoint gyro drifts %.2f deg/s while still, after %d zeros: keep hands off the robot,"
                + " then STOP and INIT again; if it stays, check the Pinpoint", lastDriftDegS(), maxAttempts);
    }

    /** One short line for the INIT screen. */
    public String screenLine() {
        switch (state) {
            case ZEROING:
                return "Gyro: zeroing, hands off";
            case MEASURING:
                return "Gyro: checking drift, hands off";
            case GOOD:
                return "Gyro: OK";
            case REFUSED:
                return "Gyro: DRIFTING, REFUSED";
            case WAITING_FOR_STILL:
            default:
                return "Gyro: waiting for still robot, hands off";
        }
    }

    /** The same with the numbers, for the match log. */
    public String logLine() {
        switch (state) {
            case GOOD:
                return String.format(Locale.ROOT, "Gyro: OK, drift %.2f deg/s (zeroed %d times)", lastDriftDegS(), zeroCount);
            case REFUSED:
                return String.format(Locale.ROOT, "Gyro: DRIFTING %.2f deg/s after %d zeros: REFUSED", lastDriftDegS(), maxAttempts);
            default:
                return screenLine();
        }
    }

    private boolean moved(int encoderX, int encoderY) {
        return Math.abs(encoderX - anchorX) > stillTicks || Math.abs(encoderY - anchorY) > stillTicks;
    }

    private boolean requestZero(double nowSec) {
        state = State.ZEROING;
        zeroAtSec = nowSec;
        zeroCount++;
        haveAnchor = false;
        return true;
    }

    private void anchor(double nowSec, int encoderX, int encoderY, double headingRad) {
        haveAnchor = true;
        anchorSec = nowSec;
        anchorX = encoderX;
        anchorY = encoderY;
        anchorHeading = headingRad;
    }
}
