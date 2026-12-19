package org.firstinspires.ftc.teamcode.logic.position;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * INIT check of the Pinpoint gyro zero. Pure Java (no FTC SDK): fed once per INIT loop, it says when to zero the gyro again.
 * <p>
 * The Pinpoint takes its gyro zero in about 0.25 s when Pedro is built (AUTO init) and when it powers up, and the robot must be still
 * then (goBILDA Pinpoint guide 3110-0002-0001, p. 4). A robot squared up or bumped in that moment gets a zero that is off by its turn
 * rate. The heading then drifts at that rate for the whole AUTO while the Pinpoint still says READY, and Pedro turns the real robot to
 * follow the drift: the robot turns in place instead of driving the route.
 * <p>
 * What this does: once both pods have been still for {@code stillSec}, ask for a new zero (and again after every later movement or
 * Pinpoint restart). Then measure the heading drift over each following still window. Drift above the limit asks for another zero;
 * {@code maxAttempts} zeros in a row that all drift give REFUSED until the robot is moved again. A zero taken while the pods show no
 * movement can be off by at most the turn the pods cannot see (under 1 deg/s with 8 ticks and the strafe pod 1.3 in off center).
 */
public final class GyroStillCheck {

    /** Where the check stands, for the screen. */
    public enum State { WAITING_FOR_STILL, ZEROING, MEASURING, GOOD, REFUSED }

    /** Time (s) after a zero request in which readings are ignored (the Pinpoint calibrates for about 0.25 s). */
    static final double ZERO_SETTLE_SEC = 0.4;
    /** At PLAY, pods still this long (s) are enough for the zero a robot still waiting for one gets at once ({@link #zeroNowAtPlay}). */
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
    /** True while the robot moved, or the Pinpoint restarted, since the last zero: the next still window zeroes again. */
    private boolean needZero = true;
    private double zeroAtSec = Double.NEGATIVE_INFINITY;
    private int badZeros;
    private int zeroCount;
    private double lastDriftRadS = Double.NaN;

    /**
     * @param stillTicks  both pods within this many ticks over a window = still
     * @param stillSec    length of a still window (s)
     * @param driftMaxDegS drift above this (deg/s) while still = a bad zero
     * @param maxAttempts zeros in a row that drift before REFUSED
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

    /**
     * One INIT loop.
     *
     * @param nowSec     a steady clock (s)
     * @param encoderX   raw forward pod count (ticks)
     * @param encoderY   raw strafe pod count (ticks)
     * @param headingRad the Pinpoint heading (rad)
     * @param ready      true if the Pinpoint status is READY this loop
     * @return true if the caller must zero the gyro now ({@code recalibrateIMU()}): the robot has just been still for a full window
     */
    public boolean update(double nowSec, int encoderX, int encoderY, double headingRad, boolean ready) {
        if (state == State.ZEROING && nowSec - zeroAtSec < ZERO_SETTLE_SEC) {
            return false;                     // the Pinpoint is calibrating: its heading means nothing yet
        }
        if (!ready || Double.isNaN(headingRad)) {
            haveAnchor = false;               // restart the window once it is READY again
            return false;
        }
        if (!haveAnchor) {
            anchor(nowSec, encoderX, encoderY, headingRad);
            if (state == State.ZEROING) {
                state = State.MEASURING;
            }
            return false;
        }
        if (Math.abs(encoderX - anchorX) > stillTicks || Math.abs(encoderY - anchorY) > stillTicks) {
            // Moved (placed, squared up, bumped): the zero must be taken again once it is still, and a REFUSED gets a new try.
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
            return false;                     // stays refused until the robot is moved
        }
        if (needZero) {
            needZero = false;                 // first still window after a movement: the old zero may have been taken while moving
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
     * ADD 2026-12-18 (field log 12-18 12:27:45 and 12:28:10: PLAY 1.1 s and 0.8 s after INIT, the gyro not OK yet). One loop of the
     * hold at PLAY, after {@link #update}: true if the caller must zero the gyro now. A robot that still needs its zero and whose pods have
     * been still for {@link #PLAY_ZERO_STILL_SEC} gets it at once (no full still window: the route is waiting).
     */
    public boolean zeroNowAtPlay(double nowSec, int encoderX, int encoderY, boolean ready) {
        if (state != State.WAITING_FOR_STILL || !needZero || !ready || !haveAnchor) {
            return false;
        }
        if (Math.abs(encoderX - anchorX) > stillTicks || Math.abs(encoderY - anchorY) > stillTicks || nowSec - anchorSec < PLAY_ZERO_STILL_SEC) {
            return false;
        }
        needZero = false;
        return requestZero(nowSec);
    }

    /**
     * True while PLAY should still hold the first drive for the gyro: less than {@code maxHoldSec} since PLAY and no zero since the
     * last movement yet, or a zero still settling (whatever the time: driving during the calibration spoils the zero, so the hold can
     * last up to {@code maxHoldSec} + {@link #ZERO_SETTLE_SEC}). OK, MEASURING (zero done, drift not measured yet), REFUSED and a
     * {@code maxHoldSec} of 0 (hold off) never hold.
     */
    public boolean holdAtPlay(double nowSec, double sincePlaySec, double maxHoldSec) {
        if (!(maxHoldSec > 0.0)) {
            return false;
        }
        return zeroing(nowSec) || (sincePlaySec < maxHoldSec && state == State.WAITING_FOR_STILL);
    }

    /** The Pinpoint restarted (or lost its settings): zero again at the next still window. */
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

    /** Zeros asked for so far. */
    public int zeroCount() {
        return zeroCount;
    }

    /** The drift of the last full still window (deg/s); NaN before the first one. */
    public double lastDriftDegS() {
        return Math.toDegrees(lastDriftRadS);
    }

    /** Null if a route may run; otherwise why not (only after every zero kept drifting). */
    public String refusal() {
        if (state != State.REFUSED) {
            return null;
        }
        return String.format(Locale.ROOT, "the Pinpoint gyro drifts %.2f deg/s while still, after %d zeros: keep hands off the robot,"
                + " then STOP and INIT again; if it stays, check the Pinpoint", lastDriftDegS(), maxAttempts);
    }

    /** One short line for the INIT screen (the drift and the zero count are in {@link #logLine}). */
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

    /** The same with the numbers, for the match log: "Gyro: OK, drift 0.03 deg/s (zeroed 2 times)". */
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
