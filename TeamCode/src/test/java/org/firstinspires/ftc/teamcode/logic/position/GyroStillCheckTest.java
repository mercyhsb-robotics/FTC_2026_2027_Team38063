package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;

/** The INIT gyro zero check: zero once the robot is still, again after a movement, and refuse a gyro that keeps drifting. */
public class GyroStillCheckTest {
    private static final double DT = 0.02;
    private static final double HOLD = AutoPlanning.Run.PLAY_GYRO_HOLD_SEC;

    private final GyroStillCheck check = new GyroStillCheck(8, 1.0, 0.3, 3);
    private double t;
    private int x;
    private int y;
    private double heading;
    /** What the simulated gyro adds each second while the robot stands still (rad/s). */
    private double biasRadS;
    private int zeros;

    /** Runs the check for {@code sec}; a zero request sets the bias to {@code biasAfterZero}. */
    private void run(double sec, double biasAfterZero) {
        double end = t + sec;
        while (t < end) {
            t += DT;
            heading += biasRadS * DT;
            if (check.update(t, x, y, heading, true)) {
                zeros++;
                biasRadS = biasAfterZero;
            }
            // every state's INIT line fits the Driver Hub (the numbers are in logLine, for the match log)
            assertTrue(check.screenLine(), check.screenLine().length() <= ScreenText.MAX);
        }
    }

    @Test
    public void aStillRobotIsZeroedOnceAndThenReadsGood() {
        biasRadS = Math.toRadians(20);           // Pedro's INIT zero was taken while a driver squared the robot up
        run(1.1, 0.0);
        assertEquals("one zero after 1 s still", 1, zeros);
        run(2.0, 0.0);
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertEquals(1, zeros);
        assertNull(check.refusal());
        assertEquals("Gyro: OK", check.screenLine());
        assertTrue(check.logLine(), check.logLine().startsWith("Gyro: OK, drift "));
    }

    @Test
    public void noZeroWhileTheRobotIsBeingMoved() {
        for (int i = 0; i < 200; i++) {          // 4 s of handling: the pods move every loop
            t += DT;
            x += 30;
            assertFalse(check.update(t, x, y, heading, true));
        }
        assertEquals(GyroStillCheck.State.WAITING_FOR_STILL, check.state());
        run(1.1, 0.0);
        assertEquals("zeroed once it was still", 1, zeros);
    }

    @Test
    public void aMovementAfterAGoodZeroAsksForANewZeroOnceStillAgain() {
        run(3.0, 0.0);
        assertEquals(1, zeros);
        t += DT;
        y += 100;                                // the robot is squared up again
        check.update(t, x, y, heading, true);
        assertEquals(GyroStillCheck.State.WAITING_FOR_STILL, check.state());
        run(1.1, 0.0);
        assertEquals(2, zeros);
    }

    @Test
    public void driftAfterAZeroIsZeroedAgainAndAGyroThatKeepsDriftingIsRefused() {
        run(1.1, Math.toRadians(2));             // every zero still drifts 2 deg/s (a shaking robot or a bad gyro)
        run(10.0, Math.toRadians(2));
        assertEquals(GyroStillCheck.State.REFUSED, check.state());
        assertEquals("the first zero and two more", 3, zeros);
        assertNotNull(check.refusal());
        assertTrue(check.refusal(), check.refusal().contains("drifts"));
        t += DT;
        x += 50;                                 // moved: a new try
        check.update(t, x, y, heading, true);
        assertNull(check.refusal());
    }

    @Test
    public void readingsWhileNotReadyOrCalibratingAreIgnored() {
        run(1.1, 0.0);
        assertEquals(GyroStillCheck.State.ZEROING, check.state());
        for (int i = 0; i < 10; i++) {           // CALIBRATING: the heading jumps around and the status is not READY
            t += DT;
            assertFalse(check.update(t, x, y, heading + i, false));
        }
        run(2.5, 0.0);
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertEquals(1, zeros);
    }

    @Test
    public void aRestartAsksForANewZero() {
        run(3.0, 0.0);
        assertEquals(1, zeros);
        check.markRestart();
        run(1.2, 0.0);
        assertEquals(2, zeros);
    }

    @Test
    public void aSmallDriftUnderTheLimitIsGood() {
        run(1.1, Math.toRadians(0.1));
        run(2.5, Math.toRadians(0.1));
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertEquals(0.1, check.lastDriftDegS(), 0.02);
    }

    // ---- the hold of the first drive at PLAY ----

    /** INIT loops for {@code sec}; the pods move {@code ticksPerLoop} each loop. Returns the zeros asked for. */
    private int init(double sec, int ticksPerLoop) {
        int zeros = 0;
        double end = t + sec;
        while (t < end) {
            t += DT;
            x += ticksPerLoop;
            zeros += check.update(t, x, 0, 0.0, true) ? 1 : 0;
        }
        return zeros;
    }

    /** The hold loops after PLAY (at most {@code maxSec}); returns how long it held (s) and counts the zeros in {@code zeros[0]}. */
    private double holdAtPlay(double maxSec, int ticksPerLoop, int[] zeros) {
        double play = t;
        while (true) {
            t += DT;
            x += ticksPerLoop;
            zeros[0] += check.update(t, x, 0, 0.0, true) ? 1 : 0;
            zeros[0] += check.zeroNowAtPlay(t, x, 0, true) ? 1 : 0;
            if (!check.holdAtPlay(t, t - play, maxSec)) {
                return t - play;
            }
        }
    }

    /** The zero is sent at PLAY at once, the hold waits for it to settle (well under the hold time) and ends with the zero done. */
    @Test
    public void aStillRobotIsZeroedAtPlayAndTheHoldEndsWhenTheZeroIsDone() {
        init(0.3, 30);                        // placed and squared up
        assertEquals(0, init(0.5, 0));        // still, but not for a full window yet
        assertEquals(GyroStillCheck.State.WAITING_FOR_STILL, check.state());
        int[] zeros = {0};
        double held = holdAtPlay(HOLD, 0, zeros);
        assertEquals("zeroed at PLAY", 1, zeros[0]);
        assertTrue("held " + held + " s, for the zero to settle", held >= GyroStillCheck.ZERO_SETTLE_SEC - DT && held < HOLD);
        assertFalse(check.holdAtPlay(t, held, HOLD));
    }

    /** The robot is still moving (someone touches it) at PLAY: no zero while it moves; the hold ends at HOLD anyway. */
    @Test
    public void aMovingRobotIsNotZeroedAndTheHoldEndsAtTheLimit() {
        init(0.5, 30);
        int[] zeros = {0};
        double held = holdAtPlay(HOLD, 30, zeros);
        assertEquals(0, zeros[0]);
        assertEquals(HOLD, held, DT + 1e-9);
    }

    /** The hold outlasts PLAY_GYRO_HOLD_SEC until that zero has settled: the route never drives during the calibration. */
    @Test
    public void aZeroSentLateInTheHoldIsWaitedOutPastTheLimit() {
        init(0.5, 30);
        double play = t;
        int zeros = 0;
        double zeroAt = Double.NaN;
        while (true) {
            t += DT;
            if (t - play < 0.35) {
                x += 30;                      // still rocking
            }
            boolean zero = check.update(t, x, 0, 0.0, true) | check.zeroNowAtPlay(t, x, 0, true);
            if (zero) {
                zeros++;
                zeroAt = t;
            }
            if (!check.holdAtPlay(t, t - play, HOLD)) {
                break;
            }
        }
        assertEquals("zeroed once, late in the hold", 1, zeros);
        assertTrue("zero sent near the end of the hold", zeroAt - play > HOLD - GyroStillCheck.ZERO_SETTLE_SEC);
        assertFalse("the zero has settled before the drive", check.zeroing(t));
        assertTrue("held past the limit", t - play > HOLD);
        assertTrue("but not longer than the limit + the settle time", t - play <= HOLD + GyroStillCheck.ZERO_SETTLE_SEC + DT);
    }

    /** The gyro is OK at PLAY, or zeroed and only measuring its drift: no hold at all, no new zero. */
    @Test
    public void anOkOrMeasuringGyroIsNotHeld() {
        init(0.2, 30);
        assertEquals(1, init(1.1, 0));        // zero sent after 1 s still
        init(0.5, 0);                         // settled: measuring the drift
        assertEquals(GyroStillCheck.State.MEASURING, check.state());
        assertFalse(check.holdAtPlay(t, 0.0, HOLD));
        assertFalse(check.zeroNowAtPlay(t, x, 0, true));
        init(1.1, 0);
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertFalse(check.holdAtPlay(t, 0.0, HOLD));
    }

    /** A hold of 0 s (PLAY_GYRO_HOLD_SEC = 0: off): never holds. */
    @Test
    public void aZeroHoldTimeNeverHolds() {
        init(0.5, 30);
        assertFalse(check.holdAtPlay(t, 0.0, 0.0));
    }
}
