package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;

/**
 * ADD 2026-12-18 (field log 12-18 12:27:45 and 12:28:10: PLAY 1.1 s and 0.8 s after INIT, the gyro still zeroing or checking): the hold
 * of the first drive at PLAY. A still robot that still needs its zero gets it at once; the hold ends when the zero is done, or after
 * AutoPlanning.Run.PLAY_GYRO_HOLD_SEC at the latest (then the route goes with a warning).
 */
public class GyroStillCheckPlayTest {
    private static final double DT = 0.02;
    private static final double HOLD = AutoPlanning.Run.PLAY_GYRO_HOLD_SEC;

    private final GyroStillCheck check = new GyroStillCheck(8, 1.0, 0.3, 3);
    private double t;
    private int x;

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

    /**
     * Situation: PLAY 0.8 s after INIT, the robot was put down and has been still since (no zero yet: that needs 1 s still).
     * Expected: the zero is sent at PLAY at once, the hold waits for it to settle (well under the hold time) and ends with the zero done.
     */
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

    /** Situation: the robot is still moving (someone touches it) at PLAY. Expected: no zero while it moves; the hold ends at HOLD anyway. */
    @Test
    public void aMovingRobotIsNotZeroedAndTheHoldEndsAtTheLimit() {
        init(0.5, 30);
        int[] zeros = {0};
        double held = holdAtPlay(HOLD, 30, zeros);
        assertEquals(0, zeros[0]);
        assertEquals(HOLD, held, DT + 1e-9);
    }

    /**
     * Situation: the robot still rocks at PLAY and goes still at 0.35 s, so the zero is sent late in the hold (about 0.45 s).
     * Expected: the hold outlasts PLAY_GYRO_HOLD_SEC until that zero has settled: the route never drives during the calibration.
     */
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

    /** Situation: the gyro is OK at PLAY, or zeroed and only measuring its drift. Expected: no hold at all, no new zero. */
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

    /** Situation: a hold of 0 s (PLAY_GYRO_HOLD_SEC = 0: off). Expected: never holds. */
    @Test
    public void aZeroHoldTimeNeverHolds() {
        init(0.5, 30);
        assertFalse(check.holdAtPlay(t, 0.0, 0.0));
    }
}
