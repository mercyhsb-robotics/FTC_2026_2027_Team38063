package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link LoopTimes} (median, p95, max of the OpMode loop period) and {@link DsLinkStats} (the Driver Station link seen
 * from the Robot Controller: the SDK's peer flag and the gaps between gamepad packets).
 */
public class DsLinkStatsTest {
    /** Bin width of LoopTimes.standard() (ms): a percentile may be this much too high. */
    private static final double BIN_MS = 0.25;
    /** Driver-resting gap (s), as GAMEPAD_IDLE_SEC. */
    private static final double IDLE_SEC = 1.0;
    /** Rounding allowance (s). */
    private static final double EPS = 1e-6;

    // ------------------------------------------------------------------------------------------------ LoopTimes

    /** Situation: no times yet. Expected: NaN percentiles, max 0, "no samples" and "-" (never an exception). */
    @Test
    public void emptyLoopTimesSayNoSamples() {
        LoopTimes t = LoopTimes.standard();
        assertEquals(0, t.count());
        assertTrue(Double.isNaN(t.median()));
        assertTrue(Double.isNaN(t.p95()));
        assertEquals(0, t.max(), 0);
        assertEquals("no samples", t.describe());
        assertEquals("-", t.shortText());
    }

    /** Situation: the times 1, 2, ..., 100 ms in a mixed order. Expected: median about 50, p95 about 95 (one bin), max exactly 100. */
    @Test
    public void percentilesOfOneToHundred() {
        LoopTimes t = LoopTimes.standard();
        for (int i = 0; i < 100; i++) {
            t.add((i * 37) % 100 + 1);   // 1..100, each once
        }
        assertEquals(100, t.count());
        assertEquals(50.0, t.median(), BIN_MS + EPS);
        assertEquals(95.0, t.p95(), BIN_MS + EPS);
        assertEquals(100.0, t.max(), 0);
        assertTrue(t.median() >= 50.0 && t.p95() >= 95.0);   // never below the true value
        assertEquals("med 50.25 p95 95.25 max 100.00 ms (n 100)", t.describe());
    }

    /** Situation: a steady 2 ms loop with one 1.5 s stall (past the last bin). Expected: median 2, p95 2, max 1500, counted. */
    @Test
    public void aStallPastTheLastBinStillSetsTheMax() {
        LoopTimes t = LoopTimes.standard();
        for (int i = 0; i < 999; i++) {
            t.add(2.0);
        }
        t.add(1500.0);
        assertEquals(1000, t.count());
        assertEquals(2.0, t.median(), BIN_MS + EPS);
        assertEquals(2.0, t.p95(), BIN_MS + EPS);
        assertEquals(1500.0, t.max(), 0);
        assertEquals(1500.0, t.percentile(1.0), 0);
        assertEquals("2/2/1500 ms", t.shortText());
    }

    /** Situation: NaN and negative times, then reset. Expected: ignored; reset forgets everything. */
    @Test
    public void badTimesAreIgnoredAndResetForgets() {
        LoopTimes t = LoopTimes.standard();
        t.add(Double.NaN);
        t.add(-1);
        assertEquals(0, t.count());
        t.add(3);
        t.add(7);
        assertEquals(2, t.count());
        t.reset();
        assertEquals(0, t.count());
        assertEquals(0, t.max(), 0);
        assertTrue(Double.isNaN(t.median()));
    }

    // ------------------------------------------------------------------------------------------------ DsLinkStats

    /** Situation: 10 s, DS connected, a stick held moving (a new packet every 50 ms). Expected: 100% up, no loss, gaps about 50 ms. */
    @Test
    public void aHealthyLinkWithAStickMoving() {
        DsLinkStats d = new DsLinkStats(IDLE_SEC);
        d.start(0, true, 0, 0);
        long stamp = 0;
        for (int i = 1; i <= 2000; i++) {           // looks every 5 ms
            double t = i * 0.005;
            if (i % 10 == 0) {
                stamp += 50;                        // DS uptime of the change (ms)
            }
            d.sample(t, true, stamp, 0);
        }
        assertEquals(1.0, d.upFraction(), 1e-9);
        assertEquals(0, d.losses());
        assertEquals("", d.problem(10));
        assertEquals(200, d.padUpdates());
        assertEquals(199, d.padGapsMs().count());   // the first packet has no gap before it
        assertEquals(50.0, d.padGapsMs().median(), BIN_MS + 0.01);
        assertEquals(50.0, d.padGapsMs().max(), 0.01);
        assertEquals(0, d.idleStretches());
        assertTrue(d.up());
    }

    /** Situation: the driver rests 5 s between two moves. Expected: one idle stretch, not timed as a 5 s link gap. */
    @Test
    public void aRestingDriverIsNotALinkGap() {
        DsLinkStats d = new DsLinkStats(IDLE_SEC);
        d.start(0, true, 7, 0);
        d.sample(0.1, true, 7, 0);                  // the baseline stamp is not an update
        assertEquals(0, d.padUpdates());
        d.sample(1.0, true, 8, 0);
        d.sample(1.05, true, 9, 0);
        d.sample(6.05, true, 10, 0);                // 5 s rest
        d.sample(6.10, true, 10, 11);               // gamepad 2 moves
        assertEquals(4, d.padUpdates());
        assertEquals(1, d.idleStretches());
        assertEquals(2, d.padGapsMs().count());
        assertEquals(50.0, d.padGapsMs().max(), 0.01);
    }

    /** Situation: the DS link drops at 4 s and comes back at 6.5 s. Expected: 1 loss of 2.5 s, up 75% over 10 s, a FAIL text. */
    @Test
    public void aLostLinkIsCountedAndTimed() {
        DsLinkStats d = new DsLinkStats(IDLE_SEC);
        d.start(0, true, 0, 0);
        for (int i = 1; i <= 1000; i++) {
            double t = i * 0.01;
            d.sample(t, t < 4.0 - EPS || t >= 6.5 - EPS, 0, 0);
        }
        assertEquals(1, d.losses());
        assertEquals(2.5, d.longestLossSec(10), 0.011);
        assertEquals(0.75, d.upFraction(), 0.002);
        assertTrue(d.problem(10), d.problem(10).startsWith("lost 1x (longest 2.5"));
        assertTrue(d.describe(10), d.describe(10).startsWith("peer up 75."));
    }

    /** Situation: the link drops and is still down at STOP. Expected: the open loss counts and is timed up to now. */
    @Test
    public void aLossStillOpenAtStopIsTimedToNow() {
        DsLinkStats d = new DsLinkStats(IDLE_SEC);
        d.start(0, true, 0, 0);
        d.sample(1.0, true, 0, 0);
        d.sample(2.0, false, 0, 0);
        assertFalse(d.up());
        assertEquals(1, d.losses());
        assertEquals(1.5, d.longestLossSec(3.5), EPS);
        assertTrue(d.describe(3.5), d.describe(3.5).startsWith("peer DOWN"));
    }

    /** Situation: samples before start, and a clock that goes back. Expected: both ignored. */
    @Test
    public void samplesBeforeStartOrBackInTimeAreIgnored() {
        DsLinkStats d = new DsLinkStats(IDLE_SEC);
        d.sample(1.0, false, 5, 5);
        d.start(2.0, true, 0, 0);
        d.sample(1.5, false, 9, 9);
        assertEquals(0, d.losses());
        assertEquals(0, d.padUpdates());
        assertEquals(1.0, d.upFraction(), 0);
    }
}
