package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link LoopTimes} (median, p95, max of the OpMode loop period).
 */
public class LoopTimesTest {
    /** Bin width of LoopTimes.standard() (ms): a percentile may be this much too high. */
    private static final double BIN_MS = 0.25;
    /** Rounding allowance (s). */
    private static final double EPS = 1e-6;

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
}
