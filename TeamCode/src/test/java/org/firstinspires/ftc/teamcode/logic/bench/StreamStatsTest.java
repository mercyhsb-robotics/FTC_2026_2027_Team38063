package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link StreamStats} and {@link StreamVerdict}: a pretend camera makes a new frame every 20 ms (50 Hz) and the bench
 * looks at it every 5 ms (200 Hz), with gaps and disconnects put in on purpose.
 */
public class StreamStatsTest {
    /** Dropout time (s), as DROPOUT_MS 250. */
    private static final double DROPOUT_SEC = 0.25;
    /** Time between two looks (s): 200 Hz. */
    private static final double SAMPLE_SEC = 0.005;
    /** Time between two new frames (s): 50 Hz. */
    private static final double FRAME_SEC = 0.02;
    /** Rounding allowance for times (s). */
    private static final double EPS = 1e-6;

    /** Looks at the pretend camera from t0 to t1 (s): frame key = frame number, unless frozen (no new frames) at that time. */
    private static void run(StreamStats s, double t0, double t1, boolean connected, boolean frozen, double frozenKey) {
        for (double t = t0; t < t1 - EPS; t += SAMPLE_SEC) {
            double key = frozen ? frozenKey : Math.floor(t / FRAME_SEC + EPS);
            s.sample(t, connected, key);
        }
    }

    /** Situation: 10 s of a healthy 50 Hz stream. Expected: about 500 frames, 50 Hz, no dropouts, short gaps, always connected. */
    @Test
    public void aHealthyStreamHasNoDropouts() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.start(0);
        run(s, 0, 10, true, false, 0);
        s.finish(10);
        assertEquals(500, s.frames(), 1);
        assertEquals(50.0, s.rateHz(10), 0.2);
        assertEquals(0, s.dropouts(10));
        assertTrue("longest gap " + s.longestGapSec(10), s.longestGapSec(10) < FRAME_SEC + SAMPLE_SEC + EPS);
        assertEquals(1.0, s.connectedFraction(), 1e-9);
        assertEquals("PASS", StreamVerdict.verdict(new String[]{"LL1"}, new String[]{StreamVerdict.problem(s, 10, 0.999, 0)}));
    }

    /** Situation: the frame key freezes for 0.5 s in the middle (camera stalls; link up). Expected: one dropout, longest gap ~0.5 s. */
    @Test
    public void aFrozenKeyIsOneDropout() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.start(0);
        run(s, 0, 2, true, false, 0);
        double lastKey = Math.floor((2 - SAMPLE_SEC) / FRAME_SEC + EPS);
        run(s, 2, 2.5, true, true, lastKey);
        run(s, 2.5, 4, true, false, 0);
        s.finish(4);
        assertEquals(1, s.dropouts(4));
        assertEquals(0.5, s.longestGapSec(4), FRAME_SEC + SAMPLE_SEC);
        String p = StreamVerdict.problem(s, 4, 0.999, 0);
        assertEquals("1 dropouts (limit 0)", p);
        assertEquals("", StreamVerdict.problem(s, 4, 0.999, 1));
    }

    /** Situation: a short freeze (0.2 s, below the dropout time). Expected: no dropout, but it is the longest gap. */
    @Test
    public void aShortFreezeIsNotADropout() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.start(0);
        run(s, 0, 1, true, false, 0);
        run(s, 1, 1.2, true, true, Math.floor((1 - SAMPLE_SEC) / FRAME_SEC + EPS));
        run(s, 1.2, 2, true, false, 0);
        s.finish(2);
        assertEquals(0, s.dropouts(2));
        assertEquals(0.2, s.longestGapSec(2), FRAME_SEC + SAMPLE_SEC);
    }

    /** Situation: the link says NOT connected for 1 s of 10 (and no new frames then). Expected: 90 % connected, FAIL names it. */
    @Test
    public void connectedShareCountsTime() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.start(0);
        run(s, 0, 5, true, false, 0);
        run(s, 5, 6, false, true, Double.NaN);   // no result while disconnected
        run(s, 6, 10, true, false, 0);
        s.finish(10);
        assertEquals(0.9, s.connectedFraction(), 0.002);
        assertEquals(1, s.dropouts(10));
        String verdict = StreamVerdict.verdict(new String[]{"LL1", "LL2"},
                new String[]{"", StreamVerdict.problem(s, 10, 0.5, 1)});
        assertEquals("PASS", verdict);
        String fail = StreamVerdict.problem(s, 10, 0.999, 1);
        assertTrue(fail, fail.startsWith("connected 90."));
    }

    /** Situation: the stream stops for good 1 s before the end. Expected: the open gap counts live and at the finish. */
    @Test
    public void anOpenGapAtTheEndCounts() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.start(0);
        run(s, 0, 3, true, false, 0);
        double key = Math.floor((3 - SAMPLE_SEC) / FRAME_SEC + EPS);
        run(s, 3, 4, true, true, key);
        assertEquals("live: in a too-long gap now", 1, s.dropouts(4));
        assertEquals(1.0, s.currentGapSec(4), FRAME_SEC + SAMPLE_SEC);
        s.finish(4);
        assertEquals(1, s.dropouts(4));
        assertEquals(0, s.currentGapSec(4), 0);
        assertEquals(1.0, s.longestGapSec(4), FRAME_SEC + SAMPLE_SEC);
    }

    /** Situation: samples before start, after finish, and with no result (NaN). Expected: all ignored; no frames = FAIL "no frames". */
    @Test
    public void samplesOutsideTheRunAndEmptyResultsAreIgnored() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.sample(0, true, 1);
        assertEquals(0, s.samples());
        s.start(1);
        assertTrue(s.running());
        s.sample(1.1, true, Double.NaN);
        s.sample(1.2, true, Double.NaN);
        assertEquals(0, s.frames());
        assertEquals("no frames", StreamVerdict.problem(s, 1.2, 0.999, 0));
        s.finish(2);
        assertFalse(s.running());
        assertTrue(s.finished());
        s.sample(3, true, 7);
        assertEquals(0, s.frames());
        assertEquals(1.0, s.elapsedSec(5), 1e-9);
        assertEquals("not reached", StreamVerdict.problem(null, 2, 0.999, 0));
    }

    /** Situation: start() again after a run. Expected: everything counts from zero. */
    @Test
    public void startResets() {
        StreamStats s = new StreamStats(DROPOUT_SEC);
        s.start(0);
        run(s, 0, 1, true, false, 0);
        s.start(10);
        assertEquals(0, s.frames());
        assertEquals(0, s.samples());
        assertEquals(0, s.dropouts(10));
        s.sample(10.01, true, 5);
        assertEquals(1, s.frames());
        assertTrue(s.describe(10.02), s.describe(10.02).startsWith("frames 1, "));
    }

    /** Situation: two streams fail. Expected: FAIL lists both, in order, with their problems. */
    @Test
    public void verdictListsEveryFailingStream() {
        assertEquals("FAIL: LL1 no frames; LL2 not reached",
                StreamVerdict.verdict(new String[]{"LL1", "LL2"}, new String[]{"no frames", "not reached"}));
        assertEquals("FAIL: LL2 3 dropouts (limit 0)",
                StreamVerdict.verdict(new String[]{"LL1", "LL2"}, new String[]{"", "3 dropouts (limit 0)"}));
    }
}
