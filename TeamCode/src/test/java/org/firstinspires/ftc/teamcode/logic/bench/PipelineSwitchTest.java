package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests the plain-Java parts of "Bench: Pipeline Switch": {@link SwitchStats} (min, median, p90, p95, max, timeouts and the
 * PASS rule), {@link PipelineSettle} (one switch: time and new frames until the new pipeline shows), {@link MeanStd} and
 * {@link PoseRecord} (the pose check: distance error vs the tape, and how far the robot poses move), and {@link Ll1Guard}.
 */
public class PipelineSwitchTest {
    /** Rounding allowance. */
    private static final double EPS = 1e-9;
    /** PASS limit of the p95 (ms), as PASS_P95_MS. */
    private static final double PASS_P95_MS = 150.0;
    private static final int BALL = 1;
    private static final int TAG = 0;

    // ------------------------------------------------------------------------------------------------ Ll1Guard

    /** Situation: each camera, with and without a change, allowed or not. Expected: only a change to LL #1 without the OK is refused. */
    @Test
    public void ll1IsNeverChangedWithoutTheSetting() {
        assertFalse(Ll1Guard.refusal(1, true, false).isEmpty());
        assertEquals("", Ll1Guard.refusal(1, false, false));   // POSE / REAR on the match tag pipeline
        assertEquals("", Ll1Guard.refusal(1, true, true));     // a mentor allowed it
        assertEquals("", Ll1Guard.refusal(2, true, false));    // LL #2 may be changed
    }

    // ------------------------------------------------------------------------------------------------ SwitchStats

    /** Situation: nothing measured. Expected: NaN numbers, "-" on screen, and the run cannot pass. */
    @Test
    public void emptyStatsSayNoValues() {
        SwitchStats s = new SwitchStats();
        assertEquals(0, s.count());
        assertTrue(Double.isNaN(s.median()));
        assertTrue(Double.isNaN(s.first()));
        assertEquals("-", s.shortText());
        assertEquals("no values  timeouts 0  fails 0", s.describe("ms"));
        assertEquals("no switch measured", s.problem(PASS_P95_MS));
    }

    /** Situation: 1, 2, ..., 100 ms in a mixed order. Expected: exact nearest-rank percentiles, first = the first value added. */
    @Test
    public void percentilesOfOneToHundredAreExact() {
        SwitchStats s = new SwitchStats();
        for (int i = 0; i < 100; i++) {
            s.add((i * 37) % 100 + 1);   // 1..100, each once, starting with 1
        }
        s.add(Double.NaN);               // ignored
        assertEquals(100, s.count());
        assertEquals(1.0, s.min(), EPS);
        assertEquals(50.0, s.median(), EPS);
        assertEquals(90.0, s.p90(), EPS);
        assertEquals(95.0, s.p95(), EPS);
        assertEquals(100.0, s.max(), EPS);
        assertEquals(1.0, s.first(), EPS);
        assertEquals("50/90/100", s.shortText());
        assertEquals("n 100  min 1.0  med 50.0  p90 90.0  p95 95.0  max 100.0 ms  first 1.0  timeouts 0  fails 0", s.describe("ms"));
        assertEquals("", s.problem(PASS_P95_MS));
    }

    /** Situation: a cold first switch (400 ms) among 19 quick ones (80 ms). Expected: p95 stays 80, max and first show the cold one. */
    @Test
    public void oneColdStartShowsInMaxAndFirstNotInP95() {
        SwitchStats s = new SwitchStats();
        s.add(400.0);
        for (int i = 0; i < 19; i++) {
            s.add(80.0);
        }
        assertEquals(80.0, s.p95(), EPS);
        assertEquals(400.0, s.max(), EPS);
        assertEquals(400.0, s.first(), EPS);
        assertEquals("", s.problem(PASS_P95_MS));
    }

    /** Situation: a slow p95, one timeout and one failure. Expected: all three named in the FAIL reason. */
    @Test
    public void slowSwitchesTimeoutsAndFailuresFail() {
        SwitchStats s = new SwitchStats();
        for (int i = 0; i < 10; i++) {
            s.add(180.0);
        }
        s.timeout();
        s.failure();
        assertEquals(1, s.timeouts());
        assertEquals(1, s.failures());
        assertEquals(10, s.count());   // timeouts and failures are not values
        assertEquals("1 timeout, 1 failed, p95 180 ms > 150", s.problem(PASS_P95_MS));
        s.timeout();
        assertTrue(s.problem(PASS_P95_MS).startsWith("2 timeouts"));
    }

    // ------------------------------------------------------------------------------------------------ PipelineSettle

    /** Situation: repeats of the old frame, two new frames of the old pipeline, then the new one. Expected: 3 new frames, 2 lost. */
    @Test
    public void settlesOnTheFirstNewFrameOfTheTarget() {
        PipelineSettle w = new PipelineSettle(BALL, 100.0);
        assertFalse(w.sample(5, 100.0, TAG));      // the same frame as before the request: not new
        assertFalse(w.sample(20, 101.0, TAG));     // new, still the tag pipeline
        assertFalse(w.sample(25, 101.0, TAG));     // repeat
        assertFalse(w.sample(50, 102.0, TAG));
        assertTrue(w.sample(80, 103.0, BALL));
        assertTrue(w.settled());
        assertEquals(80.0, w.settledMs(), EPS);
        assertEquals(3, w.newFrames());
        assertEquals(2, w.oldPipelineFrames());
        assertTrue(w.sample(90, 104.0, TAG));      // after settling nothing changes
        assertEquals(80.0, w.settledMs(), EPS);
        assertEquals(3, w.newFrames());
        assertEquals(BALL, w.target());
    }

    /**
     * Situation: a switch to pipeline 0 while the SDK still holds its empty result (pipeline 0 by default, the same key each time).
     * Expected: the repeats never settle it; only a new frame does.
     */
    @Test
    public void theRepeatedEmptyResultNeverSettlesASwitchToPipelineZero() {
        PipelineSettle w = new PipelineSettle(TAG, 7.0);
        for (int i = 0; i < 10; i++) {
            assertFalse(w.sample(i, 7.0, TAG));
        }
        assertFalse(w.sample(11, Double.NaN, TAG));   // no result: ignored
        assertEquals(0, w.newFrames());
        assertTrue(Double.isNaN(w.settledMs()));
        assertEquals(0, w.oldPipelineFrames());
        assertTrue(w.sample(12, 8.0, TAG));
        assertEquals(1, w.newFrames());
        assertEquals(0, w.oldPipelineFrames());
    }

    /** Situation: no frame before the request (NaN baseline). Expected: the first frame counts as new. */
    @Test
    public void aMissingBaselineCountsTheFirstFrame() {
        PipelineSettle w = new PipelineSettle(BALL, Double.NaN);
        assertTrue(w.sample(30, 1.0, BALL));
        assertEquals(1, w.newFrames());
    }

    // ------------------------------------------------------------------------------------------------ MeanStd, PoseRecord

    /** Situation: 2, 4, 4, 4, 5, 5, 7, 9. Expected: mean 5, sample sd sqrt(32/7); one value sd 0; none NaN. */
    @Test
    public void meanAndSampleStd() {
        MeanStd m = new MeanStd();
        assertTrue(Double.isNaN(m.mean()));
        assertTrue(Double.isNaN(m.std()));
        m.add(2);
        assertEquals(0.0, m.std(), EPS);
        for (double v : new double[]{4, 4, 4, 5, 5, 7, 9}) {
            m.add(v);
        }
        m.add(Double.NaN);
        assertEquals(8, m.count());
        assertEquals(5.0, m.mean(), EPS);
        assertEquals(Math.sqrt(32.0 / 7.0), m.std(), EPS);
    }

    /** Situation: tag 31 at tape 2 m read as 1.990 and 1.996 m; a frame of tag 32 too. Expected: err -7 mm, tag 32 left out. */
    @Test
    public void poseRecordFollowsTheFirstTagAndGivesTheErrorInMm() {
        PoseRecord r = new PoseRecord(2.0);
        assertEquals(-1, r.tagId());
        assertTrue(r.add(31, 1.990, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN));
        assertFalse(r.add(32, 3.0, 0, 0, 0, 0, 0));
        assertTrue(r.add(31, 1.996, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN));
        assertEquals(31, r.tagId());
        assertEquals(2, r.frames());
        assertEquals(1.993, r.distanceM(), EPS);
        assertEquals(-7.0, r.distanceErrorMm(), 1e-6);
        assertEquals(Math.sqrt(0.000018) * 1000.0, r.distanceStdMm(), 1e-6);
        assertEquals(0, r.poseFrames(false));
        assertEquals(0, r.poseFrames(true));
        assertEquals("tape 2.000 m tag 31: 2 frames, dist 1.993 m sd 4.2 mm err -7.0 mm | MT1 none | MT2 none", r.describe());
    }

    /**
     * Situation: the camera moved straight back from 1 m to 2 m. MegaTag2 moved 1.003 m (x and y), MegaTag1 0.990 m, and the
     * 2 m record has no MegaTag1 yaw spread. Expected: move errors +3 mm (MT2) and -10 mm (MT1); NaN when a record has no pose.
     */
    @Test
    public void moveErrorComparesHowFarThePoseMovedWithTheTape() {
        PoseRecord near = new PoseRecord(1.0);
        near.add(31, 1.0, 0.5, 0.2, 10.0, 0.5, 0.2);
        PoseRecord far = new PoseRecord(2.0);
        double mt2Step = 1.003 / Math.sqrt(2.0);
        double mt1Step = 0.990 / Math.sqrt(2.0);
        far.add(31, 2.0, 0.5 + mt1Step, 0.2 + mt1Step, 12.0, 0.5 + mt2Step, 0.2 + mt2Step);
        assertEquals(3.0, PoseRecord.moveErrorMm(near, far, true), 1e-6);
        assertEquals(-10.0, PoseRecord.moveErrorMm(near, far, false), 1e-6);
        assertEquals(3.0, PoseRecord.moveErrorMm(far, near, true), 1e-6);   // either order
        assertEquals(12.0, far.mt1YawDeg(), EPS);
        assertEquals(0.0, far.poseStdMm(true), EPS);

        PoseRecord noMap = new PoseRecord(3.0);
        noMap.add(31, 3.0, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        assertTrue(Double.isNaN(PoseRecord.moveErrorMm(far, noMap, true)));
        assertTrue(Double.isNaN(noMap.poseStdMm(false)));
    }
}
