package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.junit.Test;

/**
 * Tests {@link NewFrameDetector}: is a camera result a NEW picture, and has the camera stopped?
 * A pretend camera sends ts (picture timestamp, may be missing), the hub clock (ms) and the latencies (ms).
 */
public class NewFrameDetectorTest {
    /** Time without a new picture before "stalled", in s. */
    private static final double STALL_SEC = 0.4;
    /** Contradicting replies in a row before the detector gives up on ts. */
    private static final int DISTRUST_AFTER = 3;
    /** Time between two robot loops, in s (100 loops a second). */
    private static final double LOOP_SEC = 0.01;
    /** Control Hub clock at the start of every test, in ms. */
    private static final long HUB_START_MS = 1700000000000L;

    private final NewFrameDetector detector = new NewFrameDetector(STALL_SEC, DISTRUST_AFTER);

    // ------------------------------------------------------------------ the pretend camera

    /** Control Hub reply number seen in robot loop {@code loop}: a new reply every 2 loops (50 per second). */
    private static int reply(int loop) {
        return loop / 2;
    }

    /** Picture number inside reply {@code reply}: a new picture every 50 ms, a reply every 20 ms. */
    private static int picture(int reply) {
        return (reply * 2) / 5;
    }

    /** Hub clock of a reply, in ms: stamped on arrival, 20 ms apart. */
    private static long hubClock(int reply) {
        return HUB_START_MS + reply * 20L;
    }

    /** Capture latency of a picture, in ms; differs from the previous picture. */
    private static double capture(int picture) {
        return 10.0 + 0.1 * (picture % 7);
    }

    /** Targeting latency of a picture, in ms. */
    private static double targeting(int picture) {
        return 5.0 + 0.1 * (picture % 5);
    }

    /** The camera's own timestamp (ts) of a picture, in ms; grows with every picture. */
    private static double tsOf(int picture) {
        return 5000.0 + picture * 50.0;
    }

    /** The detector's verdict for robot loop {@code loop} when the camera sends {@code ts} with a working hub clock and latencies. */
    private NewFrameDetector.Verdict loop(int loop, double ts) {
        int r = reply(loop);
        int p = picture(r);
        return detector.check(loop * LOOP_SEC, ts, hubClock(r), capture(p), targeting(p));
    }

    // ------------------------------------------------------------------ ts works: nothing changes

    /**
     * Situation: ts works and the robot loop is five times faster than the camera.
     * Expected: a new ts is a new frame, a repeat is not; rule is ts; never stalled.
     */
    @Test
    public void whenTsWorksANewTsIsANewFrameAndARepeatIsNot() {
        int newFrames = 0;
        for (int i = 0; i < 1000; i++) {
            int p = picture(reply(i));
            NewFrameDetector.Verdict v = loop(i, tsOf(p));
            assertTrue(v.hasData);
            assertEquals(NewFrameDetector.Rule.TS, v.rule);
            assertFalse("never stalled while pictures keep coming (loop " + i + ")", v.stalled);
            boolean pictureChanged = i == 0 || p != picture(reply(i - 1));
            assertEquals("loop " + i, pictureChanged, v.newFrame);
            if (v.newFrame) {
                newFrames++;
            }
        }
        // 1000 loops = 10 s = 200 pictures
        assertEquals(200, newFrames);
        assertFalse(detector.tsDistrusted());
    }

    /** Situation: the very first result. Expected: a new frame, decided by ts. */
    @Test
    public void theFirstResultIsANewFrame() {
        NewFrameDetector.Verdict v = loop(0, tsOf(0));
        assertTrue(v.hasData);
        assertTrue(v.newFrame);
        assertFalse(v.stalled);
        assertEquals(NewFrameDetector.Rule.TS, v.rule);
    }

    /**
     * Situation: ts works, then the camera freezes while the hub keeps getting replies.
     * Expected: stalled after 0.4 s without a new ts; rule stays ts.
     */
    @Test
    public void aFrozenCameraWhoseTsWorksIsStillCaught() {
        int freezeAt = 100;                                   // loop 100 = 1.0 s
        double frozenTs = tsOf(picture(reply(freezeAt)));
        double frozenCapture = capture(picture(reply(freezeAt)));
        double frozenTargeting = targeting(picture(reply(freezeAt)));
        for (int i = 0; i < freezeAt; i++) {
            loop(i, tsOf(picture(reply(i))));
        }
        boolean sawStall = false;
        for (int i = freezeAt; i < freezeAt + 200; i++) {
            // the hub still receives a reply every 20 ms, but it holds the same old picture
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, frozenTs, hubClock(reply(i)), frozenCapture, frozenTargeting);
            assertEquals(NewFrameDetector.Rule.TS, v.rule);
            assertFalse(v.newFrame && i > freezeAt);
            if (v.stalled) {
                sawStall = true;
                assertTrue("stalled too early at loop " + i, i * LOOP_SEC - freezeAt * LOOP_SEC > STALL_SEC - 0.05);
            }
        }
        assertTrue("a frozen camera must be reported as stalled", sawStall);
        assertFalse(detector.tsDistrusted());
    }

    /**
     * Situation: 20000 random loops with a working ts, also fed to the OLD rule (new if ts changed; stalled after the stall time).
     * Expected: both agree on new frame and stalled at every loop; rule is ts.
     */
    @Test
    public void whenTsWorksTheAnswerIsTheSameAsTheOldRuleInEveryLoop() {
        Random random = new Random(38063);
        double oldLastStamp = Double.NaN;
        double oldLastNewAt = Double.NaN;
        double ts = 7000.0;
        double capture = 10.0;
        double targeting = 5.0;
        long hub = HUB_START_MS;
        int frozenLoopsLeft = 0;
        for (int i = 0; i < 20000; i++) {
            double now = i * LOOP_SEC;
            if (frozenLoopsLeft > 0) {
                frozenLoopsLeft--;                                     // frozen: nothing changes
            } else if (random.nextInt(100) < 30) {
                ts += random.nextInt(10) == 0 ? -40.0 : 50.0;          // new picture (sometimes ts goes backwards: camera restart)
                capture = random.nextInt(4) == 0 ? capture : 10.0 + random.nextInt(30) * 0.1;   // latency changes or repeats
                targeting = random.nextInt(4) == 0 ? targeting : 5.0 + random.nextInt(30) * 0.1;
            } else if (random.nextInt(1000) == 0) {
                frozenLoopsLeft = 100 + random.nextInt(200);           // a freeze of 1 to 3 seconds
            }
            hub += random.nextInt(2) == 0 ? 0 : 20;                    // hub clock may or may not move; ts decides

            boolean oldNew = Double.isNaN(oldLastStamp) || ts != oldLastStamp;
            if (oldNew) {
                oldLastStamp = ts;
                oldLastNewAt = now;
            }
            boolean oldStalled = !oldNew && now - oldLastNewAt > STALL_SEC;

            NewFrameDetector.Verdict v = detector.check(now, ts, hub, capture, targeting);
            assertEquals("new frame, loop " + i, oldNew, v.newFrame);
            assertEquals("stalled, loop " + i, oldStalled, v.stalled);
            assertEquals("rule, loop " + i, NewFrameDetector.Rule.TS, v.rule);
        }
        assertFalse(detector.tsDistrusted());
    }

    // ------------------------------------------------------------------ nothing from the camera yet

    /**
     * Situation: empty result (ts 0.0, both latencies 0.0).
     * Expected: no data, not new, not stalled, NO_DATA; the first real result is still new.
     */
    @Test
    public void anEmptyResultHasNoDataAndChangesNothing() {
        for (int i = 0; i < 100; i++) {
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, 0.0, HUB_START_MS, 0.0, 0.0);
            assertFalse(v.hasData);
            assertFalse(v.newFrame);
            assertFalse("an empty result is NO_RESULT, not STALLED", v.stalled);
            assertEquals(NewFrameDetector.Rule.NO_DATA, v.rule);
        }
        NewFrameDetector.Verdict first = detector.check(1.0, tsOf(0), HUB_START_MS + 5, capture(0), targeting(0));
        assertTrue(first.hasData);
        assertTrue(first.newFrame);
    }

    // ------------------------------------------------------------------ ts is missing

    /**
     * Situation: no ts (SDK says 0.0) but latencies arrive with every reply.
     * Expected: a new reply is a new frame, a repeat is not; hub clock rule; never stalled.
     */
    @Test
    public void whenTsIsMissingTheHubClockDecides() {
        int newFrames = 0;
        for (int i = 0; i < 1000; i++) {
            NewFrameDetector.Verdict v = loop(i, 0.0);
            assertTrue("loop " + i, v.hasData);
            assertEquals(NewFrameDetector.Rule.HUB_CLOCK_TS_MISSING, v.rule);
            assertFalse(v.stalled);
            assertEquals("a reply every 2 loops, a new frame exactly when a new reply arrived (loop " + i + ")", i % 2 == 0, v.newFrame);
            if (v.newFrame) {
                newFrames++;
            }
        }
        assertEquals(500, newFrames);
        assertFalse("ts was never there, so it was never 'given up on'", detector.tsDistrusted());
    }

    /** Situation: ts missing, no tag in view, flat latencies for two seconds. Expected: every reply is a new frame, nothing is stalled. */
    @Test
    public void whenTsIsMissingFlatLatencyIsNotAStall() {
        for (int i = 0; i < 200; i++) {
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, 0.0, hubClock(reply(i)), 11.0, 6.0);
            assertFalse("loop " + i, v.stalled);
            assertEquals(i % 2 == 0, v.newFrame);
        }
    }

    /**
     * Situation: ts is missing and the replies stop after one second.
     * Expected: not stalled up to 0.4 s after the last reply, stalled after that.
     */
    @Test
    public void whenTsIsMissingAndTheRepliesStopItStallsAfterTheStallTime() {
        int lastReplyLoop = 100;
        for (int i = 0; i <= lastReplyLoop; i++) {
            loop(i, 0.0);
        }
        for (int i = lastReplyLoop + 1; i < lastReplyLoop + 100; i++) {
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, 0.0, hubClock(reply(lastReplyLoop)),
                    capture(picture(reply(lastReplyLoop))), targeting(picture(reply(lastReplyLoop))));
            assertFalse(v.newFrame);
            double silentSec = (i - lastReplyLoop) * LOOP_SEC;
            // skip the loop exactly at the stall time (rounding could tip it either way)
            if (silentSec < STALL_SEC - LOOP_SEC / 2) {
                assertFalse("silent for only " + silentSec + " s", v.stalled);
            } else if (silentSec > STALL_SEC + LOOP_SEC / 2) {
                assertTrue("silent for " + silentSec + " s", v.stalled);
            }
        }
    }

    /**
     * Situation: ts missing; hub asks 50 times a second, camera makes 20 pictures a second.
     * Expected: every reply counts as a frame, even when it repeats a picture (the hub clock cannot tell).
     */
    @Test
    public void inHubClockModeARepeatedPictureStillCountsAsAFrame() {
        int newFrames = 0;
        for (int i = 0; i < 1000; i++) {
            if (loop(i, 0.0).newFrame) {
                newFrames++;
            }
        }
        assertEquals("500 replies in 10 s, although the camera made only 200 pictures", 500, newFrames);
    }

    // ------------------------------------------------------------------ ts only changes when a tag is in view

    /**
     * Situation: ts changes only while a tag is in view (first two seconds); latencies still change later.
     * Expected: gives up on ts within a few pictures, never stalled.
     */
    @Test
    public void aTsThatOnlyChangesWithATagIsGivenUpOn() {
        int tagLeavesAt = 200;                                // 2.0 s
        double lastTs = tsOf(picture(reply(tagLeavesAt - 1)));
        int switchedAt = -1;
        for (int i = 0; i < 800; i++) {
            double ts = i < tagLeavesAt ? tsOf(picture(reply(i))) : lastTs;
            NewFrameDetector.Verdict v = loop(i, ts);
            assertTrue(v.hasData);
            assertFalse("stalled at loop " + i, v.stalled);
            if (v.rule == NewFrameDetector.Rule.HUB_CLOCK_TS_STUCK && switchedAt < 0) {
                switchedAt = i;
            }
            if (i < tagLeavesAt) {
                assertEquals("while ts works the rule is ts (loop " + i + ")", NewFrameDetector.Rule.TS, v.rule);
            }
        }
        assertTrue("the detector must give up on ts", switchedAt >= 0);
        assertTrue("it gives up after the tag left, at loop " + switchedAt, switchedAt >= tagLeavesAt);
        assertTrue("and well before the stall time (loop " + switchedAt + ")", (switchedAt - tagLeavesAt) * LOOP_SEC < STALL_SEC / 2);
        assertTrue(detector.tsDistrusted());
        // after the switch every reply counts as a frame again
        assertTrue(loop(800, lastTs).newFrame);
    }

    /**
     * Situation: ts stuck at one non-zero value while latencies change.
     * Expected: the detector gives up on ts; every reply is a new frame; never stalled.
     */
    @Test
    public void aConstantNonZeroTsIsGivenUpOnToo() {
        int stuckFrames = 0;
        for (int i = 0; i < 500; i++) {
            NewFrameDetector.Verdict v = loop(i, 123.0);
            assertFalse("loop " + i, v.stalled);
            if (v.rule == NewFrameDetector.Rule.HUB_CLOCK_TS_STUCK && v.newFrame) {
                stuckFrames++;
            }
        }
        assertTrue(detector.tsDistrusted());
        assertTrue("replies counted as frames once ts was given up on: " + stuckFrames, stuckFrames > 200);
    }

    /**
     * Situation: ts and latencies both stay the same while replies keep coming.
     * Expected: ts is not given up on, rule stays ts, the repeat is not new.
     */
    @Test
    public void repeatsOfTheSamePictureDoNotMakeTheDetectorDistrustTs() {
        for (int i = 0; i < 300; i++) {
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, 777.0, hubClock(reply(i)), 11.0, 6.0);
            assertEquals(NewFrameDetector.Rule.TS, v.rule);
            assertEquals("only the first result is new (loop " + i + ")", i == 0, v.newFrame);
        }
        assertFalse(detector.tsDistrusted());
    }

    /**
     * Situation: ts works, but now and then two results in a row show a new latency with the same ts.
     * Expected: ts is never given up on.
     */
    @Test
    public void rareOddResultsDoNotMakeTheDetectorDistrustTs() {
        double ts = 9000.0;
        for (int round = 0; round < 500; round++) {
            // two results with a new latency, same ts
            detector.check(round * 3 * LOOP_SEC, ts, HUB_START_MS + round * 60L, 10.0 + (round % 7) * 0.1, 5.0);
            detector.check(round * 3 * LOOP_SEC + LOOP_SEC, ts, HUB_START_MS + round * 60L + 20L, 11.0 + (round % 7) * 0.1, 5.5);
            // then ts moves
            ts += 50.0;
            detector.check(round * 3 * LOOP_SEC + 2 * LOOP_SEC, ts, HUB_START_MS + round * 60L + 40L, 12.0 + (round % 7) * 0.1, 5.0);
        }
        assertFalse(detector.tsDistrusted());
    }

    /**
     * Situation: ts stays while latency changes, result after result.
     * Expected: still ts after {@code DISTRUST_AFTER - 1} results; the {@code DISTRUST_AFTER}th switches.
     */
    @Test
    public void tsIsGivenUpOnAfterExactlyTheConfiguredNumberOfContradictions() {
        detector.check(0.00, 500.0, HUB_START_MS, 10.0, 5.0);
        for (int k = 1; k < DISTRUST_AFTER; k++) {
            NewFrameDetector.Verdict v = detector.check(k * 0.05, 500.0, HUB_START_MS + k * 50L, 10.0 + k, 5.0);
            assertEquals("contradiction number " + k, NewFrameDetector.Rule.TS, v.rule);
            assertFalse(v.newFrame);
        }
        NewFrameDetector.Verdict v = detector.check(DISTRUST_AFTER * 0.05, 500.0, HUB_START_MS + DISTRUST_AFTER * 50L, 10.0 + DISTRUST_AFTER, 5.0);
        assertEquals(NewFrameDetector.Rule.HUB_CLOCK_TS_STUCK, v.rule);
        assertTrue("the result that caused the switch is a new frame by the hub clock", v.newFrame);
    }

    /**
     * Situation: ts was given up on, then moves again.
     * Expected: the detector keeps using the hub clock (decided once, so the rule does not flip).
     */
    @Test
    public void onceTsIsGivenUpOnTheHubClockStaysInCharge() {
        for (int i = 0; i < 100; i++) {
            loop(i, 123.0);
        }
        assertTrue(detector.tsDistrusted());
        for (int i = 100; i < 200; i++) {
            NewFrameDetector.Verdict v = loop(i, tsOf(picture(reply(i))));
            assertEquals(NewFrameDetector.Rule.HUB_CLOCK_TS_STUCK, v.rule);
            assertFalse(v.stalled);
        }
    }

    // ------------------------------------------------------------------ odd moments

    /**
     * Situation: ts works but one single result has ts missing (0.0).
     * Expected: that result uses the hub clock; the next one is back to ts; ts is not given up on.
     */
    @Test
    public void aSingleMissingTsDoesNotDisturbTheTsRule() {
        for (int i = 0; i < 50; i++) {
            loop(i, tsOf(picture(reply(i))));
        }
        NewFrameDetector.Verdict odd = loop(50, 0.0);
        assertTrue(odd.hasData);
        assertEquals(NewFrameDetector.Rule.HUB_CLOCK_TS_MISSING, odd.rule);
        assertFalse(odd.stalled);
        for (int i = 51; i < 150; i++) {
            NewFrameDetector.Verdict v = loop(i, tsOf(picture(reply(i))));
            assertEquals(NewFrameDetector.Rule.TS, v.rule);
            assertFalse(v.stalled);
        }
        assertFalse(detector.tsDistrusted());
    }

    // ------------------------------------------------------------------ what the Diagnostic shows

    /**
     * Situation: Diagnostic text for a working and a missing ts.
     * Expected: it names the raw ts (or says missing), the hub clock and the rule.
     */
    @Test
    public void theDiagnosticTextNamesTheTsTheHubClockAndTheRule() {
        NewFrameDetector.Verdict working = detector.check(0.0, 5123.456, HUB_START_MS, 11.0, 6.0);
        String a = working.describe();
        assertTrue(a, a.contains("ts=5123.456"));
        assertTrue(a, a.contains("hub=" + HUB_START_MS + " ms"));
        assertTrue(a, a.contains("rule: ts"));

        NewFrameDetector other = new NewFrameDetector(STALL_SEC, DISTRUST_AFTER);
        String b = other.check(0.0, 0.0, HUB_START_MS, 11.0, 6.0).describe();
        assertTrue(b, b.contains("ts=0 (missing)"));
        assertTrue(b, b.contains("hub clock (ts is missing)"));

        String c = new NewFrameDetector(STALL_SEC, DISTRUST_AFTER).check(0.0, 0.0, HUB_START_MS, 0.0, 0.0).describe();
        assertTrue(c, c.contains("none"));
    }
}
