package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.junit.Test;

/**
 * Checks {@link NewFrameDetector}, the small rule that decides "is this camera result a NEW picture?" and "has the camera stopped sending
 * pictures?". It is the heart of the Frame line in the Limelight Diagnostic (OK, NO_RESULT or STALLED).
 *
 * <p>How it works: there is no camera. Each test is a tiny pretend camera that hands the detector the same four numbers
 * {@code LimelightVision} reads from a real result (the camera's timestamp {@code ts}, the Control Hub's clock, and the camera's capture and
 * targeting latency), once per robot loop, and then checks the answer. The pretend robot loop runs at 100 loops a second, the Control Hub
 * receives a new reply from the camera 50 times a second and the camera makes 20 pictures a second (about what the real Limelight does at
 * full resolution), so several replies carry the same picture, just like on the robot.
 *
 * <p>Run it with {@code ./gradlew :TeamCode:testDebugUnitTest} (add {@code --tests "*NewFrameDetectorTest"} to run only this class).
 *
 * <p>Words used in this file:
 * <ul>
 *   <li><b>ts:</b> the camera's own timestamp for a picture. It is a legacy field: it may be missing (the SDK then says 0.0) or may only
 *       change when a tag is in view.</li>
 *   <li><b>Hub clock:</b> the Control Hub's clock when it received a reply from the camera. It changes with every reply, whatever the
 *       camera sees.</li>
 *   <li><b>Latency:</b> how long the camera took to take a picture ("capture") and to look for tags in it ("targeting"), in milliseconds.
 *       They differ a little from picture to picture, so a changed latency proves a different picture.</li>
 *   <li><b>Stalled:</b> no new picture for longer than the stall time (0.4 s here, like {@code Vision.FRAME_STALL_MS}).</li>
 * </ul>
 */
public class NewFrameDetectorTest {
    /** The stall time used by the tests, in seconds (the shipped Vision.FRAME_STALL_MS is 400 ms). */
    private static final double STALL_SEC = 0.4;
    /** How many contradicting replies in a row make the detector give up on ts (the shipped value is 3). */
    private static final int DISTRUST_AFTER = 3;
    /** Time between two robot loops: 100 loops a second. */
    private static final double LOOP_SEC = 0.01;
    /** The Control Hub's clock at the start of every test, in milliseconds (a believable "milliseconds since 1970"). */
    private static final long HUB_START_MS = 1700000000000L;

    private final NewFrameDetector detector = new NewFrameDetector(STALL_SEC, DISTRUST_AFTER);

    // ------------------------------------------------------------------ the pretend camera

    /** The number of the Control Hub reply the robot sees in loop {@code loop}: a new reply arrives every 2 loops (50 per second). */
    private static int reply(int loop) {
        return loop / 2;
    }

    /** The number of the picture inside reply {@code reply}: a new picture every 50 ms (20 per second), a reply every 20 ms. */
    private static int picture(int reply) {
        return (reply * 2) / 5;
    }

    /** The hub clock of a reply: the hub stamps each reply when it arrives, 20 ms apart. */
    private static long hubClock(int reply) {
        return HUB_START_MS + reply * 20L;
    }

    /** The capture latency of a picture. It differs from the one of the previous picture, as a real camera's usually does. */
    private static double capture(int picture) {
        return 10.0 + 0.1 * (picture % 7);
    }

    /** The targeting latency of a picture. */
    private static double targeting(int picture) {
        return 5.0 + 0.1 * (picture % 5);
    }

    /** The camera's own timestamp of a picture, in milliseconds: it grows with every picture. */
    private static double tsOf(int picture) {
        return 5000.0 + picture * 50.0;
    }

    /** The detector's verdict for robot loop {@code loop} when the camera sends {@code ts}, a working hub clock and the latency of its picture. */
    private NewFrameDetector.Verdict loop(int loop, double ts) {
        int r = reply(loop);
        int p = picture(r);
        return detector.check(loop * LOOP_SEC, ts, hubClock(r), capture(p), targeting(p));
    }

    // ------------------------------------------------------------------ ts works: nothing changes

    /**
     * Situation: ts works (a new value for every picture), and the robot loop runs five times faster than the camera.
     * Expected: the loop that brings a new ts is a new frame, the loops that repeat it are not, the rule is "ts", and nothing is ever stalled.
     * Why: this is how the code behaved before the detector existed. It must stay exactly this when ts works.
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

    /**
     * Situation: the very first result the detector ever sees.
     * Expected: it is a new frame, decided by ts.
     * Why: the old code treated the first timestamp as new too, and the logic counts that first picture.
     */
    @Test
    public void theFirstResultIsANewFrame() {
        NewFrameDetector.Verdict v = loop(0, tsOf(0));
        assertTrue(v.hasData);
        assertTrue(v.newFrame);
        assertFalse(v.stalled);
        assertEquals(NewFrameDetector.Rule.TS, v.rule);
    }

    /**
     * Situation: ts works but the camera freezes after one second: ts, latency and everything else repeat, while the Control Hub keeps
     * receiving (identical) replies.
     * Expected: after 0.4 s without a new ts the verdict is stalled, the rule is still "ts" and ts is not given up on.
     * Why: with a working ts a frozen camera must still be caught. The hub clock keeps ticking even for a frozen camera, so the new fallback
     * must not hide a freeze when ts is fine.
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
                // 0.4 s after the last new picture, which arrived at the start of the freeze
                assertTrue("stalled too early at loop " + i, i * LOOP_SEC - freezeAt * LOOP_SEC > STALL_SEC - 0.05);
            }
        }
        assertTrue("a frozen camera must be reported as stalled", sawStall);
        assertFalse(detector.tsDistrusted());
    }

    /**
     * Situation: the pretend camera is run for 20000 loops with a random mixture of busy periods, repeated results and a long freeze, always
     * with a working ts. The same numbers are also given to the OLD rule, written out below exactly as LimelightVision used to have it
     * ("new if ts changed; stalled if no change for the stall time").
     * Expected: at every loop the detector and the old rule agree about "new frame" and "stalled", and the detector always names ts.
     * Why: the promise of this change is "no difference when ts works". This proves it on many different sequences, including odd ones such
     * as a ts that goes backwards (a camera restart) or two pictures with identical latency.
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
                frozenLoopsLeft--;                                     // a frozen camera: nothing about the picture changes
            } else if (random.nextInt(100) < 30) {
                ts += random.nextInt(10) == 0 ? -40.0 : 50.0;          // a new picture (sometimes the camera restarted: ts goes backwards)
                capture = random.nextInt(4) == 0 ? capture : 10.0 + random.nextInt(30) * 0.1;   // latency changes, or happens to repeat
                targeting = random.nextInt(4) == 0 ? targeting : 5.0 + random.nextInt(30) * 0.1;
            } else if (random.nextInt(1000) == 0) {
                frozenLoopsLeft = 100 + random.nextInt(200);           // a freeze of 1 to 3 seconds
            }
            hub += random.nextInt(2) == 0 ? 0 : 20;                    // the hub clock may or may not have moved: ts decides anyway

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
     * Situation: the Control Hub hands over an empty result: ts 0.0 and both latencies 0.0 (what the SDK builds before the camera has ever
     * answered).
     * Expected: no data, not new, not stalled, rule NO_DATA. Afterwards the first real result is still a new frame.
     * Why: an empty result must show as NO_RESULT, never as a healthy frame, and it must not use up the detector's memory.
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
     * Situation: the camera software does not send ts at all (the SDK reports 0.0 for it), but it does send its latency numbers, and the Control
     * Hub keeps receiving replies.
     * Expected: the result has data, a reply that arrives is a new frame, a repeat is not, the rule is "hub clock (ts is missing)", and the
     * camera is never reported as stalled.
     * Why: this is the failure that used to show NO_RESULT forever, so every tip-waiting route was refused. Camera numbers without a ts are a
     * working camera.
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

    /**
     * Situation: ts is missing and no tag is in view, so the result's tag list is empty. The latency numbers stay exactly the same for two
     * seconds (a camera that has nothing to do), but replies keep arriving.
     * Expected: every reply is a new frame and nothing is stalled.
     * Why: "no tag in view" and "no change in the numbers" must never be read as a frozen camera, or the route picker would refuse tip waiting.
     */
    @Test
    public void whenTsIsMissingFlatLatencyIsNotAStall() {
        for (int i = 0; i < 200; i++) {
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, 0.0, hubClock(reply(i)), 11.0, 6.0);
            assertFalse("loop " + i, v.stalled);
            assertEquals(i % 2 == 0, v.newFrame);
        }
    }

    /**
     * Situation: ts is missing and the replies stop (the hub clock of the result stops moving: the cable was pulled, or the camera's web
     * server stopped answering) after one second.
     * Expected: not stalled up to 0.4 s after the last reply, stalled after that.
     * Why: with the hub clock as the rule, a dead link must still be caught by the same stall time.
     */
    @Test
    public void whenTsIsMissingAndTheRepliesStopItStallsAfterTheStallTime() {
        int lastReplyLoop = 100;
        for (int i = 0; i <= lastReplyLoop; i++) {
            loop(i, 0.0);
        }
        for (int i = lastReplyLoop + 1; i < lastReplyLoop + 100; i++) {
            // the same old result again: the hub clock no longer moves
            NewFrameDetector.Verdict v = detector.check(i * LOOP_SEC, 0.0, hubClock(reply(lastReplyLoop)),
                    capture(picture(reply(lastReplyLoop))), targeting(picture(reply(lastReplyLoop))));
            assertFalse(v.newFrame);
            double silentSec = (i - lastReplyLoop) * LOOP_SEC;
            // (the loop that falls exactly on the stall time is skipped: decimal rounding could tip it either way)
            if (silentSec < STALL_SEC - LOOP_SEC / 2) {
                assertFalse("silent for only " + silentSec + " s", v.stalled);
            } else if (silentSec > STALL_SEC + LOOP_SEC / 2) {
                assertTrue("silent for " + silentSec + " s", v.stalled);
            }
        }
    }

    /**
     * Situation: ts is missing, so the hub clock decides, and the Control Hub asks 50 times a second for a camera that makes 20 pictures a second.
     * Expected: every reply counts as a frame (50 a second), even though some carry the same picture twice or three times.
     * Why: this documents the known price of the fallback. The hub clock cannot tell a repeated picture from a new one. It is harmless for the
     * logic that counts frames, because that also demands a minimum time (Vision.HIVE_CONFIRM_SEC), and the Diagnostic shows that the hub clock
     * is in use.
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
     * Situation: a camera whose ts changes only while a tag is in view. A tag is in view for the first two seconds; after that nothing is in
     * view, ts stays at its last value, but the camera keeps making pictures (its latency numbers keep changing) and the Control Hub keeps
     * receiving replies.
     * Expected: the detector gives up on ts within a few pictures, long before the stall time, switches to "hub clock (ts does not change per
     * picture)", and is never stalled, in the tag phase or the no-tag phase.
     * Why: this is the case that made a healthy camera look STALLED whenever no tag was in view, which made the route picker refuse
     * tip-waiting routes.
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
        // after the switch the replies count as frames again
        assertTrue(loop(800, lastTs).newFrame);
    }

    /**
     * Situation: ts never changes at all (stuck at one non-zero value) but the camera's latency keeps changing and the hub keeps receiving.
     * Expected: the detector gives up on ts, then every reply is a new frame, and the camera is never stalled.
     * Why: a camera that always sends the same ts is no better than one that sends none.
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
     * Situation: ts stays put and so do the latency numbers, but the Control Hub keeps getting replies (a camera that sent one picture and then
     * repeats it, or a repeat because the hub asks faster than the camera makes pictures).
     * Expected: that is NOT proof against ts: ts is not given up on, the rule stays "ts" and the repeat is not new.
     * Why: only a CHANGED latency with an unchanged ts proves the camera is making new pictures. Repeats are normal.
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
     * Situation: a healthy camera whose ts works, except that now and then two results in a row show a different latency with the same ts (it
     * happens by chance in this made-up data: fewer than the limit of 3, then ts moves again).
     * Expected: ts is never given up on.
     * Why: the count is "in a row": a moving ts starts it over, so a rare odd result cannot make a healthy camera lose its frozen-camera alarm.
     */
    @Test
    public void rareOddResultsDoNotMakeTheDetectorDistrustTs() {
        double ts = 9000.0;
        for (int round = 0; round < 500; round++) {
            // two results with a new latency but the old ts ...
            detector.check(round * 3 * LOOP_SEC, ts, HUB_START_MS + round * 60L, 10.0 + (round % 7) * 0.1, 5.0);
            detector.check(round * 3 * LOOP_SEC + LOOP_SEC, ts, HUB_START_MS + round * 60L + 20L, 11.0 + (round % 7) * 0.1, 5.5);
            // ... and then ts moves, as it normally does
            ts += 50.0;
            detector.check(round * 3 * LOOP_SEC + 2 * LOOP_SEC, ts, HUB_START_MS + round * 60L + 40L, 12.0 + (round % 7) * 0.1, 5.0);
        }
        assertFalse(detector.tsDistrusted());
    }

    /**
     * Situation: ts stays put while the latency changes, result after result.
     * Expected: after {@code DISTRUST_AFTER - 1} such results the rule is still "ts"; the {@code DISTRUST_AFTER}th one switches it.
     * Why: pins down the meaning of Vision.TS_DISTRUST_AFTER_REPLIES.
     */
    @Test
    public void tsIsGivenUpOnAfterExactlyTheConfiguredNumberOfContradictions() {
        detector.check(0.00, 500.0, HUB_START_MS, 10.0, 5.0);                      // the first result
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
     * Situation: ts has been given up on, and then ts starts to move again.
     * Expected: the detector keeps using the hub clock.
     * Why: it is decided once per run, so the rule does not flip back and forth while a tester watches the Diagnostic.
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
     * Situation: ts works, but in a single result it is missing (0.0) while the latency numbers are there.
     * Expected: that result is judged by the hub clock and not called stalled or empty; the next normal result goes back to ts and ts is not
     * given up on.
     * Why: one odd result must not disturb a healthy camera.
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
     * Situation: the text the Limelight Diagnostic shows, for a working ts and for a missing one.
     * Expected: it names the raw ts (or says it is missing), the hub clock and the rule.
     * Why: a tester reading the screen must be able to tell which clue decided "new frame", and see "missing" instead of a bare 0.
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
