package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.Locale;

/**
 * Decides, once per robot loop, "is the camera result I just read a NEW picture, or the same one as last loop?" and "has the
 * camera stopped sending pictures?". It uses no Limelight classes: {@code LimelightVision} reads four plain numbers from the
 * result and hands them over, so the rule can be tested on a laptop with made-up numbers.
 *
 * <p><b>Why it is needed.</b> The robot loop runs far faster than the camera takes pictures, so most loops the Control Hub hands
 * back the very same result as the loop before. The logic wants to count each picture once, and it wants to raise an alarm
 * (STALLED) if no new picture has arrived for a while. So it needs a number that changes every time the camera makes a picture.
 *
 * <p><b>The four numbers it looks at</b> (all from one camera result):
 * <ul>
 *   <li><b>ts</b>: the camera's own timestamp. It is the best clue, because the camera itself writes it for every picture. But it
 *       is an old field: a new camera software version might leave it out (the SDK then reports 0.0), or might only change it when
 *       a tag is in view.</li>
 *   <li><b>hubMs</b>: the Control Hub's clock (milliseconds) at the moment the hub received this result. The Control Hub asks the
 *       camera for a result many times a second and stamps each reply when it arrives, so this changes with every reply that gets
 *       through, whether or not any tag is in view. It never goes missing. Its weakness: it cannot tell a new picture from the same
 *       picture sent twice (for example the hub asks 50 times a second but the camera only makes 20 pictures a second).</li>
 *   <li><b>captureMs and targetingMs</b>: how long the camera took to take the picture and to look for tags in it. They are written
 *       by the camera for every picture and usually wiggle a little from picture to picture. They are NOT used to say "this is a
 *       new picture". They are only used as proof that the camera is alive and busy while {@code ts} does not move.</li>
 * </ul>
 *
 * <p><b>The rule.</b>
 * <ol>
 *   <li>If {@code ts}, captureMs and targetingMs are all 0, the result is empty: the camera has not really answered yet
 *       ({@link Verdict#hasData} is false). Nothing else is decided.</li>
 *   <li>If {@code ts} is there and works, a picture is new exactly when {@code ts} changed. This is the way the code worked before
 *       this class existed, and nothing about it has changed ({@link Rule#TS}).</li>
 *   <li>If {@code ts} is 0 (missing), a picture is new when the hub clock changed ({@link Rule#HUB_CLOCK_TS_MISSING}).</li>
 *   <li>If {@code ts} is there but does not change from picture to picture, the camera's own latency numbers give it away: they
 *       change while {@code ts} stays put. When that happens {@code distrustAfter} replies in a row, {@code ts} is no longer
 *       believed for the rest of the run and the hub clock is used instead ({@link Rule#HUB_CLOCK_TS_STUCK}). (A camera that
 *       really is frozen repeats the same latency numbers too, so it is still caught.)</li>
 * </ol>
 *
 * <p><b>"Stalled".</b> If no new picture has been seen for {@code stallSec} seconds, the verdict says stalled. With the {@code ts}
 * rule that catches a camera that froze. With the hub-clock rule it only catches a dead link, because the hub clock keeps
 * ticking as long as ANY reply arrives, even a frozen camera's. That is the price of not depending on {@code ts}; the Limelight
 * Diagnostic shows which rule is in use.
 *
 * <p>One instance is used for the whole run (it remembers the last values). It is not thread-safe: call it from the OpMode loop only.
 */
public final class NewFrameDetector {
    /** Which clue decided that a picture was new, so the Diagnostic can show it. */
    public enum Rule {
        /** The result holds no camera numbers at all, so no rule could be applied. */
        NO_DATA("none (the result is empty)"),
        /** The camera's own {@code ts} is working: a new picture means a new {@code ts}. */
        TS("ts"),
        /** {@code ts} is missing (0), so the Control Hub's clock is used. */
        HUB_CLOCK_TS_MISSING("hub clock (ts is missing)"),
        /** {@code ts} is there but stays the same while the camera is clearly making pictures, so the Control Hub's clock is used. */
        HUB_CLOCK_TS_STUCK("hub clock (ts does not change per picture)");

        /** The words shown on the telemetry screen. */
        public final String label;

        Rule(String label) {
            this.label = label;
        }
    }

    /** The answer for one call, together with the numbers it was based on (for the telemetry screen). */
    public static final class Verdict {
        /** False if the result was empty (no {@code ts} and no latency numbers): the camera has not really answered. */
        public final boolean hasData;
        /** True if this result is a picture the detector has not seen before. */
        public final boolean newFrame;
        /** True if no new picture has arrived for longer than the stall time. Never true when {@link #newFrame} is true. */
        public final boolean stalled;
        /** The clue that decided {@link #newFrame}. */
        public final Rule rule;
        /** The raw camera timestamp of this result (0.0 if the camera did not send one). */
        public final double ts;
        /** The Control Hub's clock when this result was received, in milliseconds. */
        public final long hubMs;
        /** The camera's capture latency of this result, in milliseconds. */
        public final double captureMs;
        /** The camera's targeting (tag search) latency of this result, in milliseconds. */
        public final double targetingMs;

        Verdict(boolean hasData, boolean newFrame, boolean stalled, Rule rule, double ts, long hubMs, double captureMs, double targetingMs) {
            this.hasData = hasData;
            this.newFrame = newFrame;
            this.stalled = stalled;
            this.rule = rule;
            this.ts = ts;
            this.hubMs = hubMs;
            this.captureMs = captureMs;
            this.targetingMs = targetingMs;
        }

        /** One line for the Diagnostic: the raw ts, the hub clock, the camera's own latency numbers and the rule that decided. */
        public String describe() {
            return String.format(Locale.US, "ts=%s  hub=%d ms  camera latency=%.1f+%.1f ms  rule: %s",
                    ts == 0.0 ? "0 (missing)" : String.format(Locale.US, "%.3f", ts), hubMs, captureMs, targetingMs, rule.label);
        }
    }

    // How long without a new picture counts as a stall, in seconds.
    private final double stallSec;
    // How many replies in a row must show "latency changed but ts did not" before ts is given up on.
    private final int distrustAfter;

    // The last ts that was not 0 (NaN before the first). A different ts = a new picture, while ts is trusted.
    private double lastTs = Double.NaN;
    // The hub clock of the last result (NaN-like: hasLast says whether there is one). A different value = the hub received a new reply.
    private long lastHubMs;
    // The camera's latency numbers of the last result, to see whether the camera made a different picture.
    private double lastCaptureMs;
    private double lastTargetingMs;
    private boolean hasLast;
    // The logic-clock time (seconds) at which the last new picture was seen (NaN before the first).
    private double lastNewFrameAtSec = Double.NaN;
    // How many replies in a row showed a changed latency but the same ts.
    private int tsContradictions;
    // True once ts has been given up on; from then on the hub clock decides (until the program restarts).
    private boolean tsDistrusted;

    /**
     * @param stallSec      no new picture for this many seconds counts as stalled ({@code Vision.FRAME_STALL_MS} / 1000)
     * @param distrustAfter how many replies in a row may show the camera's latency changing while {@code ts} stays the same
     *                      before {@code ts} is given up on ({@code Vision.TS_DISTRUST_AFTER_REPLIES})
     */
    public NewFrameDetector(double stallSec, int distrustAfter) {
        this.stallSec = stallSec;
        this.distrustAfter = distrustAfter;
    }

    /** True once {@code ts} has been given up on because it stayed put while the camera was clearly making new pictures. */
    public boolean tsDistrusted() {
        return tsDistrusted;
    }

    /**
     * Looks at one result. Call once per loop with the numbers of the result the camera adapter just read.
     *
     * @param nowSec      the logic clock, in seconds
     * @param ts          the camera's own timestamp (0.0 if the camera did not send one)
     * @param hubMs       the Control Hub's clock when the result was received, in milliseconds
     * @param captureMs   the camera's capture latency, in milliseconds
     * @param targetingMs the camera's targeting latency, in milliseconds
     */
    public Verdict check(double nowSec, double ts, long hubMs, double captureMs, double targetingMs) {
        boolean tsThere = ts != 0.0 && !Double.isNaN(ts);

        // 1. An empty result: the camera has sent nothing yet. Remember nothing, decide nothing.
        if (!tsThere && captureMs == 0.0 && targetingMs == 0.0) {
            return new Verdict(false, false, false, Rule.NO_DATA, ts, hubMs, captureMs, targetingMs);
        }

        boolean first = !hasLast;
        boolean hubChanged = hubMs != lastHubMs;
        boolean tsChanged = tsThere && ts != lastTs;                       // lastTs is NaN before the first, so the first ts counts as a change
        boolean latencyChanged = captureMs != lastCaptureMs || targetingMs != lastTargetingMs;

        // 2. Give up on ts if the camera keeps making different pictures while ts stays the same, several replies in a row.
        if (tsThere && !first) {
            if (tsChanged) {
                tsContradictions = 0;                                      // ts moved: it is alive, start counting again
            } else if (latencyChanged) {
                tsContradictions++;
                if (tsContradictions >= distrustAfter) {
                    tsDistrusted = true;
                }
            }
        }

        // 3. Pick the clue and apply it.
        Rule rule;
        boolean newFrame;
        if (tsThere && !tsDistrusted) {
            rule = Rule.TS;
            newFrame = first || tsChanged;
        } else {
            rule = tsThere ? Rule.HUB_CLOCK_TS_STUCK : Rule.HUB_CLOCK_TS_MISSING;
            newFrame = first || hubChanged;
        }

        // 4. Remember this result and the time of the last new picture.
        if (tsThere) {
            lastTs = ts;
        }
        lastHubMs = hubMs;
        lastCaptureMs = captureMs;
        lastTargetingMs = targetingMs;
        hasLast = true;
        if (newFrame) {
            lastNewFrameAtSec = nowSec;
        }
        boolean stalled = !newFrame && nowSec - lastNewFrameAtSec > stallSec;
        return new Verdict(true, newFrame, stalled, rule, ts, hubMs, captureMs, targetingMs);
    }
}
