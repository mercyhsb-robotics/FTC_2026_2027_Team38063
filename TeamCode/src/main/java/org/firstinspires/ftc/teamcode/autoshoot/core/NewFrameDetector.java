package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.Locale;

/**
 * Says each loop if the camera result is a NEW picture or a repeat, and if the camera stalled (no new picture for stallSec s).
 * New = {@code ts} changed; if ts is missing or stuck, a changed hub clock ({@code hubMs}) counts. Not thread-safe: OpMode loop only.
 */
public final class NewFrameDetector {
    /** Which clue decided that a picture was new (shown in the Diagnostic). */
    public enum Rule {
        /** The result holds no camera numbers, so no rule applied. */
        NO_DATA("none (the result is empty)"),
        /** The camera's {@code ts} works: new picture = new {@code ts}. */
        TS("ts"),
        /** {@code ts} is missing (0): use the Control Hub clock. */
        HUB_CLOCK_TS_MISSING("hub clock (ts is missing)"),
        /** {@code ts} does not change while the camera clearly makes pictures: use the hub clock. */
        HUB_CLOCK_TS_STUCK("hub clock (ts does not change per picture)");

        /** Text shown on telemetry. */
        public final String label;

        Rule(String label) {
            this.label = label;
        }
    }

    /** The answer for one call, with the numbers it used (for telemetry). */
    public static final class Verdict {
        /** False if the result was empty (no ts and no latency numbers). */
        public final boolean hasData;
        public final boolean newFrame;
        /** True if no new picture came for longer than the stall time. Never true when {@link #newFrame} is true. */
        public final boolean stalled;
        /** The clue that decided {@link #newFrame}. */
        public final Rule rule;
        /** Raw camera timestamp (0.0 if not sent). */
        public final double ts;
        /** Control Hub clock when the result arrived (ms). */
        public final long hubMs;
        /** Camera capture latency (ms). */
        public final double captureMs;
        /** Camera targeting (tag search) latency (ms). */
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

        /** One telemetry line: ts, hub clock, camera latencies and the rule used. */
        public String describe() {
            return String.format(Locale.US, "ts=%s  hub=%d ms  camera latency=%.1f+%.1f ms  rule: %s",
                    ts == 0.0 ? "0 (missing)" : String.format(Locale.US, "%.3f", ts), hubMs, captureMs, targetingMs, rule.label);
        }
    }

    // Time without a new picture that counts as a stall (s).
    private final double stallSec;
    // Replies in a row with changed latency but the same ts before ts is given up on.
    private final int distrustAfter;

    // Last non-zero ts (NaN before the first).
    private double lastTs = Double.NaN;
    // Hub clock of the last result (hasLast says whether there is one).
    private long lastHubMs;
    private double lastCaptureMs;
    private double lastTargetingMs;
    private boolean hasLast;
    // Logic-clock time (s) of the last new picture (NaN before the first).
    private double lastNewFrameAtSec = Double.NaN;
    private int tsContradictions;
    // True once ts is given up on; then the hub clock decides until restart.
    private boolean tsDistrusted;

    /**
     * @param stallSec      no new picture for this long (s) counts as stalled
     * @param distrustAfter replies in a row with changing latency but the same {@code ts} before {@code ts} is dropped
     */
    public NewFrameDetector(double stallSec, int distrustAfter) {
        this.stallSec = stallSec;
        this.distrustAfter = distrustAfter;
    }

    /** True once {@code ts} was dropped because it stayed put while the camera made new pictures. */
    public boolean tsDistrusted() {
        return tsDistrusted;
    }

    /**
     * Checks one result; call once per loop. {@code nowSec} is the logic clock (s); {@code ts} is the camera timestamp (0.0 if not sent);
     * {@code hubMs}, {@code captureMs} and {@code targetingMs} are in ms (hub clock when the result arrived, camera latencies).
     */
    public Verdict check(double nowSec, double ts, long hubMs, double captureMs, double targetingMs) {
        boolean tsThere = ts != 0.0 && !Double.isNaN(ts);

        // Empty result: the camera has sent nothing yet, so decide nothing.
        if (!tsThere && captureMs == 0.0 && targetingMs == 0.0) {
            return new Verdict(false, false, false, Rule.NO_DATA, ts, hubMs, captureMs, targetingMs);
        }

        boolean first = !hasLast;
        boolean hubChanged = hubMs != lastHubMs;
        boolean tsChanged = tsThere && ts != lastTs;                       // the first ts counts as a change (lastTs is NaN)
        boolean latencyChanged = captureMs != lastCaptureMs || targetingMs != lastTargetingMs;

        // Give up on ts if the latency keeps changing while ts stays the same.
        if (tsThere && !first) {
            if (tsChanged) {
                tsContradictions = 0;                                      // ts moved: restart the count
            } else if (latencyChanged) {
                tsContradictions++;
                if (tsContradictions >= distrustAfter) {
                    tsDistrusted = true;
                }
            }
        }

        Rule rule;
        boolean newFrame;
        if (tsThere && !tsDistrusted) {
            rule = Rule.TS;
            newFrame = first || tsChanged;
        } else {
            rule = tsThere ? Rule.HUB_CLOCK_TS_STUCK : Rule.HUB_CLOCK_TS_MISSING;
            newFrame = first || hubChanged;
        }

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
