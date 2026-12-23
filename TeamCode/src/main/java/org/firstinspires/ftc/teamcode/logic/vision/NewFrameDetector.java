package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.Locale;

/**
 * Says each loop if the camera result is a NEW picture, and if the camera stalled. New = {@code ts} changed; if ts is missing or stuck, a
 * changed hub clock counts.
 */
public final class NewFrameDetector {
    /** Which clue decided that a picture was new. */
    public enum Rule {
        NO_DATA("none (the result is empty)"),
        TS("ts"),
        HUB_CLOCK_TS_MISSING("hub clock (ts is missing)"),
        HUB_CLOCK_TS_STUCK("hub clock (ts does not change per picture)");

        public final String label;

        Rule(String label) {
            this.label = label;
        }
    }

    /** The answer for one call, with the numbers it used. */
    public static final class Verdict {
        /** False if the result was empty. */
        public final boolean hasData;
        public final boolean newFrame;
        /** No new picture for longer than the stall time. */
        public final boolean stalled;
        public final Rule rule;
        /** Raw camera timestamp (0.0 if not sent). */
        public final double ts;
        /** Hub clock when the result arrived (ms). */
        public final long hubMs;
        /** Camera latencies (ms). */
        public final double captureMs;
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

        /** One telemetry line. */
        public String describe() {
            return String.format(Locale.US, "ts=%s  hub=%d ms  camera latency=%.1f+%.1f ms  rule: %s",
                    ts == 0.0 ? "0 (missing)" : String.format(Locale.US, "%.3f", ts), hubMs, captureMs, targetingMs, rule.label);
        }
    }

    private final double stallSec;
    private final int distrustAfter;

    private double lastTs = Double.NaN;
    private long lastHubMs;
    private double lastCaptureMs;
    private double lastTargetingMs;
    private boolean hasLast;
    private double lastNewFrameAtSec = Double.NaN;
    private int tsContradictions;
    private boolean tsDistrusted;

    /**
     * {@code stallSec}: no new picture for this long (s) = stalled. {@code distrustAfter}: replies in a row with a new latency but the
     * same ts before ts is given up on.
     */
    public NewFrameDetector(double stallSec, int distrustAfter) {
        this.stallSec = stallSec;
        this.distrustAfter = distrustAfter;
    }

    /** True once {@code ts} was given up on. */
    public boolean tsDistrusted() {
        return tsDistrusted;
    }

    /** Call once per loop. {@code nowSec}: logic clock (s); {@code ts}: camera timestamp (0.0 if not sent); the rest in ms. */
    public Verdict check(double nowSec, double ts, long hubMs, double captureMs, double targetingMs) {
        boolean tsThere = ts != 0.0 && !Double.isNaN(ts);

        // The camera has sent nothing yet.
        if (!tsThere && captureMs == 0.0 && targetingMs == 0.0) {
            return new Verdict(false, false, false, Rule.NO_DATA, ts, hubMs, captureMs, targetingMs);
        }

        boolean first = !hasLast;
        boolean hubChanged = hubMs != lastHubMs;
        boolean tsChanged = tsThere && ts != lastTs;
        boolean latencyChanged = captureMs != lastCaptureMs || targetingMs != lastTargetingMs;

        // Give up on ts if the latency keeps changing while ts stays the same.
        if (tsThere && !first) {
            if (tsChanged) {
                tsContradictions = 0;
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
