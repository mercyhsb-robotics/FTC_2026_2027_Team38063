package org.firstinspires.ftc.teamcode.logic.bench;

/**
 * Watches one pipeline switch: from the request until the first NEW frame (changed frame key) that reports the target pipeline.
 * Counts the new frames on the way: the frames still from the old pipeline are the frames lost to the switch. A repeat of the
 * last result never counts, so the SDK's empty result (pipeline 0, no frame) cannot settle a switch to pipeline 0. Also the gap
 * before the settling frame (from the frame before it), which {@link #missingFrames} turns into frames that never came. Plain
 * Java; one object per switch, one thread.
 */
public final class PipelineSettle {
    private final int target;
    private double lastKey;
    private int newFrames;
    private boolean settled;
    private double settledMs = Double.NaN;
    private double prevFrameMs;            // time of the last new frame before settling (ms since the request)
    private double gapMs = Double.NaN;

    /**
     * @param target      the pipeline index asked for
     * @param baselineKey frame key of the result before the request (camera ts, or the hub clock when ts is missing); NaN if none
     */
    public PipelineSettle(int target, double baselineKey) {
        this(target, baselineKey, Double.NaN);
    }

    /**
     * @param baselineMs when the hub got the result before the request, in ms since the request (0 or less); NaN if unknown
     */
    public PipelineSettle(int target, double baselineKey, double baselineMs) {
        this.target = target;
        this.lastKey = baselineKey;
        this.prevFrameMs = baselineMs;
    }

    /**
     * One look at the latest result.
     *
     * @param msSinceRequest time since the switch request started (ms)
     * @param frameKey       the result's frame key; NaN = no result
     * @param pipelineIndex  the pipeline index the result reports
     * @return true once settled (this call or before)
     */
    public boolean sample(double msSinceRequest, double frameKey, int pipelineIndex) {
        if (settled || Double.isNaN(frameKey) || frameKey == lastKey) {
            return settled;
        }
        lastKey = frameKey;
        newFrames++;
        if (pipelineIndex == target) {
            settled = true;
            settledMs = msSinceRequest;
            gapMs = msSinceRequest - prevFrameMs;
        } else {
            prevFrameMs = msSinceRequest;
        }
        return settled;
    }

    public boolean settled() {
        return settled;
    }

    /** Time from the request to the first frame of the target pipeline (ms); NaN until settled. */
    public double settledMs() {
        return settledMs;
    }

    /** New frames seen since the request, the settling one included. */
    public int newFrames() {
        return newFrames;
    }

    /** New frames that still came from the old pipeline (lost to the switch). */
    public int oldPipelineFrames() {
        return settled ? newFrames - 1 : newFrames;
    }

    public int target() {
        return target;
    }

    /** Time between the settling frame and the new frame (or the baseline) before it (ms); NaN until settled or if unknown. */
    public double gapMs() {
        return gapMs;
    }

    /**
     * Frames that never came in a gap (no new frame at all): the gap in frame periods, minus the one frame the gap ends with.
     * 0 for a normal gap; NaN if the gap or the period is unknown.
     *
     * @param gapMs    time between two new frames (ms)
     * @param periodMs normal time between frames of the pipeline (ms, above 0)
     */
    public static double missingFrames(double gapMs, double periodMs) {
        if (Double.isNaN(gapMs) || Double.isNaN(periodMs) || periodMs <= 0) {
            return Double.NaN;
        }
        return Math.max(0, Math.round(gapMs / periodMs) - 1);
    }
}
