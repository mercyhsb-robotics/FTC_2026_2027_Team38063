package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Locale;

/**
 * Counts one camera result stream on the shop bench. A new frame = the frame key (the camera's {@code ts}) changed. A gap between
 * two new frames longer than the dropout time is a dropout. Also the frame rate, the longest gap and the share of time the link said
 * "connected". Times in s (any clock, as long as it only goes up). Not thread-safe: the caller locks it.
 */
public final class StreamStats {
    // A gap between new frames longer than this is a dropout (s).
    private final double dropoutSec;

    private boolean started;
    private boolean finished;
    private double startSec;
    private double endSec;

    // Connected time: between two samples the time counts as connected if the earlier sample said connected.
    private long samples;
    private double firstSampleSec;
    private double lastSampleSec;
    private boolean lastConnected;
    private double connectedSec;

    // Frames: the last key seen and when the last new frame came.
    private boolean hasKey;
    private double lastKey;
    private double lastFrameSec;
    private long frames;
    private int dropouts;
    private double longestGapSec;

    /** @param dropoutSec a gap between new frames longer than this counts as a dropout (s, above 0) */
    public StreamStats(double dropoutSec) {
        this.dropoutSec = dropoutSec;
    }

    /** Starts counting from zero (PLAY). The time until the first new frame counts as a gap. */
    public void start(double nowSec) {
        started = true;
        finished = false;
        startSec = nowSec;
        endSec = nowSec;
        samples = 0;
        firstSampleSec = nowSec;
        lastSampleSec = nowSec;
        lastConnected = false;
        connectedSec = 0;
        hasKey = false;
        lastKey = 0;
        lastFrameSec = nowSec;
        frames = 0;
        dropouts = 0;
        longestGapSec = 0;
    }

    /**
     * One look at the stream. Ignored before {@link #start} and after {@link #finish}.
     *
     * @param connected the link is alive (a reply came within the connected time)
     * @param frameKey  the frame key of the latest result (camera {@code ts}); NaN if there is no result
     */
    public void sample(double nowSec, boolean connected, double frameKey) {
        if (!started || finished) {
            return;
        }
        if (samples > 0 && lastConnected) {
            connectedSec += nowSec - lastSampleSec;
        }
        if (samples == 0) {
            firstSampleSec = nowSec;
        }
        samples++;
        lastSampleSec = nowSec;
        lastConnected = connected;
        if (!Double.isNaN(frameKey) && (!hasKey || frameKey != lastKey)) {
            hasKey = true;
            lastKey = frameKey;
            frames++;
            closeGap(nowSec - lastFrameSec);
            lastFrameSec = nowSec;
        }
    }

    /** Ends the run: the time since the last new frame counts as a gap too. Later samples are ignored. */
    public void finish(double nowSec) {
        if (!started || finished) {
            return;
        }
        if (samples > 0 && lastConnected) {
            connectedSec += nowSec - lastSampleSec;
            lastSampleSec = nowSec;
        }
        closeGap(nowSec - lastFrameSec);
        finished = true;
        endSec = nowSec;
    }

    private void closeGap(double gapSec) {
        if (gapSec > longestGapSec) {
            longestGapSec = gapSec;
        }
        if (gapSec > dropoutSec) {
            dropouts++;
        }
    }

    /** True between {@link #start} and {@link #finish}. */
    public boolean running() {
        return started && !finished;
    }

    public boolean finished() {
        return finished;
    }

    public long frames() {
        return frames;
    }

    public long samples() {
        return samples;
    }

    /** Time counted so far (s): to now while running, to the finish after it. */
    public double elapsedSec(double nowSec) {
        if (!started) {
            return 0;
        }
        return (finished ? endSec : nowSec) - startSec;
    }

    /** New frames per second over the whole run (Hz). */
    public double rateHz(double nowSec) {
        double t = elapsedSec(nowSec);
        return t > 0 ? frames / t : 0;
    }

    /** Time since the last new frame (s); 0 once finished. */
    public double currentGapSec(double nowSec) {
        return running() ? nowSec - lastFrameSec : 0;
    }

    /** Closed dropouts, plus one if the stream is in a too-long gap right now. */
    public int dropouts(double nowSec) {
        return dropouts + (currentGapSec(nowSec) > dropoutSec ? 1 : 0);
    }

    /** Longest gap between new frames (s), counting the gap still open now. */
    public double longestGapSec(double nowSec) {
        return Math.max(longestGapSec, currentGapSec(nowSec));
    }

    /** Share of the sampled time the link said connected (0-1); 0 before two samples. */
    public double connectedFraction() {
        double span = lastSampleSec - firstSampleSec;
        if (samples == 0 || span <= 0) {
            return samples > 0 && lastConnected ? 1.0 : 0.0;
        }
        return connectedSec / span;
    }

    /** One log line: frames, rate, dropouts, longest gap, connected share. */
    public String describe(double nowSec) {
        return String.format(Locale.ROOT, "frames %d, %.1f Hz, dropouts %d, longest gap %.3f s, connected %.2f%%",
                frames, rateHz(nowSec), dropouts(nowSec), longestGapSec(nowSec), connectedFraction() * 100.0);
    }
}
