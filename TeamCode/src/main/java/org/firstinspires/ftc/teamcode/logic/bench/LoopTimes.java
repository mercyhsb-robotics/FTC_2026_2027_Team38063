package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Arrays;
import java.util.Locale;

/**
 * Median, p95 and max of many times (ms), such as the OpMode loop period over a 10 minute run. Kept as a histogram of fixed bins,
 * so the memory does not grow with the run: a percentile is the top edge of its bin (at most one bin too high), the max is exact.
 * Plain Java; not thread-safe.
 */
public final class LoopTimes {
    /** Bin width of {@link #standard()} (ms). */
    private static final double STANDARD_BIN_MS = 0.25;
    /** Bins of {@link #standard()}: 0 to 1000 ms; a longer time still counts (and sets the max). */
    private static final int STANDARD_BINS = 4000;
    /** Share of the times at or below the median. */
    private static final double MEDIAN = 0.5;
    /** Share of the times at or below the p95. */
    private static final double P95 = 0.95;

    private final double binMs;
    private final long[] counts;
    private long n;
    private double maxMs;

    /** {@code bins} bins of {@code binMs} (ms) each; a time past the last bin counts, with the max as its percentile. */
    public LoopTimes(double binMs, int bins) {
        this.binMs = binMs;
        this.counts = new long[Math.max(1, bins)];
    }

    /** 0.25 ms bins up to 1 s. */
    public static LoopTimes standard() {
        return new LoopTimes(STANDARD_BIN_MS, STANDARD_BINS);
    }

    /** Adds one time (ms); NaN and negative times are ignored. */
    public void add(double ms) {
        if (Double.isNaN(ms) || ms < 0) {
            return;
        }
        n++;
        maxMs = Math.max(maxMs, ms);
        double bin = ms / binMs;
        if (bin < counts.length) {
            counts[(int) bin]++;   // past the last bin: counted in n only (its percentile is the max)
        }
    }

    public long count() {
        return n;
    }

    /** The time (ms) that {@code fraction} (0-1) of the times are at or below; NaN with no times. */
    public double percentile(double fraction) {
        if (n == 0) {
            return Double.NaN;
        }
        long rank = Math.max(1, (long) Math.ceil(Math.min(1.0, Math.max(0.0, fraction)) * n));
        long seen = 0;
        for (int i = 0; i < counts.length; i++) {
            seen += counts[i];
            if (seen >= rank) {
                return Math.min((i + 1) * binMs, maxMs);
            }
        }
        return maxMs;   // in the times past the last bin
    }

    public double median() {
        return percentile(MEDIAN);
    }

    public double p95() {
        return percentile(P95);
    }

    /** Longest time (ms), 0 with no times. */
    public double max() {
        return maxMs;
    }

    /** Forgets every time (start of a new summary interval). */
    public void reset() {
        Arrays.fill(counts, 0);
        n = 0;
        maxMs = 0;
    }

    /** "med 2.25 p95 4.00 max 12.31 ms (n 1234)" for the log, or "no samples". */
    public String describe() {
        if (n == 0) {
            return "no samples";
        }
        return String.format(Locale.ROOT, "med %.2f p95 %.2f max %.2f ms (n %d)", median(), p95(), maxMs, n);
    }

    /** "2/4/12 ms" (median/p95/max, whole ms) for the Driver Station screen, or "-". */
    public String shortText() {
        if (n == 0) {
            return "-";
        }
        return String.format(Locale.ROOT, "%.0f/%.0f/%.0f ms", median(), p95(), maxMs);
    }
}
