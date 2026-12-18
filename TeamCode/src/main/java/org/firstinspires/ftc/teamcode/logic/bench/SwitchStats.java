package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Min, median, p90, p95 and max of a few hundred measured values (ms, or frames) of the pipeline switch bench, plus the tries
 * that timed out or failed. Every value is kept, so the percentiles are exact (nearest rank, as LoopTimes). Plain Java; not
 * thread-safe (the caller locks it).
 */
public final class SwitchStats {
    /** Share of the values at or below the median. */
    private static final double MEDIAN = 0.5;
    /** Share of the values at or below the p90. */
    private static final double P90 = 0.9;
    /** Share of the values at or below the p95. */
    private static final double P95 = 0.95;

    private final List<Double> values = new ArrayList<Double>();
    private int timeouts;
    private int failures;

    /** Adds one value; NaN is ignored. */
    public void add(double v) {
        if (!Double.isNaN(v)) {
            values.add(v);
        }
    }

    /** One try gave no value in time (for example the camera never showed the new pipeline). */
    public void timeout() {
        timeouts++;
    }

    /** One try failed outright (for example the camera was not connected, so no request was sent). */
    public void failure() {
        failures++;
    }

    /** Values added (timeouts and failures not included). */
    public int count() {
        return values.size();
    }

    public int timeouts() {
        return timeouts;
    }

    public int failures() {
        return failures;
    }

    /** The first value added (a cold start shows here); NaN with no values. */
    public double first() {
        return values.isEmpty() ? Double.NaN : values.get(0);
    }

    /** The value that {@code fraction} (0-1) of the values are at or below (nearest rank); NaN with no values. */
    public double percentile(double fraction) {
        if (values.isEmpty()) {
            return Double.NaN;
        }
        List<Double> sorted = new ArrayList<Double>(values);
        Collections.sort(sorted);
        int rank = (int) Math.max(1, Math.ceil(Math.min(1.0, Math.max(0.0, fraction)) * sorted.size()));
        return sorted.get(rank - 1);
    }

    public double min() {
        return percentile(0.0);
    }

    public double median() {
        return percentile(MEDIAN);
    }

    public double p90() {
        return percentile(P90);
    }

    public double p95() {
        return percentile(P95);
    }

    public double max() {
        return percentile(1.0);
    }

    /** "n 50  min 40.1  med 85.2  p90 110.3  p95 120.0  max 140.2 ms  first 90.0  timeouts 0  fails 0" for the log. */
    public String describe(String unit) {
        String counts = String.format(Locale.ROOT, "timeouts %d  fails %d", timeouts, failures);
        if (values.isEmpty()) {
            return "no values  " + counts;
        }
        return String.format(Locale.ROOT, "n %d  min %.1f  med %.1f  p90 %.1f  p95 %.1f  max %.1f %s  first %.1f  %s", count(), min(),
                median(), p90(), p95(), max(), unit, first(), counts);
    }

    /** "85/110/140" (median/p90/max, whole numbers) for the Driver Station screen, or "-". */
    public String shortText() {
        if (values.isEmpty()) {
            return "-";
        }
        return String.format(Locale.ROOT, "%.0f/%.0f/%.0f", median(), p90(), max());
    }

    /**
     * "" when the switch run passes: at least one value, no timeouts or failures, and p95 at or below {@code maxP95}; else the
     * reason ("2 timeouts", "p95 180 ms > 150").
     */
    public String problem(double maxP95) {
        List<String> why = new ArrayList<String>();
        if (values.isEmpty()) {
            why.add("no switch measured");
        }
        if (timeouts > 0) {
            why.add(timeouts + (timeouts == 1 ? " timeout" : " timeouts"));
        }
        if (failures > 0) {
            why.add(failures + " failed");
        }
        if (!values.isEmpty() && p95() > maxP95) {
            why.add(String.format(Locale.ROOT, "p95 %.0f ms > %.0f", p95(), maxP95));
        }
        StringBuilder sb = new StringBuilder();
        for (String w : why) {
            sb.append(sb.length() == 0 ? "" : ", ").append(w);
        }
        return sb.toString();
    }
}
