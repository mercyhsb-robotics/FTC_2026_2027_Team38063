package org.firstinspires.ftc.teamcode.logic.bench;

/** Running mean and standard deviation (sample, n - 1) of a series of numbers, without keeping them. Plain Java; one thread. */
public final class MeanStd {
    private long n;
    private double mean;
    private double m2;   // sum of squared differences from the mean (Welford)

    /** Adds one value; NaN is ignored. */
    public void add(double v) {
        if (Double.isNaN(v)) {
            return;
        }
        n++;
        double d = v - mean;
        mean += d / n;
        m2 += d * (v - mean);
    }

    public long count() {
        return n;
    }

    /** Mean; NaN with no values. */
    public double mean() {
        return n == 0 ? Double.NaN : mean;
    }

    /** Sample standard deviation; 0 with one value, NaN with none. */
    public double std() {
        if (n == 0) {
            return Double.NaN;
        }
        return n == 1 ? 0.0 : Math.sqrt(m2 / (n - 1));
    }
}
