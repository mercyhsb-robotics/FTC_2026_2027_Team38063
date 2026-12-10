package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;

/**
 * Flywheel speed (ticks/s) for a range (in) from ball exit to cell aim point; the rows are in {@code BioBuzzConstants.Shooter.SHOT_TABLE}.
 * Straight-line interpolation between rows. Outside the table the nearest row is used and {@link #inRange} is false (no shot out of range).
 */
public final class ShotTable {
    // Parallel arrays: range[i] (in) goes with velocity[i] (ticks/s); range is strictly increasing.
    private final double[] range;
    private final double[] velocity;

    /**
     * @param rows each row is {range_in, velocity_tps}, with strictly increasing range
     * @throws IllegalArgumentException if the table is empty or a row is malformed (checked at INIT by
     *         {@link ConstantsCheck})
     */
    public ShotTable(double[][] rows) {
        if (rows == null || rows.length == 0) {
            throw new IllegalArgumentException("The shot table needs at least one row");
        }
        range = new double[rows.length];
        velocity = new double[rows.length];
        for (int i = 0; i < rows.length; i++) {
            if (rows[i].length != 2) {
                throw new IllegalArgumentException("Shot table row " + i + " must be {range_in, velocity_tps}");
            }
            range[i] = rows[i][0];
            velocity[i] = rows[i][1];
            if (!(range[i] > 0.0) || !(velocity[i] > 0.0)) {
                throw new IllegalArgumentException("Shot table row " + i + " must have a positive range and velocity");
            }
            if (i > 0 && range[i] <= range[i - 1]) {
                throw new IllegalArgumentException("Shot table ranges must be strictly increasing (row " + i + ")");
            }
        }
    }

    /** The table the robot runs with: {@code BioBuzzConstants.Shooter.SHOT_TABLE}. */
    public static ShotTable fromConstants() {
        return new ShotTable(BioBuzzConstants.Shooter.SHOT_TABLE);
    }

    /** Number of rows (measured distances). */
    public int rows() {
        return range.length;
    }

    /** The shortest measured range, in inches. */
    public double minRange() {
        return range[0];
    }

    /** The longest measured range, in inches. */
    public double maxRange() {
        return range[range.length - 1];
    }

    /** True if the range is between the first and last rows, shrunk by {@code margin} (in) at each end. */
    public boolean inRange(double rangeIn, double margin) {
        return rangeIn >= range[0] + margin && rangeIn <= range[range.length - 1] - margin;
    }

    /** {@link #inRange(double, double)} with no margin: between the first and last measured rows, inclusive. */
    public boolean inRange(double rangeIn) {
        return inRange(rangeIn, 0.0);
    }

    /** Interpolated flywheel speed for a range, in ticks per second; clamps to the first/last row outside the table. */
    public double velocityAt(double rangeIn) {
        if (rangeIn <= range[0]) {
            return velocity[0];
        }
        int last = range.length - 1;
        if (rangeIn >= range[last]) {
            return velocity[last];
        }
        // First row at or beyond this range; the answer lies between it and the row before.
        int i = 1;
        while (range[i] < rangeIn) {
            i++;
        }
        // t: 0..1, how far the range is from the lower row toward the upper row.
        double t = (rangeIn - range[i - 1]) / (range[i] - range[i - 1]);
        return velocity[i - 1] + t * (velocity[i] - velocity[i - 1]);
    }
}
