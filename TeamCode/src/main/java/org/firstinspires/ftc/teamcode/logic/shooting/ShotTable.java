package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;

/** Flywheel speed (ticks/s) for a range (in) from ball exit to cell aim point: straight lines between measured rows. */
public final class ShotTable {
    // range[i] goes with velocity[i]
    private final double[] range;
    private final double[] velocity;

    /** Each row is {range_in, velocity_tps}, with strictly increasing range; throws on a bad table ({@link ConstantsCheck} runs it). */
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

    /** The shortest measured range, in inches. */
    public double minRange() {
        return range[0];
    }

    /** The longest measured range, in inches. */
    public double maxRange() {
        return range[range.length - 1];
    }

    /** True if the range is between the first and last rows, inclusive. */
    public boolean inRange(double rangeIn) {
        return rangeIn >= minRange() && rangeIn <= maxRange();
    }

    /** Flywheel speed for a range (ticks/s); the first or last row's outside the table. */
    public double velocityAt(double rangeIn) {
        if (rangeIn <= minRange()) {
            return velocity[0];
        }
        if (rangeIn >= maxRange()) {
            return velocity[velocity.length - 1];
        }
        // first row at or beyond this range
        int i = 1;
        while (range[i] < rangeIn) {
            i++;
        }
        double t = (rangeIn - range[i - 1]) / (range[i] - range[i - 1]);
        return velocity[i - 1] + t * (velocity[i] - velocity[i - 1]);
    }
}
