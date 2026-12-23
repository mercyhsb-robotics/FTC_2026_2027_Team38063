package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shooter;

/**
 * TeleOp pre-spin: while nothing uses the flywheel, spin it to the shot-table speed whenever the camera saw our UP cell lately and close
 * enough, so RT starts with a fast wheel. The gate stays closed and the feeder off. Units: s, in, ticks/s.
 */
public final class PreSpin {

    public static final class Config {
        public boolean enabled;
        /** Only when the UP cell's aim point is at most this far from the ball exit (in). */
        public double maxRangeIn;
        /** Keep the speed this long after the last good sighting (s). */
        public double holdSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.enabled = AutoShoot.PRESPIN_ENABLED;
            c.maxRangeIn = AutoShoot.PRESPIN_MAX_RANGE_IN;
            c.holdSec = AutoShoot.PRESPIN_HOLD_SEC;
            return c;
        }
    }

    private final Config cfg;
    private final ShotTable table;
    private double lastGoodSec;
    private double tps;

    public PreSpin(Config cfg, ShotTable table) {
        this.cfg = cfg;
        this.table = table;
    }

    /** True if something else uses the flywheel (or may in a moment). */
    public static boolean flywheelInUse(boolean shootButtonHeld, boolean handShootHeld, boolean unjamHeld, boolean parkActive,
                                        boolean flowerActive, boolean autoShootActive) {
        return shootButtonHeld || handShootHeld || unjamHeld || parkActive || flowerActive || autoShootActive;
    }

    /**
     * One loop; returns the flywheel speed to keep (ticks/s; 0 = brake). {@code inUse} stops it at once. {@code seenRangeIn}: the range
     * of the camera's fresh view of our UP cell, NaN if there is none.
     */
    public double update(double nowSec, boolean inUse, double seenRangeIn) {
        if (!cfg.enabled || inUse) {
            reset();
        } else if (seenRangeIn <= cfg.maxRangeIn) {
            lastGoodSec = nowSec;
            // the shot's range is kept inside the table by the same margin
            double m = Shooter.RANGE_MARGIN_IN;
            tps = table.velocityAt(Math.max(table.minRange() + m, Math.min(table.maxRange() - m, seenRangeIn)));
        } else if (nowSec - lastGoodSec > cfg.holdSec) {
            reset();
        }
        return tps;
    }

    /** Stops the pre-spin. BioBuzzRobot calls it after a loop error. */
    public void reset() {
        tps = 0.0;
    }

    /** True while the last update asked for a pre-spin. */
    public boolean active() {
        return tps > 0.0;
    }
}
