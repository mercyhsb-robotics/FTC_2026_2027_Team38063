package org.firstinspires.ftc.teamcode.logic.driving;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * Checks each IMU heading read for field-centric drive. Plain Java, no FTC SDK, so a unit test can check it.
 * A failed read (NaN or infinite) keeps the last good heading. Too many failed reads in a row = IMU LOST.
 * Enough good reads in a row end IMU LOST; if the heading moved too far while lost, {@link #jumped()} says so.
 */
public final class ImuReadGuard {
    // Failed reads in a row that mean the IMU is lost.
    private final int lostAfter;
    // Good reads in a row that end IMU LOST.
    private final int backAfter;
    // Biggest heading change (rad) while lost that still counts as "no jump".
    private final double maxJumpRad;
    // Last good heading (rad).
    private double headingRad;
    // Last good heading (rad) just before IMU LOST.
    private double headingAtLossRad;
    // All failed reads, failed reads in a row, and good reads in a row while lost.
    private int failures;
    private int failuresInARow;
    private int goodInARow;
    private boolean lost;
    // True only for the read that ended IMU LOST.
    private boolean justBack;
    // True if the heading jumped while lost; cleared by zeroed().
    private boolean jumped;

    /**
     * {@code lostAfter} = failed reads in a row before IMU LOST; {@code backAfter} = good reads in a row that end it (both at least 1);
     * {@code maxJumpRad} = biggest heading change (rad) while lost that is not a jump.
     */
    public ImuReadGuard(int lostAfter, int backAfter, double maxJumpRad) {
        this.lostAfter = Math.max(1, lostAfter);
        this.backAfter = Math.max(1, backAfter);
        this.maxJumpRad = maxJumpRad;
    }

    /** Takes one heading read (rad). Returns true if it was good. */
    public boolean read(double readRad) {
        justBack = false;
        if (Double.isNaN(readRad) || Double.isInfinite(readRad)) {
            failures++;
            failuresInARow++;
            goodInARow = 0;
            if (!lost && failuresInARow >= lostAfter) {
                lost = true;
                headingAtLossRad = headingRad;
            }
            return false;
        }
        failuresInARow = 0;
        headingRad = readRad;
        if (lost) {
            goodInARow++;
            if (goodInARow >= backAfter) {
                lost = false;
                justBack = true;
                goodInARow = 0;
                jumped = Angles.distance(headingAtLossRad, readRad) > maxJumpRad;
            }
        }
        return true;
    }

    /** The heading was just zeroed: the last good heading is now 0, and an old jump no longer matters. */
    public void zeroed() {
        headingRad = 0.0;
        headingAtLossRad = 0.0;
        jumped = false;
    }

    /** Last good heading (rad); 0 before the first good read. */
    public double headingRad() {
        return headingRad;
    }

    /** All failed reads so far. */
    public int failures() {
        return failures;
    }

    /** True from too many failed reads in a row until enough good reads in a row. */
    public boolean lost() {
        return lost;
    }

    /** True only right after the read that ended IMU LOST. */
    public boolean justBack() {
        return justBack;
    }

    /** True if, when the IMU came back, the heading was more than the limit away from the heading before the loss. Zeroing clears it. */
    public boolean jumped() {
        return jumped;
    }

    /** True if drive should go back to field-centric now: the IMU just came back, it was field-centric before the loss, and no jump. */
    public boolean backToFieldCentric(boolean fieldCentricBeforeLoss) {
        return justBack && fieldCentricBeforeLoss && !jumped;
    }
}
