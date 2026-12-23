package org.firstinspires.ftc.teamcode.logic.driving;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * Checks each IMU heading read for field-centric drive. A failed read (NaN or infinite) keeps the last good heading; too many in a row =
 * IMU LOST, until enough good reads in a row. {@link #jumped()} says if the heading moved too far while lost.
 */
public final class ImuReadGuard {
    private final int lostAfter;
    private final int backAfter;
    private final double maxJumpRad;
    private double headingRad;
    // Last good heading (rad) just before IMU LOST.
    private double headingAtLossRad;
    private int failures;
    private int failuresInARow;
    private int goodInARow;
    private boolean lost;
    private boolean justBack;
    private boolean jumped;

    /** {@code maxJumpRad} = biggest heading change (rad) while lost that is not a jump. */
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

    /** The heading was just zeroed: an old jump no longer matters. */
    public void zeroed() {
        headingRad = 0.0;
        headingAtLossRad = 0.0;
        jumped = false;
    }

    /** Last good heading (rad); 0 before the first good read. */
    public double headingRad() {
        return headingRad;
    }

    public int failures() {
        return failures;
    }

    public boolean lost() {
        return lost;
    }

    /** True only right after the read that ended IMU LOST. */
    public boolean justBack() {
        return justBack;
    }

    /** True if the heading had jumped when the IMU came back. Zeroing clears it. */
    public boolean jumped() {
        return jumped;
    }

    /** True if drive should go back to field-centric now: the IMU just came back without a jump. */
    public boolean backToFieldCentric(boolean fieldCentricBeforeLoss) {
        return justBack && fieldCentricBeforeLoss && !jumped;
    }
}
