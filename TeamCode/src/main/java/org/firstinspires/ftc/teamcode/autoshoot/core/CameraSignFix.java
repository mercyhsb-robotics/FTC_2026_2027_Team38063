package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Fixes the Limelight signs for our UPSIDE-DOWN camera ({@code Vision.CAMERA_RESULTS_ROLLED_180} flips tx, ty and 3D position together).
 * After the fix: tx positive = tag RIGHT, ty positive = tag ABOVE image center, camera space = (right, down, forward).
 */
public final class CameraSignFix {
    private CameraSignFix() {
    }

    /**
     * Returns {tx, ty} in degrees (tx positive = right, ty positive = up) from the raw angles.
     *
     * @param txPositiveIsRight true if a positive raw tx already means right
     * @param tyPositiveIsUp true if a positive raw ty already means up
     * @param rolled180 true if the numbers come from the upside-down sensor
     */
    public static double[] angles(double txRaw, double tyRaw, boolean txPositiveIsRight, boolean tyPositiveIsUp, boolean rolled180) {
        double tx = txPositiveIsRight ? txRaw : -txRaw;
        double ty = tyPositiveIsUp ? tyRaw : -tyRaw;
        if (rolled180) {
            tx = -tx;
            ty = -ty;
        }
        return new double[]{tx, ty};
    }

    /** Returns {right, down, forward} as an upright camera would report them. {@code rolled180}: true for the upside-down sensor. */
    public static double[] space(double right, double down, double forward, boolean rolled180) {
        if (rolled180) {
            return new double[]{-right, -down, forward};
        }
        return new double[]{right, down, forward};
    }
}
