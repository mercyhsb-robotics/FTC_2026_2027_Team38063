package org.firstinspires.ftc.teamcode.logic.vision;

/**
 * Fixes the Limelight signs for our UPSIDE-DOWN camera. After the fix: tx + = tag RIGHT, ty + = tag ABOVE the image center, camera space =
 * (right, down, forward).
 */
public final class CameraSignFix {
    private CameraSignFix() {
    }

    /** {tx, ty} (deg). {@code rolled180}: the numbers come from the upside-down sensor. */
    public static double[] angles(double txRaw, double tyRaw, boolean txPositiveIsRight, boolean tyPositiveIsUp, boolean rolled180) {
        double tx = txPositiveIsRight ? txRaw : -txRaw;
        double ty = tyPositiveIsUp ? tyRaw : -tyRaw;
        if (rolled180) {
            tx = -tx;
            ty = -ty;
        }
        return new double[]{tx, ty};
    }

    /** {right, down, forward} as an upright camera would report them. */
    public static double[] space(double right, double down, double forward, boolean rolled180) {
        return rolled180 ? new double[]{-right, -down, forward} : new double[]{right, down, forward};
    }
}
