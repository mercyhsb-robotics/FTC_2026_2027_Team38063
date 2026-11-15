package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Sign fixes for the numbers the Limelight reports, as plain functions (no FTC SDK, so unit tests can check them on a PC).
 *
 * <p>Our camera hangs UPSIDE DOWN. Depending on the pipeline's orientation setting, the Limelight's numbers either already come out as if
 * the camera were upright (nothing to fix), or they come straight from the upside-down sensor. In that second case EVERYTHING that has a
 * left/right or up/down in it is backwards together: the angles {@code tx} and {@code ty}, and the sideways and vertical parts of the 3D
 * position of a tag. {@code Vision.CAMERA_RESULTS_ROLLED_180} fixes all of them with one switch, so the angles and the 3D position can never
 * disagree with each other. (The two single-axis switches {@code TX_POSITIVE_IS_RIGHT} and {@code TY_POSITIVE_IS_UP} are for a camera
 * whose sign convention is odd for one angle only.)
 *
 * <p>After these fixes the rest of the code can rely on: {@code tx} positive = tag to the RIGHT of the image, {@code ty} positive = tag
 * ABOVE the center of the image, and camera space = (right, down, forward) as seen by an UPRIGHT camera.
 */
public final class CameraSignFix {
    private CameraSignFix() {
    }

    /**
     * The angles with their signs fixed.
     *
     * @param txRaw the Limelight's horizontal angle, degrees
     * @param tyRaw the Limelight's vertical angle, degrees
     * @param txPositiveIsRight true if a positive raw tx means the tag is to the right of the image (the shipped assumption)
     * @param tyPositiveIsUp true if a positive raw ty means the tag is above the center of the image
     * @param rolled180 true if the numbers come from an upside-down sensor (everything left/right and up/down is backwards)
     * @return {tx (right positive), ty (up positive)} in degrees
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

    /**
     * A tag's position in camera space with the sensor's roll taken out.
     *
     * @param right to the right of the lens axis, as reported
     * @param down below the lens axis, as reported
     * @param forward out of the lens along its axis, as reported
     * @param rolled180 true if the numbers come from an upside-down sensor
     * @return {right, down, forward} as an upright camera would report them
     */
    public static double[] space(double right, double down, double forward, boolean rolled180) {
        if (rolled180) {
            return new double[]{-right, -down, forward};
        }
        return new double[]{right, down, forward};
    }
}
