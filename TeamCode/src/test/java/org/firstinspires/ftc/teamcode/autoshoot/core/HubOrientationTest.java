package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Checks the Control Hub mounting settings (which way the hub's logo face and its USB edge point on the robot), which the gyroscope needs for
 * field-centric driving. Run with {@code ./gradlew :TeamCode:testDebugUnitTest}.
 *
 * <p>The hub, seen from the front with the "Control Hub" text upright, has its USB ports on the TOP edge, its motor / encoder ports on the
 * LEFT edge and its I2C ports on the RIGHT edge (the FTC docs say the hub's X axis points to the I2C ports and its Y axis to the USB ports).
 * The team's hub stands on a short edge with the text facing out to the robot's LEFT and the motor / encoder ports on TOP.
 */
public class HubOrientationTest {

    /**
     * Situation: the shipped settings.
     * Expected: the logo faces LEFT and the USB ports face BACKWARD, and the startup check accepts the pair.
     * Why: it is what the team told us about the hub; a typo here would turn the field-centric heading the wrong way.
     */
    @Test
    public void theShippedMountIsLogoLeftUsbBackwardAndPassesTheCheck() {
        assertEquals(HubFacing.LEFT, BioBuzzConstants.Hardware.HUB_LOGO_FACING);
        assertEquals(HubFacing.BACKWARD, BioBuzzConstants.Hardware.HUB_USB_FACING);
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkHubOrientation(r, BioBuzzConstants.Hardware.HUB_LOGO_FACING, BioBuzzConstants.Hardware.HUB_USB_FACING);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
    }

    /**
     * Situation: pairs of directions on the same line (equal or opposite) and missing settings.
     * Expected: they are reported by name; every pair on different lines passes.
     * Why: the hub's logo face and its USB edge are at right angles, and the SDK refuses a pair that is not.
     */
    @Test
    public void onlyPairsAtRightAnglesAreAccepted() {
        for (HubFacing logo : HubFacing.values()) {
            for (HubFacing usb : HubFacing.values()) {
                ConstantsCheck.Report r = new ConstantsCheck.Report();
                ConstantsCheck.checkHubOrientation(r, logo, usb);
                assertEquals(logo + " with " + usb, HubFacing.atRightAngles(logo, usb), r.errors.isEmpty());
                if (!r.errors.isEmpty()) {
                    assertTrue(r.errors.toString(), r.errors.toString().contains("HUB_LOGO_FACING"));
                }
            }
        }
        ConstantsCheck.Report missing = new ConstantsCheck.Report();
        ConstantsCheck.checkHubOrientation(missing, null, HubFacing.UP);
        assertFalse(missing.errors.isEmpty());
        assertFalse(HubFacing.atRightAngles(HubFacing.UP, HubFacing.DOWN));
        assertFalse(HubFacing.atRightAngles(HubFacing.LEFT, HubFacing.LEFT));
        assertTrue(HubFacing.atRightAngles(HubFacing.LEFT, HubFacing.BACKWARD));
    }

    /**
     * Situation: the hub's own axes worked out from the shipped mount, in robot directions (x = right, y = forward, z = up).
     * Expected: the hub's Z axis (out of the logo face) points LEFT, its Y axis (toward the USB ports) points BACKWARD, and its X axis (toward the
     * I2C ports) points DOWN, so the motor / encoder edge (the opposite side, minus X) points UP, as the team described.
     * Why: it documents and checks the one assumption behind the shipped mount: where the motor ports are on the hub. If a student finds a different
     * layout on the real hub, this test and the two settings must change together.
     */
    @Test
    public void theMotorPortsEdgeOfTheShippedMountPointsUp() {
        double[] z = vector(BioBuzzConstants.Hardware.HUB_LOGO_FACING);
        double[] y = vector(BioBuzzConstants.Hardware.HUB_USB_FACING);
        double[] x = cross(y, z);          // right-handed: x = y cross z
        assertArrayEquals("hub Z (out of the logo face) points LEFT", vector(HubFacing.LEFT), z, 1e-9);
        assertArrayEquals("hub Y (toward the USB ports) points BACKWARD", vector(HubFacing.BACKWARD), y, 1e-9);
        assertArrayEquals("hub X (toward the I2C ports) points DOWN", vector(HubFacing.DOWN), x, 1e-9);
        double[] motorEdge = {-x[0], -x[1], -x[2]};
        assertArrayEquals("the motor / encoder ports edge (minus X) points UP", vector(HubFacing.UP), motorEdge, 1e-9);
    }

    // The direction as a vector in robot coordinates: x = right, y = forward, z = up.
    private static double[] vector(HubFacing f) {
        switch (f) {
            case UP:
                return new double[]{0.0, 0.0, 1.0};
            case DOWN:
                return new double[]{0.0, 0.0, -1.0};
            case LEFT:
                return new double[]{-1.0, 0.0, 0.0};
            case RIGHT:
                return new double[]{1.0, 0.0, 0.0};
            case FORWARD:
                return new double[]{0.0, 1.0, 0.0};
            default:
                return new double[]{0.0, -1.0, 0.0};
        }
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[]{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }
}
