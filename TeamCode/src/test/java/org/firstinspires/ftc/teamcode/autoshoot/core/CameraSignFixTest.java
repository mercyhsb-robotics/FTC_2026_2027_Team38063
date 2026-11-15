package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Checks the sign fixes for the Limelight's numbers ({@link CameraSignFix}) and that, together with {@link CameraModel}, an upside-down
 * camera whose numbers come from the upside-down sensor gives the SAME answer as an upright camera. Run with
 * {@code ./gradlew :TeamCode:testDebugUnitTest}.
 */
public class CameraSignFixTest {
    private static final double TOL = 1e-9;

    /**
     * Situation: the shipped switches (tx right-positive, ty up-positive, not rolled).
     * Expected: the angles pass through unchanged.
     * Why: that is the camera that needs no fix, and the default behavior of the code.
     */
    @Test
    public void noSwitchesChangeNothing() {
        assertArrayEquals(new double[]{12.5, -3.0}, CameraSignFix.angles(12.5, -3.0, true, true, false), TOL);
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, CameraSignFix.space(1.0, 2.0, 3.0, false), TOL);
    }

    /**
     * Situation: each single-axis switch, then the roll switch.
     * Expected: the single-axis switches flip only their own angle; the roll switch flips BOTH angles and the right and down parts of the
     * position (but never the forward part); two flips cancel out.
     * Why: an upside-down sensor flips left/right AND up/down together, and the distance out of the lens is the same either way.
     */
    @Test
    public void theSwitchesFlipTheRightThings() {
        assertArrayEquals(new double[]{-12.5, -3.0}, CameraSignFix.angles(12.5, -3.0, false, true, false), TOL);
        assertArrayEquals(new double[]{12.5, 3.0}, CameraSignFix.angles(12.5, -3.0, true, false, false), TOL);
        assertArrayEquals(new double[]{-12.5, 3.0}, CameraSignFix.angles(12.5, -3.0, true, true, true), TOL);
        assertArrayEquals(new double[]{12.5, 3.0}, CameraSignFix.angles(12.5, -3.0, false, true, true), TOL);
        assertArrayEquals(new double[]{-1.0, -2.0, 3.0}, CameraSignFix.space(1.0, 2.0, 3.0, true), TOL);
        double[] twice = CameraSignFix.space(-1.0, -2.0, 3.0, true);
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, twice, TOL);
    }

    /**
     * Situation: a tag sits at a known place behind the robot; a pretend UPRIGHT camera and a pretend UPSIDE-DOWN camera (which reports
     * the same scene with left/right and up/down turned around) both look at it.
     * Expected: after the roll fix the two give the same robot-frame position and the same direction.
     * Why: this is the whole promise of the roll switch: with it on, an upside-down camera is as good as an upright one.
     */
    @Test
    public void anUpsideDownCameraWithTheRollFixSeesTheSameWorld() {
        CameraModel camera = CameraModel.fromConstants();
        // A tag 40 in behind the robot's center, 6 in to its left, 50 in above the floor.
        double[] upright = camera.robotToCamera(-40.0, 6.0, 50.0);                       // {right, down, forward} of an upright camera
        double[] sensor = {-upright[0], -upright[1], upright[2]};                        // what the upside-down sensor reports
        double[] fixed = CameraSignFix.space(sensor[0], sensor[1], sensor[2], true);
        assertArrayEquals(upright, fixed, TOL);
        double[] robot = camera.cameraToRobot(fixed[0], fixed[1], fixed[2]);
        assertEquals(-40.0, robot[0], 1e-6);
        assertEquals(6.0, robot[1], 1e-6);
        assertEquals(50.0, robot[2], 1e-6);

        double[] txTyUpright = camera.txTyOf(-40.0, 6.0, 50.0);                           // {tx, ty} of an upright camera
        double[] txTySensor = {-txTyUpright[0], -txTyUpright[1]};                         // what the upside-down sensor reports
        // The single-axis switches are passed as plain true (the camera-independent convention) so this check always runs.
        double[] txTyFixed = CameraSignFix.angles(txTySensor[0], txTySensor[1], true, true, true);
        assertArrayEquals(txTyUpright, txTyFixed, TOL);
        // And the direction on the floor from the fixed angles is the direction to the tag as seen from the robot.
        double azimuth = camera.azimuthOf(txTyFixed[0], txTyFixed[1]);
        double[] lens = camera.cameraToRobot(0.0, 0.0, 0.0);
        assertEquals(Math.atan2(6.0 - lens[1], -40.0 - lens[0]), azimuth, 1e-6);
    }
}
