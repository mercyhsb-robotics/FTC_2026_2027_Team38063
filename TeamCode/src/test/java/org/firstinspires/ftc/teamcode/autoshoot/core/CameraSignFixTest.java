package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link CameraSignFix}, and that with {@link CameraModel} an upside-down camera gives the SAME answer as an upright one.
 */
public class CameraSignFixTest {
    private static final double TOL = 1e-9;

    /** Situation: the shipped switches (tx right-positive, ty up-positive, not rolled). Expected: angles pass through unchanged. */
    @Test
    public void noSwitchesChangeNothing() {
        assertArrayEquals(new double[]{12.5, -3.0}, CameraSignFix.angles(12.5, -3.0, true, true, false), TOL);
        assertArrayEquals(new double[]{1.0, 2.0, 3.0}, CameraSignFix.space(1.0, 2.0, 3.0, false), TOL);
    }

    /**
     * Situation: each single-axis switch, then the roll switch.
     * Expected: a single-axis switch flips only its own angle; roll flips both angles and the right and down position parts; two cancel.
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
     * Situation: a tag behind the robot seen by an UPRIGHT and an UPSIDE-DOWN camera.
     * Expected: after the roll fix both give the same robot-frame position and direction.
     */
    @Test
    public void anUpsideDownCameraWithTheRollFixSeesTheSameWorld() {
        CameraModel camera = CameraModel.fromConstants();
        // A tag 40 in behind the robot's center, 6 in to its left, 50 in above the floor.
        double[] upright = camera.robotToCamera(-40.0, 6.0, 50.0); // {right, down, forward} of an upright camera
        double[] sensor = {-upright[0], -upright[1], upright[2]}; // What the upside-down sensor reports.
        double[] fixed = CameraSignFix.space(sensor[0], sensor[1], sensor[2], true);
        assertArrayEquals(upright, fixed, TOL);
        double[] robot = camera.cameraToRobot(fixed[0], fixed[1], fixed[2]);
        assertEquals(-40.0, robot[0], 1e-6);
        assertEquals(6.0, robot[1], 1e-6);
        assertEquals(50.0, robot[2], 1e-6);

        double[] txTyUpright = camera.txTyOf(-40.0, 6.0, 50.0); // {tx, ty} of an upright camera
        double[] txTySensor = {-txTyUpright[0], -txTyUpright[1]}; // What the upside-down sensor reports.
        // Single-axis switches are plain true (camera-independent), so this check always runs.
        double[] txTyFixed = CameraSignFix.angles(txTySensor[0], txTySensor[1], true, true, true);
        assertArrayEquals(txTyUpright, txTyFixed, TOL);
        // The floor direction from the fixed angles points at the tag.
        double azimuth = camera.azimuthOf(txTyFixed[0], txTyFixed[1]);
        double[] lens = camera.cameraToRobot(0.0, 0.0, 0.0);
        assertEquals(Math.atan2(6.0 - lens[1], -40.0 - lens[0]), azimuth, 1e-6);
    }
}
