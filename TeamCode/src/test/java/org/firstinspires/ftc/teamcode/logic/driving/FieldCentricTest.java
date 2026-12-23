package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;

/**
 * Tests {@link FieldCentric}: a stick push in FIELD directions becomes the push the robot's wheels need.
 * x = right, y = forward (away from the driver); heading in radians, counter-clockwise positive, 0 = the robot faces away from the driver.
 */
public class FieldCentricTest {
    private static final double TOL = 1e-9;

    /** The robot has not turned (heading 0): the push is unchanged: forward stays forward, right stays right. */
    @Test
    public void atHeadingZeroNothingChanges() {
        FieldCentric.Push forward = FieldCentric.toRobotFrame(0.0, 1.0, 0.0);
        assertEquals(0.0, forward.right, TOL);
        assertEquals(1.0, forward.forward, TOL);
        FieldCentric.Push right = FieldCentric.toRobotFrame(1.0, 0.0, 0.0);
        assertEquals(1.0, right.right, TOL);
        assertEquals(0.0, right.forward, TOL);
    }

    /** Turned 90 degrees counter-clockwise (faces the field's left), stick pushed forward: the robot STRAFES RIGHT (right = 1, forward = 0). */
    @Test
    public void turnedCounterClockwiseTheFieldForwardIsTheRobotsRight() {
        FieldCentric.Push p = FieldCentric.toRobotFrame(0.0, 1.0, Math.PI / 2.0);
        assertEquals(1.0, p.right, TOL);
        assertEquals(0.0, p.forward, TOL);
    }

    /** Turned 90 degrees clockwise (faces the field's right), stick pushed forward: the robot strafes LEFT (right = -1, forward = 0). */
    @Test
    public void turnedClockwiseTheFieldForwardIsTheRobotsLeft() {
        FieldCentric.Push p = FieldCentric.toRobotFrame(0.0, 1.0, -Math.PI / 2.0);
        assertEquals(-1.0, p.right, TOL);
        assertEquals(0.0, p.forward, TOL);
    }

    /** The robot faces the driver (heading 180 degrees): forward becomes backward and right becomes left. */
    @Test
    public void facingTheDriverEverythingIsMirrored() {
        FieldCentric.Push forward = FieldCentric.toRobotFrame(0.0, 1.0, Math.PI);
        assertEquals(0.0, forward.right, TOL);
        assertEquals(-1.0, forward.forward, TOL);
        FieldCentric.Push right = FieldCentric.toRobotFrame(1.0, 0.0, Math.PI);
        assertEquals(-1.0, right.right, TOL);
        assertEquals(0.0, right.forward, TOL);
    }

    /** The robot faces the field's left (heading +90 degrees), stick pushed right: the robot drives BACKWARD (right = 0, forward = -1). */
    @Test
    public void facingLeftAPushToTheRightMakesTheRobotReverse() {
        FieldCentric.Push p = FieldCentric.toRobotFrame(1.0, 0.0, Math.PI / 2.0);
        assertEquals(0.0, p.right, TOL);
        assertEquals(-1.0, p.forward, TOL);
    }

    /** The push length never changes; turning by the opposite heading undoes the turn. */
    @Test
    public void theLengthIsKeptAndTheOppositeHeadingUndoesTheTurn() {
        double[][] pushes = {{1.0, 0.0}, {0.0, 1.0}, {0.7, 0.7}, {-0.3, 0.9}, {0.5, -0.5}, {0.0, 0.0}};
        for (double[] push : pushes) {
            for (int degrees = -360; degrees <= 360; degrees += 15) {
                double heading = Math.toRadians(degrees);
                FieldCentric.Push turned = FieldCentric.toRobotFrame(push[0], push[1], heading);
                assertEquals("length at " + degrees + " degrees", Math.hypot(push[0], push[1]), Math.hypot(turned.right, turned.forward), TOL);
                FieldCentric.Push back = FieldCentric.toRobotFrame(turned.right, turned.forward, -heading);
                assertEquals("right after undoing " + degrees, push[0], back.right, TOL);
                assertEquals("forward after undoing " + degrees, push[1], back.forward, TOL);
            }
        }
    }

    /** The heading reset hold time with good and bad values: the shipped value passes; zero, negative and above 5 seconds are reported by name. */
    @Test
    public void theHeadingResetHoldTimeIsChecked() {
        ConstantsCheck.Report good = new ConstantsCheck.Report();
        ConstantsCheck.checkHeadingReset(good, BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC);
        assertTrue(good.errors.toString(), good.errors.isEmpty());
        for (double bad : new double[]{0.0, -1.0, 6.0}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkHeadingReset(r, bad);
            assertTrue("expected an error for " + bad + ": " + r.errors, r.errors.toString().contains("HEADING_RESET_HOLD_SEC"));
        }
    }
}
