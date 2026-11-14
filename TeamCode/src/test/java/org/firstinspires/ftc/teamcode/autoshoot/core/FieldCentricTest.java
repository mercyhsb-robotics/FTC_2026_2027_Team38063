package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Checks the maths of field-centric driving ({@link FieldCentric}): a stick push in FIELD directions is turned into the push the robot's
 * own wheels need. Run with {@code ./gradlew :TeamCode:testDebugUnitTest}.
 *
 * <p>Conventions (same as the class): x = right, y = forward (away from the driver); the heading is in radians, counter-clockwise positive,
 * 0 = the robot faces away from the driver. The picture to keep in mind: the driver stands behind the robot at heading 0; after the robot
 * turns counter-clockwise by 90 degrees it faces the field's LEFT, so field-forward is to the robot's RIGHT.
 */
public class FieldCentricTest {
    private static final double TOL = 1e-9;

    /**
     * Situation: the robot has not turned (heading 0).
     * Expected: the push is unchanged: forward stays forward, right stays right.
     * Why: field-centric and robot-centric are the same while the robot faces away from the driver.
     */
    @Test
    public void atHeadingZeroNothingChanges() {
        FieldCentric.Push forward = FieldCentric.toRobotFrame(0.0, 1.0, 0.0);
        assertEquals(0.0, forward.right, TOL);
        assertEquals(1.0, forward.forward, TOL);
        FieldCentric.Push right = FieldCentric.toRobotFrame(1.0, 0.0, 0.0);
        assertEquals(1.0, right.right, TOL);
        assertEquals(0.0, right.forward, TOL);
    }

    /**
     * Situation: the robot has turned 90 degrees counter-clockwise (it faces the field's left) and the driver pushes the stick forward.
     * Expected: the robot must STRAFE RIGHT (field forward is to its right): right = 1, forward = 0.
     * Why: this is the whole point of field-centric driving, and the sign that is easiest to get backwards.
     */
    @Test
    public void turnedCounterClockwiseTheFieldForwardIsTheRobotsRight() {
        FieldCentric.Push p = FieldCentric.toRobotFrame(0.0, 1.0, Math.PI / 2.0);
        assertEquals(1.0, p.right, TOL);
        assertEquals(0.0, p.forward, TOL);
    }

    /**
     * Situation: the robot has turned 90 degrees clockwise (it faces the field's right) and the driver pushes forward.
     * Expected: the robot must strafe LEFT (right = -1, forward = 0).
     * Why: the mirror of the previous case: turning the other way must give the opposite strafe.
     */
    @Test
    public void turnedClockwiseTheFieldForwardIsTheRobotsLeft() {
        FieldCentric.Push p = FieldCentric.toRobotFrame(0.0, 1.0, -Math.PI / 2.0);
        assertEquals(-1.0, p.right, TOL);
        assertEquals(0.0, p.forward, TOL);
    }

    /**
     * Situation: the robot faces the driver (heading 180 degrees).
     * Expected: forward becomes backward and right becomes left.
     * Why: the robot's front points at the driver, so field-forward is behind it and field-right is to its left.
     */
    @Test
    public void facingTheDriverEverythingIsMirrored() {
        FieldCentric.Push forward = FieldCentric.toRobotFrame(0.0, 1.0, Math.PI);
        assertEquals(0.0, forward.right, TOL);
        assertEquals(-1.0, forward.forward, TOL);
        FieldCentric.Push right = FieldCentric.toRobotFrame(1.0, 0.0, Math.PI);
        assertEquals(-1.0, right.right, TOL);
        assertEquals(0.0, right.forward, TOL);
    }

    /**
     * Situation: the robot faces the field's left (heading +90 degrees) and the driver pushes the stick to the right.
     * Expected: the robot must drive BACKWARD (right = 0, forward = -1).
     * Why: field-right is behind a robot that faces field-left.
     */
    @Test
    public void facingLeftAPushToTheRightMakesTheRobotReverse() {
        FieldCentric.Push p = FieldCentric.toRobotFrame(1.0, 0.0, Math.PI / 2.0);
        assertEquals(0.0, p.right, TOL);
        assertEquals(-1.0, p.forward, TOL);
    }

    /**
     * Situation: many stick pushes at many headings, including diagonals and half pushes.
     * Expected: the length of the push never changes, and turning by the opposite heading gives the original push back.
     * Why: field-centric driving only changes the DIRECTION; the robot must not speed up or slow down as it turns, and the two turns must
     * be exact opposites.
     */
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

    /**
     * Situation: the heading reset hold time is checked with good and bad values.
     * Expected: the shipped value passes; zero, a negative value and anything above 5 seconds are reported by name.
     * Why: zero would reset the heading on a brush of the button, which would turn the controls in the middle of a match.
     */
    @Test
    public void theHeadingResetHoldTimeIsChecked() {
        ConstantsCheck.Report good = new ConstantsCheck.Report();
        ConstantsCheck.checkHeadingReset(good, BioBuzzConstants.Manual.HEADING_RESET_HOLD_SEC);
        assertTrue(good.errors.toString(), good.errors.isEmpty());
        for (double bad : new double[]{0.0, -1.0, 6.0}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkHeadingReset(r, bad);
            assertTrue("expected an error for " + bad + ": " + r.errors, r.errors.toString().contains("HEADING_RESET_HOLD_SEC"));
        }
    }
}
