package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel;

/** Tests {@link ShovelCheck}: the FLOWER collect leaves room for the swinging shovel and stops in front of the plate and the bar. */
public class ConstantsCheckShovelCollectTest {
    private static final double STANDOFF = Shovel.COLLECT_STANDOFF_IN;
    private static final double DRIVE_IN = Shovel.COLLECT_DRIVE_IN_MAX_IN;
    private static final double ROLL = Shovel.COLLECT_ROLL_ALLOWANCE_IN;

    @After
    public void restore() {
        Shovel.COLLECT_STANDOFF_IN = STANDOFF;
        Shovel.COLLECT_DRIVE_IN_MAX_IN = DRIVE_IN;
        Shovel.COLLECT_ROLL_ALLOWANCE_IN = ROLL;
    }

    /** The errors with these settings (in). */
    private static String errors(double standoffIn, double driveInIn, double rollIn) {
        Shovel.COLLECT_STANDOFF_IN = standoffIn;
        Shovel.COLLECT_DRIVE_IN_MAX_IN = driveInIn;
        Shovel.COLLECT_ROLL_ALLOWANCE_IN = rollIn;
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ShovelCheck.checkCollect(r);
        return r.errors.toString();
    }

    private static String swingErrors(double standoffIn, double tolIn, double turnDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ShovelCheck.checkSwingGap(r, standoffIn, tolIn, turnDeg);
        return r.errors.toString();
    }

    @Test
    public void theShippedSettingsPass() {
        assertEquals("[]", errors(STANDOFF, DRIVE_IN, ROLL));
    }

    /** Kinetic's smallest gaps (before the shovel goes out and before it stows) are more than the swing past the front (4.42 in). */
    @Test
    public void kineticsSmallestGapsClearTheSwingingShovel() throws Exception {
        for (String gap : new String[]{"COLLECT_STANDOFF_IN", "CLEAR_BEFORE_STOW_IN"}) {
            double min = Shovel.class.getField(gap).getAnnotation(com.kinetic.KineticTunable.class).min();
            assertTrue(gap + " min " + min, min >= Robot.SHOVEL_SWING_REACH_IN - Robot.FRONT_EXTENT_IN);
        }
    }

    /** The swing (4.42 in) plus how far off the spot the shovel may go out, and its turned corner. */
    @Test
    public void theGapMustHoldTheSwingPlusTheLineUpTolerance() {
        assertTrue(swingErrors(5.0, 1.0, 4.0).contains("COLLECT_STANDOFF_IN = 5.00 in is too small"));
        assertEquals("[]", swingErrors(6.0, 1.0, 4.0));
        assertTrue(swingErrors(6.0, 2.0, 4.0).contains("FLOWER_LINEUP_TOL_IN = 2.00 in"));
        assertEquals("[]", swingErrors(5.5, 1.0, 0.0));
        assertTrue("the INIT check runs it", errors(3.0, 2.0, ROLL).contains("COLLECT_STANDOFF_IN = 3.00 in is too small"));
    }

    @Test
    public void aDriveInLongerThanTheStandoffIsAnError() {
        assertTrue(errors(STANDOFF, STANDOFF + 2.0, ROLL).contains("over the FLOWER plate"));
        assertFalse(errors(STANDOFF, STANDOFF, ROLL).contains("over the FLOWER plate"));
    }

    /** The planned-end tip is the plate edge plus standoff minus drive in minus the shovel past the front, and stays 0.25 in off the bar. */
    @Test
    public void theShovelTipStopsInFrontOfTheFlowerBar() {
        double tip = ShovelCheck.tipFromWallAfterDriveIn(STANDOFF, DRIVE_IN);
        assertEquals(FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + STANDOFF - DRIVE_IN - (Robot.SHOVEL_EXTENDED_REACH_IN - Robot.FRONT_EXTENT_IN),
                tip, 1e-9);
        double nearest = ShovelCheck.FLOWER_BAR_FACE_FROM_WALL_IN + ShovelCheck.SHOVEL_BAR_GAP_MIN_IN;
        assertTrue(tip + " in from the wall", tip >= nearest);
        assertFalse(errors(STANDOFF, DRIVE_IN + tip - nearest, ROLL).contains("vertical bar"));
        assertTrue(errors(STANDOFF, DRIVE_IN + tip - nearest + 0.05, ROLL).contains("vertical bar"));
        // The robot rolls on after the power cut, so a bigger roll allowance does not excuse a deeper end.
        assertTrue(errors(STANDOFF, DRIVE_IN + tip - nearest + 0.05, 2.0).contains("vertical bar"));
    }

    /** At or above the drive in, the power would be cut before the robot moves. */
    @Test
    public void theRollAllowanceMustBeLessThanTheDriveIn() {
        assertTrue(errors(STANDOFF, 2.0, 2.0).contains("is not less than the longest drive in"));
        assertTrue(errors(STANDOFF, 1.0, 1.5).contains("is not less than the longest drive in"));
        assertEquals("[]", errors(STANDOFF, 2.0, 1.99));
    }
}
