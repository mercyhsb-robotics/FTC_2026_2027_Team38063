package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link ConstantsCheck#checkShovelCollect}: the collect gaps leave room for the swinging shovel, and the drive in never puts
 * the front over the FLOWER plate.
 */
public class ConstantsCheckShovelCollectTest {
    /** Situation: the CAD shovel and front. Expected: the smallest allowed gap (4.5 in) is more than the swing past the front (4.42 in). */
    @Test
    public void theSmallestGapClearsTheSwingingShovel() {
        double swingPastFront = BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        assertTrue("4.5 in must clear " + swingPastFront + " in", ConstantsCheck.COLLECT_SWING_GAP_MIN_IN >= swingPastFront);
    }

    /** Situation: the shipped settings. Expected: no error. */
    @Test
    public void theShippedSettingsPass() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkShovelCollect(r);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
    }

    /** Situation: the shovel goes out 3 in from the plate, or stows 2 in from it. Expected: an error for each (the shovel would hit the FLOWER). */
    @Test
    public void aGapSmallerThanTheSwingIsAnError() {
        double standoff = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        double clear = BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN;
        try {
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = 3.0;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = 3.0;
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(r);
            assertTrue(r.errors.toString(), r.errors.toString().contains("Shovel.COLLECT_STANDOFF_IN ("));
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = standoff;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN = 2.0;
            ConstantsCheck.Report stow = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(stow);
            assertTrue(stow.errors.toString(), stow.errors.toString().contains("Shovel.CLEAR_BEFORE_STOW_IN ("));
        } finally {
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = standoff;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN = clear;
        }
    }

    /**
     * Situation: the shovel may go out 1 in (or 2 in) off the spot and 4 deg turned. Expected: a 5.0 in gap is an error (1 in toward
     * the FLOWER leaves 4.0 in, less than the 4.42 in swing); 6.0 in passes with 1 in and fails with 2 in; turned 0 deg needs less.
     */
    @Test
    public void theGapMustHoldTheSwingPlusTheLineUpTolerance() {
        assertTrue(errorsFor(5.0, 1.0, 4.0).contains("COLLECT_STANDOFF_IN = 5.00 in is too small"));
        assertTrue(errorsFor(6.0, 1.0, 4.0).isEmpty());
        assertTrue(errorsFor(6.0, 2.0, 4.0).contains("FLOWER_LINEUP_TOL_IN = 2.00 in"));
        assertTrue(errorsFor(5.5, 1.0, 0.0).isEmpty());
    }

    private static String errorsFor(double standoffIn, double tolIn, double turnDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkCollectSwingGap(r, standoffIn, tolIn, turnDeg);
        return r.errors.isEmpty() ? "" : r.errors.toString();
    }

    /** Situation: a drive in 2 in longer than the standoff. Expected: an error (the front would end over the plate); equal is fine. */
    @Test
    public void aDriveInLongerThanTheStandoffIsAnError() {
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        try {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + 2.0;
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(r);
            assertTrue(r.errors.toString(), r.errors.toString().contains("over the FLOWER plate"));
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
            ConstantsCheck.Report equal = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(equal);
            assertFalse(equal.errors.toString(), equal.errors.toString().contains("over the FLOWER plate"));
        } finally {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
        }
    }

    /**
     * Situation (user, 2026-12-18): the bar face is 1.5 in from the wall. Expected: the shipped drive in (7.0 in) cuts the power with
     * the extended tip about 2.75 in from the wall (1.25 in in front of the bar) and plans the end, where the robot rests after the
     * 0.5 in roll allowance, at 2.25 in; 8 in (tip 1.25 in, into the bar) is an error, and so is a planned-end tip 0.2 in off it.
     */
    @Test
    public void theShovelTipStopsInFrontOfTheFlowerBar() {
        double tip = ConstantsCheck.shovelTipFromWallAfterDriveIn(BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN);
        org.junit.Assert.assertEquals("shipped planned-end tip from the wall", 2.25, tip, 0.01);
        double cutTip = ConstantsCheck.shovelTipFromWallAfterDriveIn(BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN,
                BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN - BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN);
        org.junit.Assert.assertEquals("shipped tip from the wall where the power is cut", 2.75, cutTip, 0.01);
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        try {
            // the second: the planned-end tip 1.7 in from the wall, 0.2 in in front of the bar face
            for (double tooDeep : new double[] {8.0, driveIn + (tip - 1.7)}) {
                BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = tooDeep;
                ConstantsCheck.Report r = new ConstantsCheck.Report();
                ConstantsCheck.checkShovelCollect(r);
                assertTrue(tooDeep + ": " + r.errors, r.errors.toString().contains("vertical bar"));
            }
        } finally {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
        }
    }

    /**
     * Situation: the bar check with a bigger roll allowance (2 in, Kinetic's max). Expected: it still checks the planned end, not the
     * shorter power cut: a planned-end tip 0.2 in off the bar is still an error (the robot rolls on to about the planned end).
     */
    @Test
    public void theBarCheckDoesNotCreditTheRollAllowance() {
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        double roll = BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN;
        double tip = ConstantsCheck.shovelTipFromWallAfterDriveIn(BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, driveIn);
        try {
            BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN = 2.0;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn + (tip - 1.7);
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(r);
            assertTrue(r.errors.toString(), r.errors.toString().contains("vertical bar"));
        } finally {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN = roll;
        }
    }

    /**
     * Situation: the roll allowance at or above the longest drive in (2 in with a 2 in drive in; 1.5 in with 1 in), then just under.
     * Expected: an error while it is not less (the drive in would cut the power before it moves); none just under; outside 0-2 in
     * the one-setting error.
     */
    @Test
    public void theRollAllowanceMustBeLessThanTheDriveIn() {
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        double roll = BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN;
        try {
            double[][] refused = {{2.0, 2.0}, {1.0, 1.5}};
            for (double[] c : refused) {
                BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = c[0];
                BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN = c[1];
                ConstantsCheck.Report r = new ConstantsCheck.Report();
                ConstantsCheck.checkShovelCollect(r);
                assertTrue(c[0] + "/" + c[1] + ": " + r.errors, r.errors.toString().contains("is not less than the longest drive in"));
            }
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = 2.0;
            BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN = 1.99;
            ConstantsCheck.Report under = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(under);
            assertTrue(under.errors.toString(), under.errors.isEmpty());
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            for (double outside : new double[] {-0.01, 2.01}) {
                BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN = outside;
                ConstantsCheck.Report r = new ConstantsCheck.Report();
                ConstantsCheck.checkShovelCollect(r);
                assertTrue(outside + ": " + r.errors, r.errors.toString().contains("Shovel.COLLECT_ROLL_ALLOWANCE_IN ("));
            }
        } finally {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN = roll;
        }
    }
}
