package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.junit.Test;

/**
 * Camera-only auto-aim: no field map, no start pose, no approach path. The Limelight finds the UP cell, steers to the wanted range and
 * aims; the Pinpoint only carries the aim point while no tag is in view. Run in the closed-loop {@link ShootWorld}.
 */
public class CameraOnlyAutoAimTest {
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;

    /** A RED robot 5 in farther from the HIVE than the anchor spot and turned 5 degrees, camera-only. */
    private ShootWorld offTheAnchor() {
        Pose2 start = Pose2.ofDegrees(BioBuzzConstants.Controls.DEFAULT_START_X_IN + 3.0,
                BioBuzzConstants.Controls.DEFAULT_START_Y_IN + 5.0, BioBuzzConstants.Controls.DEFAULT_START_HEADING_DEG + 5.0);
        ShootWorld s = new ShootWorld(Alliance.RED, start);
        s.ctrlCfg.cameraOnly = true;
        return s;
    }

    /**
     * Situation: the camera sees the UP cell from 5 in too far and 5 degrees off; the shoot button is held.
     * Expected: no PLAN-to-APPROACH drive at all (it goes straight to ALIGN), the camera steers it in, and all 4 balls go into the UP cell.
     */
    @Test
    public void theCameraSteersItInAndAllFourBallsScore() {
        ShootWorld s = offTheAnchor();
        s.held = true;
        s.run(25, DONE, FAULT);
        assertEquals("ended in " + s.controller.state() + " " + s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertFalse("camera-only never plans a route", s.visited.contains(AutoShootController.State.APPROACH));
        assertTrue(s.visited.contains(AutoShootController.State.ALIGN));
        assertTrue(s.visited.contains(AutoShootController.State.FEED));
    }

    /**
     * Situation: the same start. Expected: it ends within the servo's range tolerance of the wanted range, from the TRUE position
     * (the simulated truth, not odometry).
     */
    @Test
    public void itStopsAtTheWantedRange() {
        ShootWorld s = offTheAnchor();
        s.held = true;
        s.run(25, DONE, FAULT);
        double wanted = Math.max(s.table.minRange() + BioBuzzConstants.Shooter.RANGE_MARGIN_IN,
                Math.min(s.table.maxRange() - BioBuzzConstants.Shooter.RANGE_MARGIN_IN, BioBuzzConstants.AutoShoot.PREFERRED_RANGE_IN));
        assertTrue("finished at range " + s.last.rangeIn + " wanted " + wanted, Math.abs(s.last.rangeIn - wanted) <= 2.5);
    }
}
