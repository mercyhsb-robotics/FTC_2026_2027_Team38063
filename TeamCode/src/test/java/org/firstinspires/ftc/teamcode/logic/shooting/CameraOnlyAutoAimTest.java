package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/**
 * Camera-only auto-aim: no field map, no start pose, no approach path. The Limelight finds the UP cell, steers to the wanted range and
 * aims; the Pinpoint only carries the aim point while no tag is in view. Run in the closed-loop {@link ShootWorld}.
 */
public class CameraOnlyAutoAimTest {

    /** Camera-only RED robot off the TeleOp start place: 3 in along x, 5 in off the wall (nearer the HIVE), turned 5 deg. */
    private ShootWorld offTheAnchor() {
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 5.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
        ShootWorld s = new ShootWorld(Alliance.RED, start);
        s.ctrlCfg.cameraOnly = true;
        return s;
    }

    /** The camera sees the UP cell from off the start place; the shoot button is held. */
    @Test
    public void theCameraSteersItInAndAllFourBallsScore() {
        ShootWorld s = offTheAnchor();
        s.shoot(25);
        s.assertAllScored();
        assertFalse("camera-only never plans a route", s.visited.contains(AutoShootController.State.APPROACH));
        assertTrue(s.visited.contains(AutoShootController.State.ALIGN));
        assertTrue(s.visited.contains(AutoShootController.State.FEED));
    }

    /** The same start. Expected: its final range is within 2.5 in of the wanted range (PREFERRED_RANGE_IN kept inside the shot table). */
    @Test
    public void itStopsAtTheWantedRange() {
        ShootWorld s = offTheAnchor();
        s.shoot(25);
        double wanted = Math.max(s.table.minRange() + BioBuzzConstants.Shooter.RANGE_MARGIN_IN,
                Math.min(s.table.maxRange() - BioBuzzConstants.Shooter.RANGE_MARGIN_IN, AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN));
        assertTrue("finished at range " + s.last.rangeIn + " wanted " + wanted, Math.abs(s.last.rangeIn - wanted) <= 2.5);
    }
}
