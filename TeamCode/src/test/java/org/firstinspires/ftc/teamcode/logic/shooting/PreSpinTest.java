package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/** TeleOp pre-spin ({@link PreSpin}), the camera sighting it reads, and an RT press that starts with the wheel still fast. */
public class PreSpinTest {
    private static final ShotTable TABLE = ShotTable.fromConstants();

    /** The shipped settings (72 in, 1.0 s, on), so a change to them shows up here. */
    private static PreSpin.Config shipped() {
        return PreSpin.Config.fromConstants();
    }

    /** The constants. Expected: on, 72 in, 1.0 s hold, and the camera freshness limit the steering uses (0.25 s). */
    @Test
    public void theShippedSettingsAreTheTeamsChoice() {
        PreSpin.Config c = shipped();
        assertTrue(c.enabled);
        assertEquals(72.0, c.maxRangeIn, 0.0);
        assertEquals(1.0, c.holdSec, 0.0);
        assertEquals(AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN, c.maxRangeIn, 0.0);
        assertEquals(0.25, BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC, 0.0);
    }

    /** Nothing uses the flywheel; the camera sees the UP cell at 40, 55 and exactly 72 in. */
    @Test
    public void aCellSeenInRangeSpinsTheFlywheelToTheShotTableSpeed() {
        for (double range : new double[] {40.0, 55.0, 72.0}) {
            PreSpin p = new PreSpin(shipped(), TABLE);
            assertEquals("range " + range, TABLE.velocityAt(range), p.update(1.0, false, range), 0.0);
            assertTrue(p.active());
        }
    }

    /** The cell is farther than 72 in, or the camera has not seen it lately (NaN). Expected: no pre-spin (0). */
    @Test
    public void aCellTooFarOrNotSeenDoesNotSpin() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        assertEquals(0.0, p.update(1.0, false, 72.01), 0.0);
        assertEquals(0.0, p.update(1.02, false, 120.0), 0.0);
        assertEquals(0.0, p.update(1.04, false, Double.NaN), 0.0);
        assertFalse(p.active());
    }

    /** Pre-spinning, then the tags drop out (NaN) for a while. */
    @Test
    public void aShortTagGapKeepsTheWheelAndALongOneBrakesIt() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        p.update(10.0, false, 50.0);
        assertEquals(1125.0, p.update(10.02, false, Double.NaN), 0.0);
        assertEquals(1125.0, p.update(11.0, false, Double.NaN), 0.0);
        assertEquals(0.0, p.update(11.02, false, Double.NaN), 0.0);
        assertFalse(p.active());

        p.update(20.0, false, 50.0);
        p.update(20.4, false, Double.NaN);
        p.update(20.45, false, 50.0);                       // seen again: the hold starts over
        assertEquals(1125.0, p.update(21.4, false, Double.NaN), 0.0);
        assertEquals(0.0, p.update(21.46, false, Double.NaN), 0.0);
    }

    /** Pre-spinning, then the robot drives away past 72 in. Expected: it keeps the speed for the hold, then brakes. */
    @Test
    public void drivingOutOfRangeBrakesAfterTheHold() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        p.update(5.0, false, 70.0);
        assertEquals(1125.0, p.update(5.8, false, 75.0), 0.0);
        assertEquals(0.0, p.update(6.1, false, 75.0), 0.0);
    }

    /** Pre-spinning, then each other user of the flywheel alone. */
    @Test
    public void anythingThatUsesTheFlywheelStopsThePreSpinAtOnce() {
        for (int i = 0; i < 6; i++) {
            boolean[] f = new boolean[6];
            f[i] = true;
            boolean inUse = PreSpin.flywheelInUse(f[0], f[1], f[2], f[3], f[4], f[5]);
            assertTrue("flag " + i, inUse);
            PreSpin p = new PreSpin(shipped(), TABLE);
            p.update(1.0, false, 50.0);
            assertEquals("flag " + i, 0.0, p.update(1.02, inUse, 50.0), 0.0);
            assertFalse(p.active());
            assertEquals("flag " + i + ": no held speed afterwards", 0.0, p.update(1.04, false, Double.NaN), 0.0);
        }
        assertFalse(PreSpin.flywheelInUse(false, false, false, false, false, false));
    }

    /** PRESPIN_ENABLED off. Expected: never a pre-spin (the flywheel brakes whenever nothing shoots, as before). */
    @Test
    public void switchedOffItNeverSpins() {
        PreSpin.Config c = shipped();
        c.enabled = false;
        PreSpin p = new PreSpin(c, TABLE);
        assertEquals(0.0, p.update(1.0, false, 40.0), 0.0);
        assertFalse(p.active());
    }

    /** Pre-spinning, then a loop error resets it. Expected: speed 0 and no hold: a lost cell does not bring it back. */
    @Test
    public void aResetForgetsTheHold() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        p.update(1.0, false, 50.0);
        p.reset();
        assertFalse(p.active());
        assertEquals(0.0, p.update(1.02, false, Double.NaN), 0.0);
    }

    // ------------------------------------------------------------------------------------------- the camera sighting (ShootWorld)

    /** RED, off the TeleOp start place, facing so the camera sees the UP cell (as in FusedAutoAimTest). */
    private static Pose2 offTheAnchor() {
        return Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 5.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
    }

    /** A fused-mode world as BioBuzzRobot sets it up, primed with one button-up loop. */
    private static ShootWorld fused() {
        ShootWorld s = new ShootWorld(Alliance.RED, offTheAnchor(), false);
        s.useFusedMode();
        s.step();
        return s;
    }

    /** Range (in) from the ball exit to the UP cell's aim point, from the TRUE pose. */
    private static double trueRange(ShootWorld s) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return ShotGeometry.rangeTo(s.pose(), s.ctrlCfg.launchForwardIn, s.ctrlCfg.launchLeftIn, cell.originX, cell.originY);
    }

    /** Button up (IDLE), the camera sees the UP cell; then the camera dies. */
    @Test
    public void theControllerReportsAFreshSightingOfTheUpCellWhileIdle() {
        ShootWorld s = fused();
        for (int i = 0; i < 10; i++) {
            s.step();
        }
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        assertEquals("IDLE asks for no flywheel speed", 0.0, s.last.flywheelTargetTps, 0.0);
        double seen = s.controller.upCellRangeSeenLately(s.t);
        assertFalse("seen", Double.isNaN(seen));
        assertEquals(trueRange(s), seen, 2.0);
        assertTrue("well inside the pre-spin range", seen <= AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN);

        s.cameraAlive = false;
        s.step();
        assertFalse("one loop without a view is still fresh", Double.isNaN(s.controller.upCellRangeSeenLately(s.t)));
        while (s.t < s.lastFrameAt + BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC + 0.05) {
            s.step();
        }
        assertTrue("too old", Double.isNaN(s.controller.upCellRangeSeenLately(s.t)));
    }

    /** The camera servo is switched off and the camera may only turn the robot (cameraSawCellLately would say no). */
    @Test
    public void theSightingDoesNotNeedTheCameraServo() {
        ShootWorld s = new ShootWorld(Alliance.RED, offTheAnchor(), false);
        s.ctrlCfg.fused = true;
        s.ctrlCfg.cameraOnly = false;
        s.ctrlCfg.cameraServo = false;
        s.ctrlCfg.servoMove = false;
        for (int i = 0; i < 5; i++) {
            s.step();
        }
        assertFalse(Double.isNaN(s.controller.upCellRangeSeenLately(s.t)));
    }

    /** Pre-spinning in the world (the flywheel reaches its shot-table speed while IDLE), then RT is pressed. */
    @Test
    public void rtAfterAPreSpinKeepsTheFastWheel() {
        ShootWorld s = fused();
        PreSpin p = new PreSpin(shipped(), s.table);
        double tps = 0.0;
        for (int i = 0; i < 100; i++) {
            s.step();
            tps = p.update(s.t, false, s.controller.upCellRangeSeenLately(s.t));
            s.flyV = tps;                          // BioBuzzRobot holds the pre-spin speed (the world's flywheel ignores IDLE)
        }
        assertTrue(p.active());
        s.held = true;
        s.step();
        assertTrue("the auto-score is running: " + s.last.state, s.last.state != AutoShootController.State.IDLE);
        assertEquals("the same shot-table speed as the pre-spin", tps, s.last.flywheelTargetTps, 0.0);
        assertTrue(s.last.flywheelTargetTps > 0.0);
    }
}
