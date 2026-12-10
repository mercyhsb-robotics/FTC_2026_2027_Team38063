package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.After;
import org.junit.Test;

/**
 * Tests {@link ConstantsCheck#checkFeedGate}: the right-trigger shot feeds only while the flywheel is above
 * MANUAL_MIN_TPS (scaled with the trim), as ManualMechanisms does. A gate at or above the target means the feeder never runs all match.
 * Only runBioBuzz() (BioBuzzRobot uses ManualMechanisms) calls that an error; run() (autos) and runManual() only warn, so they always start.
 */
public class ConstantsCheckFeedGateTest {
    private static final int MIN = BioBuzzConstants.Shooter.MANUAL_MIN_TPS;
    private static final int TARGET = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
    private static final double BELOW = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;

    @After
    public void restore() {
        BioBuzzConstants.Shooter.MANUAL_MIN_TPS = MIN;
        BioBuzzConstants.Shooter.MANUAL_TARGET_TPS = TARGET;
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = BELOW;
    }

    private static ConstantsCheck.Report check(double minTps, double targetTps, boolean asError) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkFeedGate(r, minTps, targetTps, asError);
        return r;
    }

    private static boolean mentionsGate(List<String> lines) {
        for (String s : lines) {
            if (s.contains("MANUAL_MIN_TPS")) {
                return true;
            }
        }
        return false;
    }

    /** Situation: the shipped numbers. Expected: no error or warning, in the single check and in both INIT checks. */
    @Test
    public void theShippedNumbersAreAccepted() {
        ConstantsCheck.Report r = check(MIN, TARGET, true);
        assertTrue(r.errors.isEmpty() && r.warnings.isEmpty());
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        assertFalse(mentionsGate(manual.errors) || mentionsGate(manual.warnings));
        ConstantsCheck.Report full = ConstantsCheck.run();
        assertFalse(mentionsGate(full.errors) || mentionsGate(full.warnings));
    }

    /**
     * Situation: target re-tuned to 900 with the gate left at 950; gate equal to target; gate 0.
     * Expected: one problem naming both settings each time (the feeder would never run, or a gate of 0 feeds a stopped wheel):
     * an error when asked for an error, a warning when asked for a warning.
     */
    @Test
    public void aGateTheFlywheelCannotPassIsAProblem() {
        for (double[] c : new double[][]{{950, 900}, {1300, 1300}, {0, 1300}}) {
            ConstantsCheck.Report e = check(c[0], c[1], true);
            assertEquals(e.errors.toString(), 1, e.errors.size());
            assertTrue(e.warnings.isEmpty());
            assertTrue(e.errors.get(0), e.errors.get(0).contains("MANUAL_MIN_TPS"));
            assertTrue(e.errors.get(0), e.errors.get(0).contains("MANUAL_TARGET_TPS"));
            ConstantsCheck.Report w = check(c[0], c[1], false);
            assertTrue(w.errors.isEmpty());
            assertEquals(w.warnings.toString(), 1, w.warnings.size());
            assertTrue(w.warnings.get(0), w.warnings.get(0).contains("MANUAL_TARGET_TPS"));
        }
        assertTrue(check(1299, 1300, true).errors.isEmpty());
    }

    /**
     * Situation: MANUAL_TARGET_TPS re-tuned to 900 with MANUAL_MIN_TPS left at 950 (for example from Kinetic).
     * Expected: runManual() has NO error (Manual TeleOp starts, the RT feeder stays off) and one feed-gate warning;
     * run() (the autos never use the gate) only warns too; runBioBuzz() (BioBuzzRobot) calls it an error.
     */
    @Test
    public void aBadGateNeverStopsManualTeleOpOrAnAuto() {
        BioBuzzConstants.Shooter.MANUAL_TARGET_TPS = 900;
        BioBuzzConstants.Shooter.MANUAL_MIN_TPS = 950;
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        assertTrue(manual.errors.toString(), manual.ok());
        assertTrue(manual.warnings.toString(), mentionsGate(manual.warnings));
        ConstantsCheck.Report auto = ConstantsCheck.run();
        assertFalse(auto.errors.toString(), mentionsGate(auto.errors));
        assertTrue(auto.warnings.toString(), mentionsGate(auto.warnings));
        assertTrue(mentionsGate(ConstantsCheck.runBioBuzz().errors));
    }

    /**
     * Situation: gate 1250 at target 1300 with a wide at-speed window (AT_SPEED_BELOW_FRAC 0.30). Manual TeleOp does not use the window.
     * Expected: no feed-gate problem in the Manual TeleOp INIT check.
     */
    @Test
    public void theAtSpeedWindowDoesNotLimitTheGate() {
        assertTrue(check(1250, 1300, true).errors.isEmpty());
        BioBuzzConstants.Shooter.MANUAL_MIN_TPS = 1250;
        BioBuzzConstants.Shooter.MANUAL_TARGET_TPS = 1300;
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = 0.30;
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        assertFalse(mentionsGate(manual.errors) || mentionsGate(manual.warnings));
    }
}
