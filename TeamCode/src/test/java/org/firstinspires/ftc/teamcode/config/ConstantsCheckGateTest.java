package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Tests {@link ConstantsCheck#checkGate}: the gate arm's opening time and its still rule (BioBuzzConstants.Gate). */
public class ConstantsCheckGateTest {
    /** Feeder limits used here: 3 in/s and 15 deg/s (AutoShoot.SHOT_MAX_*). */
    private static ConstantsCheck.Report check(double openSec, double stillSpeed, double stillTurn, double stillSec) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkGate(r, openSec, stillSpeed, stillTurn, stillSec, 3.0, 15.0);
        return r;
    }

    /** Situation: the shipped numbers. Expected: no warning and no error. */
    @Test
    public void theShippedNumbersAreAccepted() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkGate(r, BioBuzzConstants.Gate.OPEN_SEC, BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC,
                BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, BioBuzzConstants.Gate.STILL_SEC,
                AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
        assertTrue(r.warnings + " " + r.errors, r.warnings.isEmpty() && r.errors.isEmpty());
    }

    /** Situation: every edge of the ranges (0 and 2 s, 0.01 and 3 in/s, 0.01 and 15 deg/s, 0.05 and 1 s). Expected: all accepted. */
    @Test
    public void theEdgesAreAccepted() {
        double[][] cases = {{0.0, 0.01, 0.01, 0.05}, {2.0, 3.0, 15.0, 1.0}};
        for (double[] c : cases) {
            ConstantsCheck.Report r = check(c[0], c[1], c[2], c[3]);
            assertTrue(r.warnings + " " + r.errors, r.warnings.isEmpty() && r.errors.isEmpty());
        }
    }

    /** Situation: each setting just outside its range. Expected: exactly one ERROR naming that setting. */
    @Test
    public void justOutsideIsAnErrorNamingTheSetting() {
        Object[][] cases = {
                {check(-0.01, 3.0, 15.0, 0.1), "Gate.OPEN_SEC ("},
                {check(2.01, 3.0, 15.0, 0.1), "Gate.OPEN_SEC ("},
                {check(0.25, 0.0, 15.0, 0.1), "Gate.STILL_SPEED_IN_PER_SEC ("},
                {check(0.25, 3.01, 15.0, 0.1), "Gate.STILL_SPEED_IN_PER_SEC ("},
                {check(0.25, 3.0, 0.0, 0.1), "Gate.STILL_TURN_DEG_PER_SEC ("},
                {check(0.25, 3.0, 15.01, 0.1), "Gate.STILL_TURN_DEG_PER_SEC ("},
                {check(0.25, 3.0, 15.0, 0.04), "Gate.STILL_SEC ("},
                {check(0.25, 3.0, 15.0, 1.01), "Gate.STILL_SEC ("},
                {check(Double.NaN, 3.0, 15.0, 0.1), "Gate.OPEN_SEC ("},
        };
        for (Object[] c : cases) {
            ConstantsCheck.Report r = (ConstantsCheck.Report) c[0];
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains((String) c[1]));
        }
    }

    /**
     * Situation: a still limit inside its own range but above the feeder's limit (feeder limits lowered to 2 in/s and 10 deg/s).
     * Expected: an ERROR naming both settings: the gate could open while the robot moves too fast to shoot.
     */
    @Test
    public void aStillLimitAboveTheFeedersLimitIsAnError() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkGate(r, 0.25, 2.5, 12.0, 0.1, 2.0, 10.0);
        assertEquals(r.errors.toString(), 2, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("STILL_SPEED_IN_PER_SEC") && r.errors.get(0).contains("SHOT_MAX_SPEED_IN_S"));
        assertTrue(r.errors.get(1), r.errors.get(1).contains("STILL_TURN_DEG_PER_SEC") && r.errors.get(1).contains("SHOT_MAX_OMEGA_DEG_S"));
    }
}
