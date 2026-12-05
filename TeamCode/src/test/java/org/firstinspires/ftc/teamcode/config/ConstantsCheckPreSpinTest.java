package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Tests {@link ConstantsCheck#checkAimAfterPreSpin}: the aim time after a pre-spin (Auto.AIM_AFTER_PRESPIN_SEC). */
public class ConstantsCheckPreSpinTest {
    private static ConstantsCheck.Report check(double aimAfterPreSpinSec, double aimSpinUpSec) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkAimAfterPreSpin(r, aimAfterPreSpinSec, aimSpinUpSec);
        return r;
    }

    /** Situation: the shipped numbers. Expected: no warning and no error, and the aim after a pre-spin is not longer than a spin-up. */
    @Test
    public void theShippedNumbersAreAccepted() {
        ConstantsCheck.Report r = check(BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC, BioBuzzConstants.Auto.AIM_SPINUP_SEC);
        assertTrue(r.warnings + " " + r.errors, r.warnings.isEmpty() && r.errors.isEmpty());
        assertTrue(BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC <= BioBuzzConstants.Auto.AIM_SPINUP_SEC);
    }

    /** Situation: 0 s and exactly the spin-up time. Expected: both accepted (0 = aims at once, equal = pre-spin saves nothing). */
    @Test
    public void zeroAndTheSpinUpTimeAreAccepted() {
        for (double v : new double[] {0.0, 2.0}) {
            ConstantsCheck.Report r = check(v, 2.0);
            assertTrue(v + ": " + r.warnings + " " + r.errors, r.warnings.isEmpty() && r.errors.isEmpty());
        }
    }

    /** Situation: a negative aim time. Expected: one ERROR naming the setting. */
    @Test
    public void aNegativeAimTimeIsAnError() {
        ConstantsCheck.Report r = check(-0.01, 2.0);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("Auto.AIM_AFTER_PRESPIN_SEC ("));
    }

    /**
     * Situation: an aim time after a pre-spin longer than the spin-up time.
     * Expected: only a WARNING naming both settings, never an error: a value Kinetic accepts must not stop an auto at INIT.
     */
    @Test
    public void anAimTimeLongerThanTheSpinUpOnlyWarns() {
        ConstantsCheck.Report r = check(2.5, 2.0);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
        assertEquals(r.warnings.toString(), 1, r.warnings.size());
        assertTrue(r.warnings.get(0), r.warnings.get(0).contains("AIM_AFTER_PRESPIN_SEC") && r.warnings.get(0).contains("AIM_SPINUP_SEC"));
    }
}
