package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link ConstantsCheck#checkHopperEmptyTime} and {@link ConstantsCheck#checkTrimVsShotTolerance}: two warnings that stop an
 * auto-shoot volley from ending early or refusing forever.
 */
public class ConstantsCheckVolleyTest {

    private static ConstantsCheck.Report empty(double emptyAfterSec, double perShotSec) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkHopperEmptyTime(r, emptyAfterSec, perShotSec);
        return r;
    }

    private static ConstantsCheck.Report trim(double trimMaxDeg, double shotTolDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkTrimVsShotTolerance(r, trimMaxDeg, shotTolDeg);
        return r;
    }

    /** Situation: the shipped numbers. Expected: no warning and no error. */
    @Test
    public void theShippedNumbersAreAccepted() {
        ConstantsCheck.Report a = empty(BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC, BioBuzzConstants.Auto.TIME_PER_SHOT_SEC);
        assertTrue(a.warnings.toString(), a.warnings.isEmpty() && a.errors.isEmpty());
        ConstantsCheck.Report b = trim(BioBuzzConstants.AutoShoot.VISION_HEADING_TRIM_MAX_DEG, BioBuzzConstants.AutoShoot.SHOT_HEADING_TOL_DEG);
        assertTrue(b.warnings.toString(), b.warnings.isEmpty() && b.errors.isEmpty());
    }

    /** Situation: hopper-empty wait equal to, then below, the time between POLLEN. Expected: one WARNING naming both constants each time. */
    @Test
    public void aHopperEmptyWaitNotAboveTheTimeBetweenPollenIsAWarning() {
        for (double wait : new double[]{1.0, 0.6}) {
            ConstantsCheck.Report r = empty(wait, 1.0);
            assertEquals(r.warnings.toString(), 1, r.warnings.size());
            assertTrue(r.warnings.get(0), r.warnings.get(0).contains("EMPTY_AFTER_LAST_SHOT_SEC") && r.warnings.get(0).contains("TIME_PER_SHOT_SEC"));
            assertTrue(r.errors.isEmpty());
        }
        assertTrue(empty(1.1, 1.0).warnings.isEmpty());
    }

    /** Situation: heading trim maximum equal to, then above, the shot tolerance. Expected: one WARNING naming both constants each time. */
    @Test
    public void aHeadingTrimNotBelowTheShotToleranceIsAWarning() {
        for (double max : new double[]{4.0, 8.0}) {
            ConstantsCheck.Report r = trim(max, 4.0);
            assertEquals(r.warnings.toString(), 1, r.warnings.size());
            assertTrue(r.warnings.get(0), r.warnings.get(0).contains("VISION_HEADING_TRIM_MAX_DEG") && r.warnings.get(0).contains("SHOT_HEADING_TOL_DEG"));
            assertTrue(r.errors.isEmpty());
        }
        assertTrue(trim(3.9, 4.0).warnings.isEmpty());
    }
}
