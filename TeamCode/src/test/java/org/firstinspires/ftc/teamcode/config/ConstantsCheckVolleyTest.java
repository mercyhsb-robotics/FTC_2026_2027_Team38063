package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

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

    /** Situation: the shipped hopper-empty wait and time between POLLEN. Expected: no warning and no error. */
    @Test
    public void theShippedNumbersAreAccepted() {
        ConstantsCheck.Report a = empty(BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC, BioBuzzConstants.Auto.TIME_PER_SHOT_SEC);
        assertTrue(a.warnings.toString(), a.warnings.isEmpty() && a.errors.isEmpty());
    }

    /** Situation: hopper-empty wait equal to, then below, the time between POLLEN. Expected: one WARNING naming both constants each. */
    @Test
    public void aHopperEmptyWaitNotAboveTheTimeBetweenPollenIsAWarning() {
        for (double wait : new double[]{1.0, 0.6}) {
            ConstantsCheck.Report r = empty(wait, 1.0);
            assertEquals(r.warnings.toString(), 1, r.warnings.size());
            String w = r.warnings.get(0);
            assertTrue(w, w.contains("EMPTY_AFTER_LAST_SHOT_SEC") && w.contains("TIME_PER_SHOT_SEC"));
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
            String w = r.warnings.get(0);
            assertTrue(w, w.contains("VISION_HEADING_TRIM_MAX_DEG") && w.contains("SHOT_HEADING_TOL_DEG"));
            assertTrue(r.errors.isEmpty());
        }
        assertTrue(trim(3.9, 4.0).warnings.isEmpty());
    }
}
