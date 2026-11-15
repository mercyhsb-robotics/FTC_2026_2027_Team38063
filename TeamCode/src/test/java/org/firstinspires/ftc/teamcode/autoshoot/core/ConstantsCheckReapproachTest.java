package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link ConstantsCheck#checkReapproachHeading}: the re-plan heading error ({@code AutoShoot.REAPPROACH_HEADING_DEG})
 * must exceed the one APPROACH hands over at ({@code APPROACH_HANDOFF_DEG}), or the controller loops.
 */
public class ConstantsCheckReapproachTest {

    private static ConstantsCheck.Report check(double reapproachDeg, double handoffDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkReapproachHeading(r, reapproachDeg, handoffDeg);
        return r;
    }

    /** Situation: the shipped numbers (45 and 25 degrees). Expected: no error, in the single check and in the whole INIT check. */
    @Test
    public void theShippedNumbersPass() {
        assertTrue(check(BioBuzzConstants.AutoShoot.REAPPROACH_HEADING_DEG, BioBuzzConstants.AutoShoot.APPROACH_HANDOFF_DEG).errors.isEmpty());
        for (String e : ConstantsCheck.run().errors) {
            assertFalse(e, e.contains("REAPPROACH_HEADING_DEG"));
        }
    }

    /**
     * Situation: re-plan heading equal to or below the hand-over heading (25 degrees).
     * Expected: an ERROR naming both constants and the loop.
     */
    @Test
    public void aReplanHeadingThatIsNotLargerThanTheHandoverHeadingIsAnError() {
        for (double[] bad : new double[][] {{25.0, 25.0}, {20.0, 25.0}, {0.0, 25.0}}) {
            ConstantsCheck.Report r = check(bad[0], bad[1]);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("REAPPROACH_HEADING_DEG"));
            assertTrue(r.errors.get(0), r.errors.get(0).contains("APPROACH_HANDOFF_DEG"));
            assertTrue(r.errors.get(0), r.errors.get(0).contains("loop"));
        }
    }
}
