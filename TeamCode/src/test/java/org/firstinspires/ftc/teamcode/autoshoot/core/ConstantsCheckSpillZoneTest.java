package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link ConstantsCheck#checkSpillZone}: the G409 spill zone of a tipped HIVE cell must reach farther out than the cell hangs,
 * because what falls out lands beyond the cell's mouth.
 */
public class ConstantsCheckSpillZoneTest {

    private static ConstantsCheck.Report check(double reach, double margin, double clear) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkSpillZone(r, reach, BioBuzzConstants.Auto.DOWN_CELL_PLAN_OUT_FAR_IN, margin, clear);
        return r;
    }

    /** Situation: the shipped numbers (40 in, 6 in, 3 s). Expected: no error, in the single check and in the whole INIT check. */
    @Test
    public void theShippedNumbersPass() {
        assertTrue(check(BioBuzzConstants.Auto.TIP_SPILL_REACH_IN, BioBuzzConstants.Auto.TIP_SPILL_MARGIN_IN,
                BioBuzzConstants.Auto.TIP_SPILL_CLEAR_SEC).errors.isEmpty());
        for (String e : ConstantsCheck.run().errors) {
            assertFalse(e, e.contains("TIP_SPILL"));
        }
    }

    /**
     * Situation: a reach that stops at or short of the far end of the tipped cell (25.13 in out).
     * Expected: an ERROR naming TIP_SPILL_REACH_IN.
     */
    @Test
    public void aReachThatStopsAtTheCellItselfIsAnError() {
        for (double reach : new double[] {BioBuzzConstants.Auto.DOWN_CELL_PLAN_OUT_FAR_IN, 20.0, 0.0}) {
            ConstantsCheck.Report r = check(reach, BioBuzzConstants.Auto.TIP_SPILL_MARGIN_IN, BioBuzzConstants.Auto.TIP_SPILL_CLEAR_SEC);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("TIP_SPILL_REACH_IN"));
            assertTrue(r.errors.get(0), r.errors.get(0).contains("lands beyond"));
        }
    }

    /** Situation: a negative margin or a negative clear time. Expected: an ERROR naming both constants. */
    @Test
    public void aNegativeMarginOrTimeIsAnError() {
        for (double[] bad : new double[][] {{-1.0, 3.0}, {6.0, -0.1}}) {
            ConstantsCheck.Report r = check(BioBuzzConstants.Auto.TIP_SPILL_REACH_IN, bad[0], bad[1]);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("TIP_SPILL_MARGIN_IN"));
            assertTrue(r.errors.get(0), r.errors.get(0).contains("TIP_SPILL_CLEAR_SEC"));
        }
    }
}
