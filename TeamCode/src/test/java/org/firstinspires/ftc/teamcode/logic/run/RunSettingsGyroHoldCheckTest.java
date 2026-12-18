package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;

/** ADD 2026-12-18: AutoPlanning.Run.PLAY_GYRO_HOLD_SEC, the wait at PLAY for a gyro that is not OK yet: 0 (off) up to its fixed cap. */
public class RunSettingsGyroHoldCheckTest {

    @Test
    public void zeroUpToTheCapPassesAndOutsideIsAnErrorThatNamesTheSetting() {
        for (double ok : new double[]{0.0, AutoPlanning.Run.PLAY_GYRO_HOLD_SEC, AutoPlanning.Run.PLAY_GYRO_HOLD_SEC_MAX}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkPlayGyroHold(r, ok);
            assertTrue(ok + ": " + r.errors, r.ok());
        }
        for (double bad : new double[]{-0.1, AutoPlanning.Run.PLAY_GYRO_HOLD_SEC_MAX + 0.1, Double.NaN}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkPlayGyroHold(r, bad);
            assertEquals(bad + "", 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).startsWith("AutoPlanning.Run.PLAY_GYRO_HOLD_SEC ("));
        }
    }

    @Test
    public void theShippedHoldIsHalfASecond() {
        assertEquals(0.5, AutoPlanning.Run.PLAY_GYRO_HOLD_SEC, 1e-9);
    }
}
