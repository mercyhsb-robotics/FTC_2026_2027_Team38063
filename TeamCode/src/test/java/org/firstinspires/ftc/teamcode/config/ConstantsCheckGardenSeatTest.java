package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Tests {@link ConstantsCheck#checkGardenSeat}: the GARDEN slide onto the side wall (Auto.GARDEN_SEAT_*). */
public class ConstantsCheckGardenSeatTest {
    /** The check with no spin-up and a planned seat of 0 (so only the timeout and the stall time matter). */
    private static ConstantsCheck.Report check(double timeoutSec, double stallSec) {
        return check(timeoutSec, 0.0, 0.0, stallSec);
    }

    private static ConstantsCheck.Report check(double timeoutSec, double planSec, double spinupSec, double stallSec) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkGardenSeat(r, timeoutSec, planSec, spinupSec, BioBuzzConstants.Auto.GARDEN_SEAT_STRAFE_POWER,
                BioBuzzConstants.Auto.GARDEN_SEAT_MAX_CORRECTION_IN, BioBuzzConstants.Auto.GARDEN_SIDE_PRESS_IN, stallSec);
        return r;
    }

    /** Situation: the shipped numbers. Expected: no warning and no error. */
    @Test
    public void theShippedNumbersAreAccepted() {
        ConstantsCheck.Report r = check(BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC, BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC,
                BioBuzzConstants.Auto.GARDEN_SEAT_SPINUP_SEC, BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC);
        assertTrue(r.warnings + " " + r.errors, r.warnings.isEmpty() && r.errors.isEmpty());
    }

    /** Situation: 0 s (no seat), and a timeout of exactly the longest wall stop time + 0.2 s. Expected: both accepted. */
    @Test
    public void noSeatAndATimeoutWithRoomToMoveAreAccepted() {
        for (double v : new double[] {0.0, 0.7}) {
            ConstantsCheck.Report r = check(v, 0.5);
            assertTrue(v + ": " + r.warnings + " " + r.errors, r.warnings.isEmpty() && r.errors.isEmpty());
        }
    }

    /**
     * Situation: a seat timeout at or just past the wall stop time (0.3 s and 0.6 s with a 0.5 s stop): the seat could never, or
     * hardly, end against the wall. Expected: only a WARNING naming both settings, never an error (both values are Kinetic-legal).
     */
    @Test
    public void aTimeoutWithoutRoomToStallOnlyWarns() {
        for (double v : new double[] {0.3, 0.5, 0.6}) {
            ConstantsCheck.Report r = check(v, 0.5);
            assertTrue(v + ": " + r.errors, r.errors.isEmpty());
            assertEquals(v + ": " + r.warnings, 1, r.warnings.size());
            assertTrue(r.warnings.get(0), r.warnings.get(0).contains("GARDEN_SEAT_TIMEOUT_SEC") && r.warnings.get(0).contains("GARDEN_WALL_STALL_SEC"));
        }
    }

    /** Situation: a negative or too-long timeout. Expected: one ERROR naming the setting, no extra warning. */
    @Test
    public void aTimeoutOutsideItsRangeIsAnError() {
        for (double v : new double[] {-0.01, 2.01}) {
            ConstantsCheck.Report r = check(v, 0.2);
            assertEquals(v + ": " + r.errors, 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("Auto.GARDEN_SEAT_TIMEOUT_SEC ("));
            assertTrue(v + ": " + r.warnings, r.warnings.isEmpty());
        }
    }

    /**
     * Situation: a 1.0 s timeout with a 0.2 s wall stop time and a spin-up of 0.5 s (0.5 + 0.2 + 0.2 = 0.9: room) and 0.7 s (1.1: no
     * room). Expected: the first accepted; the second only WARNS, naming the spin-up too, never an error.
     */
    @Test
    public void theSpinUpCountsInTheTimeoutWarning() {
        ConstantsCheck.Report ok = check(1.0, 0.5, 0.5, 0.2);
        assertTrue(ok.warnings + " " + ok.errors, ok.warnings.isEmpty() && ok.errors.isEmpty());
        ConstantsCheck.Report tight = check(1.0, 0.5, 0.7, 0.2);
        assertTrue(tight.errors.toString(), tight.errors.isEmpty());
        assertEquals(tight.warnings.toString(), 1, tight.warnings.size());
        assertTrue(tight.warnings.get(0), tight.warnings.get(0).contains("GARDEN_SEAT_SPINUP_SEC"));
    }

    /**
     * Situation: a planned seat equal to the 1.0 s timeout, then 1.1 s (longer than the robot ever slides). Expected: the first
     * accepted; the second only WARNS (the plan is only too long), never an error.
     */
    @Test
    public void aPlannedSeatLongerThanTheTimeoutOnlyWarns() {
        ConstantsCheck.Report equal = check(1.0, 1.0, 0.3, 0.2);
        assertTrue(equal.warnings + " " + equal.errors, equal.warnings.isEmpty() && equal.errors.isEmpty());
        ConstantsCheck.Report longer = check(1.0, 1.1, 0.3, 0.2);
        assertTrue(longer.errors.toString(), longer.errors.isEmpty());
        assertEquals(longer.warnings.toString(), 1, longer.warnings.size());
        assertTrue(longer.warnings.get(0), longer.warnings.get(0).contains("GARDEN_SEAT_PLAN_SEC") && longer.warnings.get(0).contains("GARDEN_SEAT_TIMEOUT_SEC"));
    }

    /** Situation: a planned seat or a spin-up outside its range. Expected: one ERROR naming the setting. */
    @Test
    public void aPlanOrSpinUpOutsideItsRangeIsAnError() {
        for (double v : new double[] {-0.01, 2.01}) {
            ConstantsCheck.Report r = check(2.0, v, 0.0, 0.2);
            assertEquals(v + ": " + r.errors, 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("Auto.GARDEN_SEAT_PLAN_SEC ("));
        }
        for (double v : new double[] {-0.01, 1.01}) {
            ConstantsCheck.Report r = check(2.0, 0.5, v, 0.2);
            assertEquals(v + ": " + r.errors, 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("Auto.GARDEN_SEAT_SPINUP_SEC ("));
        }
    }
}
