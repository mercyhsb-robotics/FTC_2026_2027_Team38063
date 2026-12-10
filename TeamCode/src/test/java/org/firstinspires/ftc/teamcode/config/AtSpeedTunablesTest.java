package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;

import com.kinetic.KineticTunable;

import org.junit.After;
import org.junit.Test;

/**
 * The 3 "at speed" window constants: the robot copies them at INIT, so Kinetic must lock them while RUNNING, and Kinetic must
 * never accept a value that the next INIT's ConstantsCheck refuses.
 */
public class AtSpeedTunablesTest {
    private static final double BELOW = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;
    private static final double ABOVE = BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC;

    @After
    public void restore() {
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = BELOW;
        BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC = ABOVE;
    }

    private static KineticTunable tunable(String name) throws Exception {
        Field f = BioBuzzConstants.Shooter.class.getField(name);
        KineticTunable a = f.getAnnotation(KineticTunable.class);
        assertNotNull(name + " needs @KineticTunable", a);
        return a;
    }

    /** Situation: the 3 fields. Expected: locked while RUNNING; fractions 0.01 (above 0) to AT_SPEED_FRAC_MAX; floor in ticks/s, at least 0. */
    @Test
    public void lockedWhileRunningWithConstantsCheckLimits() throws Exception {
        for (String name : new String[]{"AT_SPEED_BELOW_FRAC", "AT_SPEED_ABOVE_FRAC", "AT_SPEED_FLOOR_TPS"}) {
            assertFalse(name + " needs whileRunning = false", tunable(name).whileRunning());
        }
        assertEquals(0.01, tunable("AT_SPEED_BELOW_FRAC").min(), 0.0);
        assertEquals(0.01, tunable("AT_SPEED_ABOVE_FRAC").min(), 0.0);
        assertEquals(0.0, tunable("AT_SPEED_FLOOR_TPS").min(), 0.0);
        assertEquals(BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX, tunable("AT_SPEED_BELOW_FRAC").max(), 0.0);
        assertEquals(BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX, tunable("AT_SPEED_ABOVE_FRAC").max(), 0.0);
        assertEquals("ticks/s", tunable("AT_SPEED_FLOOR_TPS").units());
    }

    /**
     * Situation: both fractions at Kinetic's max, then just above it; Kinetic's min, then 0.
     * Expected: ConstantsCheck accepts Kinetic's max and min, refuses above the max and 0.
     */
    @Test
    public void kineticsMaxPassesConstantsCheck() {
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX;
        BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC = BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX;
        assertFalse(ConstantsCheck.run().errors.toString(), hasAtSpeedError(ConstantsCheck.run()));
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = 0.01;
        BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC = 0.01;
        assertFalse(ConstantsCheck.run().errors.toString(), hasAtSpeedError(ConstantsCheck.run()));
        BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC = BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX;
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX + 0.01;
        assertTrue(hasAtSpeedError(ConstantsCheck.run()));
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = 0.0;
        assertTrue(hasAtSpeedError(ConstantsCheck.run()));
    }

    private static boolean hasAtSpeedError(ConstantsCheck.Report r) {
        for (String e : r.errors) {
            if (e.startsWith("Shooter.AT_SPEED_BELOW_FRAC")) {
                return true;
            }
        }
        return false;
    }
}
