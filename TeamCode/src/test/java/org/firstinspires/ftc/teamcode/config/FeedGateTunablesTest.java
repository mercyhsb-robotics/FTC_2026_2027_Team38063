package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;

import com.kinetic.KineticTunable;

import org.junit.Test;

/**
 * MANUAL_MIN_TPS (RT feed gate) and MANUAL_TARGET_TPS: Kinetic must never accept a single value that ConstantsCheck.checkFeedGate
 * refuses. "Gate below target" compares the two settings, which no Kinetic range can hold; the INIT check covers that
 * (a warning in Manual TeleOp and the autos, an error in BioBuzzRobot).
 */
public class FeedGateTunablesTest {
    private static KineticTunable tunable(String name) throws Exception {
        Field f = BioBuzzConstants.Shooter.class.getField(name);
        KineticTunable a = f.getAnnotation(KineticTunable.class);
        assertNotNull(name + " needs @KineticTunable", a);
        return a;
    }

    private static boolean refused(double minTps, double targetTps) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkFeedGate(r, minTps, targetTps, true);
        return !r.errors.isEmpty();
    }

    /** Situation: both fields. Expected: ticks/s, gate at least 1, target at least 2, both at most FLYWHEEL_MAX_TPS. */
    @Test
    public void theRangesAreSet() throws Exception {
        KineticTunable gate = tunable("MANUAL_MIN_TPS");
        KineticTunable target = tunable("MANUAL_TARGET_TPS");
        assertEquals("ticks/s", gate.units());
        assertEquals("ticks/s", target.units());
        assertEquals(1.0, gate.min(), 0.0);
        assertEquals(2.0, target.min(), 0.0);
        assertEquals(BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS, gate.max(), 0.0);
        assertEquals(BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS, target.max(), 0.0);
    }

    /**
     * Situation: Kinetic's lowest gate and lowest target, and one tick/s below each (both fields are whole numbers).
     * Expected: ConstantsCheck accepts Kinetic's lowest pair and refuses one below either, so the lower edges agree.
     */
    @Test
    public void kineticsLowestValuesAgreeWithTheCheck() throws Exception {
        double gateMin = tunable("MANUAL_MIN_TPS").min();
        double targetMin = tunable("MANUAL_TARGET_TPS").min();
        double shippedTarget = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
        assertTrue("lowest pair refused", !refused(gateMin, targetMin));
        assertTrue("lowest gate refused", !refused(gateMin, shippedTarget));
        assertTrue("a gate below Kinetic's lowest must be refused", refused(gateMin - 1, shippedTarget));
        assertTrue("a target below Kinetic's lowest must be refused", refused(gateMin, targetMin - 1));
    }

    /**
     * Situation: both at Kinetic's max (gate = target). Expected: refused: the pair is not held by the ranges, which is why
     * the INIT check runs on every OpMode (an error only in BioBuzzRobot).
     */
    @Test
    public void thePairIsLeftToTheInitCheck() throws Exception {
        assertTrue(refused(tunable("MANUAL_MIN_TPS").max(), tunable("MANUAL_TARGET_TPS").max()));
    }
}
