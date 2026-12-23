package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kinetic.KineticTunable;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.Arrays;
import java.util.List;

import org.junit.BeforeClass;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckConfig;
import org.firstinspires.ftc.teamcode.logic.run.RunSettingsCheck;

/** Kinetic saves a value for every later start, so the INIT checks must accept each range's ends and refuse a value just outside. */
public class LiveRangesTest {
    /** How far outside a range the test goes. */
    private static final double NUDGE = 0.0001;

    /** Auto.TIME_PER_SHOT_SEC is computed from another setting when its class loads, so load everything before any value changes. */
    @BeforeClass
    public static void loadShippedValues() {
        assertTrue(ConstantsCheck.run().ok());
    }

    private static boolean startsWith(List<String> lines, String start) {
        for (String line : lines) {
            if (line.startsWith(start)) {
                return true;
            }
        }
        return false;
    }

    /** Sets one setting; an int is rounded away from the shipped value, so "just outside" stays outside. */
    private static void set(Field f, double value, boolean up) throws Exception {
        if (f.getType() == int.class) {
            f.setInt(null, (int) (up ? Math.ceil(value) : Math.floor(value)));
        } else {
            f.setDouble(null, value);
        }
    }

    /** Every range of the three files: "must be" is reported just outside it and never at its ends, by the check of an OpMode that uses it. */
    @Test
    public void everyRangeIsCheckedAtInit() throws Exception {
        int checked = 0;
        for (Class<?> file : new Class<?>[]{BioBuzzConstants.class, AutoAimSettings.class, AutoPlanning.class}) {
            for (Field f : TunableRangesTest.fieldsOf(file)) {
                KineticTunable k = f.getAnnotation(KineticTunable.class);
                if (Modifier.isFinal(f.getModifiers()) || f.getType().isArray() || k == null || k.min() == Double.NEGATIVE_INFINITY) {
                    continue;
                }
                String name = TunableRangesTest.name(f);
                Object shipped = f.get(null);
                try {
                    set(f, k.min(), true);
                    assertFalse(name + " at its min", refusedAlone(name));
                    set(f, k.min() - NUDGE, false);
                    assertTrue(name + " just below its min", refused(name));
                    if (k.max() < Double.POSITIVE_INFINITY) {
                        set(f, k.max(), false);
                        assertFalse(name + " at its max", refusedAlone(name));
                        set(f, k.max() + NUDGE, true);
                        assertTrue(name + " just above its max", refused(name));
                    }
                    checked++;
                } finally {
                    f.set(null, shipped);
                }
            }
        }
        assertTrue("only " + checked + " ranges checked", checked >= 80);
    }

    private static boolean refused(String name) {
        String start = name + " (";
        return startsWith(ConstantsCheck.run().errors, start) || startsWith(ConstantsCheck.runBioBuzz().errors, start);
    }

    /** True if the range rule itself (or its twin in checkManualControls) refuses the setting, not a rule between two settings. */
    private static boolean refusedAlone(String name) {
        for (List<String> errors : Arrays.asList(ConstantsCheck.run().errors, ConstantsCheck.runBioBuzz().errors)) {
            for (String e : errors) {
                if (e.startsWith(name + " (") && e.matches(".*\\) must be (at least )?-?[0-9.E]+( to -?[0-9.E]+)?( .*)?[:.].*")) {
                    return true;
                }
            }
        }
        return false;
    }

    /** A bad auto-only setting stops the autos and only warns in BioBuzzRobot; a TeleOp-only one the other way round. */
    @Test
    public void eachSettingStopsOnlyTheOpModesThatUseIt() {
        double seat = BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN;
        double slow = BioBuzzConstants.Driving.SLOW_MODE_SCALE;
        try {
            BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN = 0.0;
            assertTrue(startsWith(ConstantsCheck.run().errors, "Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN ("));
            assertTrue(ConstantsCheck.runBioBuzz().ok() && startsWith(ConstantsCheck.runBioBuzz().warnings, "Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN ("));
            BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN = seat;
            BioBuzzConstants.Driving.SLOW_MODE_SCALE = 0.05;
            assertTrue(startsWith(ConstantsCheck.runBioBuzz().errors, "Driving.SLOW_MODE_SCALE ("));
            assertTrue(ConstantsCheck.run().ok() && startsWith(ConstantsCheck.run().warnings, "Driving.SLOW_MODE_SCALE ("));
            assertTrue(startsWith(ConstantsCheck.runManual().errors, "Driving.SLOW_MODE_SCALE ("));
        } finally {
            BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN = seat;
            BioBuzzConstants.Driving.SLOW_MODE_SCALE = slow;
        }
    }

    /** Manual TeleOp checks only its own settings; NaN is refused like any value outside. */
    @Test
    public void manualTeleOpStopsOnItsOwnSettingsOnly() {
        double extend = BioBuzzConstants.Shovel.EXTEND_SEC;
        double open = BioBuzzConstants.Gate.OPEN_SEC;
        try {
            BioBuzzConstants.Gate.OPEN_SEC = Double.NaN;
            assertTrue(ConstantsCheck.runManual().ok());
            assertTrue(startsWith(ConstantsCheck.run().errors, "Gate.OPEN_SEC (NaN) must be 0.0 to 2.0 s"));
            BioBuzzConstants.Shovel.EXTEND_SEC = 0.0;
            assertTrue(startsWith(ConstantsCheck.runManual().errors, "Shovel.EXTEND_SEC ("));
        } finally {
            BioBuzzConstants.Shovel.EXTEND_SEC = extend;
            BioBuzzConstants.Gate.OPEN_SEC = open;
        }
    }

    /** The shipped settings pass the route runner's check and Robot Check's too. */
    @Test
    public void theOtherTwoSettingsChecksPass() {
        assertEquals("[]", RunSettingsCheck.run().errors.toString());
        assertEquals("[]", RobotCheckConfig.fromConstants().problems().toString());
    }
}
