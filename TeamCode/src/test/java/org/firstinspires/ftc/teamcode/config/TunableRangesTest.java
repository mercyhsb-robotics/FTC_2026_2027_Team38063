package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Array;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.TreeSet;

import com.kinetic.KineticRoles;
import com.kinetic.KineticTunable;

import org.junit.Test;

/**
 * Checks the {@code @KineticTunable} lines of config/ the way Kinetic does when it starts: a bad one is ignored on the robot
 * (logged once), so it must fail here instead. Also checks the rules this team chose: PID gains in Shooter only, final arrays hidden,
 * INIT-only values locked while RUNNING.
 */
public class TunableRangesTest {
    /** The classes DashboardSetup.register gives to Kinetic.tunables (keep the two lists the same). */
    private static final Class<?>[] REGISTERED = {BioBuzzConstants.class, Controls.class, AutoAimSettings.class, AutoPlanning.class,
            DiagnosticsSettings.class, GameRules.class, FieldGeometry.class, HardwareNames.class};

    /** Field types a range may go on (numbers, and arrays or tables of numbers), as in Kinetic's Tunables.isNumericType. */
    private static final List<Class<?>> NUMERIC_TYPES = Arrays.<Class<?>>asList(double.class, float.class, int.class, long.class,
            short.class, byte.class, double[].class, float[].class, int[].class, long[].class, double[][].class, int[][].class);

    /** Every public static field of the registered classes and their nested classes (what Kinetic looks at). */
    private static List<Field> allFields() {
        List<Field> out = new ArrayList<Field>();
        for (Class<?> c : REGISTERED) {
            addFields(c, out);
        }
        return out;
    }

    private static void addFields(Class<?> c, List<Field> out) {
        for (Field f : c.getDeclaredFields()) {
            int mod = f.getModifiers();
            if (Modifier.isStatic(mod) && Modifier.isPublic(mod) && !f.isSynthetic()) {
                out.add(f);
            }
        }
        for (Class<?> nested : c.getDeclaredClasses()) {
            if (Modifier.isStatic(nested.getModifiers()) && !nested.isEnum()) {
                addFields(nested, out);
            }
        }
    }

    /** "Shooter.FLYWHEEL_PIDF_P" style name for messages. */
    private static String name(Field f) {
        return f.getDeclaringClass().getSimpleName() + "." + f.getName();
    }

    /** The first number in v (a number or an array of numbers, any depth) outside [min, max]; null if all are inside. */
    private static Double firstOutside(Object v, double min, double max) {
        if (v instanceof Number) {
            double d = ((Number) v).doubleValue();
            return d < min || d > max || Double.isNaN(d) ? d : null;
        }
        if (v != null && v.getClass().isArray()) {
            for (int i = 0; i < Array.getLength(v); i++) {
                Double bad = firstOutside(Array.get(v, i), min, max);
                if (bad != null) {
                    return bad;
                }
            }
        }
        return null;
    }

    /**
     * Situation: every field with {@code @KineticTunable} in the registered classes.
     * Expected: min is not above max, the step is a number of 0 or more, a range sits only on a number field, and the value in the
     * code (every element of an array) is inside the range. Otherwise Kinetic would drop the range on the robot.
     */
    @Test
    public void everyRangeIsValidAndHoldsTheCodeValue() throws Exception {
        int ranged = 0;
        for (Field f : allFields()) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            if (a == null || a.exclude()) {
                continue;
            }
            assertFalse(name(f) + ": min and max must be numbers", Double.isNaN(a.min()) || Double.isNaN(a.max()));
            assertTrue(name(f) + ": min is above max", a.min() <= a.max());
            assertTrue(name(f) + ": step must be a number of 0 or more", a.step() >= 0 && !Double.isInfinite(a.step()));
            boolean hasRange = a.min() > Double.NEGATIVE_INFINITY || a.max() < Double.POSITIVE_INFINITY;
            if (!hasRange) {
                continue;
            }
            ranged++;
            assertTrue(name(f) + ": a range only works on a number field", NUMERIC_TYPES.contains(f.getType()));
            f.setAccessible(true);
            Double bad = firstOutside(f.get(null), a.min(), a.max());
            assertTrue(name(f) + ": the code value " + bad + " is outside " + a.min() + ".." + a.max(), bad == null);
        }
        assertTrue("only " + ranged + " ranged fields: were the annotations removed?", ranged >= 20);
    }

    /**
     * Situation: the fields with role GAIN.
     * Expected: exactly the four flywheel PIDF gains, all in class Shooter (the Kinetic PID tuner looks for GAIN fields whose class
     * name is the mechanism name "Shooter"), none below 0 and none locked while RUNNING (gains are tuned live).
     */
    @Test
    public void theFourFlywheelGainsAreTheOnlyGainsAndLiveInShooter() {
        TreeSet<String> gains = new TreeSet<String>();
        for (Field f : allFields()) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            if (a != null && KineticRoles.GAIN.equals(a.role())) {
                gains.add(name(f));
                assertEquals(name(f) + " must be in class Shooter", "Shooter", f.getDeclaringClass().getSimpleName());
                assertTrue(name(f) + " must not go below 0", a.min() >= 0);
                assertTrue(name(f) + " must stay live", a.whileRunning());
                assertFalse(name(f) + " must not be final", Modifier.isFinal(f.getModifiers()));
            }
        }
        assertEquals(new TreeSet<String>(Arrays.asList("Shooter.FLYWHEEL_PIDF_D", "Shooter.FLYWHEEL_PIDF_F", "Shooter.FLYWHEEL_PIDF_I",
                "Shooter.FLYWHEEL_PIDF_P")), gains);
    }

    /**
     * Situation: exclude = true, and every public static final array.
     * Expected: exclude sits only on final fields (a tunable value must stay tunable), and every final array is excluded: Kinetic
     * could otherwise change a FIXED array in place, and a saved change would carry into matches.
     */
    @Test
    public void excludeIsOnlyOnFinalFieldsAndEveryFinalArrayIsExcluded() {
        int excluded = 0;
        for (Field f : allFields()) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            boolean exclude = a != null && a.exclude();
            boolean fin = Modifier.isFinal(f.getModifiers());
            if (exclude) {
                excluded++;
                assertTrue(name(f) + ": exclude only on a final field", fin);
            }
            if (fin && f.getType().isArray()) {
                assertTrue(name(f) + " is a final array: add @KineticTunable(exclude = true)", exclude);
            }
        }
        assertTrue("excluded " + excluded, excluded >= 5);
    }

    /**
     * Situation: values the code reads only at INIT (flywheel setup, Limelight poll rate, frame detector).
     * Expected: whileRunning = false, so Kinetic shows "Locked while running" instead of a change that does nothing.
     */
    @Test
    public void initOnlyValuesAreLockedWhileRunning() throws Exception {
        Field[] initOnly = {
                BioBuzzConstants.Shooter.class.getField("FLYWHEEL_APPLY_PIDF"),
                BioBuzzConstants.Shooter.class.getField("FLYWHEEL_BRAKE_ON_STOP"),
                HardwareNames.class.getField("POLL_RATE_HZ"),
                AutoAimSettings.Tags.class.getField("FRAME_STALL_MS"),
                AutoAimSettings.Tags.class.getField("TS_DISTRUST_AFTER_REPLIES")};
        for (Field f : initOnly) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            assertNotNull(name(f) + " needs @KineticTunable(whileRunning = false)", a);
            assertFalse(name(f) + " needs whileRunning = false", a.whileRunning());
        }
    }

    /**
     * Situation: the flywheel speed limit Kinetic uses, against ConstantsCheck's own limit for MANUAL_SPEED_MAX_TPS.
     * Expected: Kinetic's limit is not tighter, so it never refuses a speed that ConstantsCheck accepts; the Shooter Tuner slider uses it.
     */
    @Test
    public void theKineticSpeedLimitIsNotTighterThanConstantsCheck() {
        // Ask ConstantsCheck itself: one tick/s over Kinetic's limit must be refused.
        double over = BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS + 1.0;
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkManualControls(r, 0.5, 25.0, 800.0, over, 1000.0, new Button[0], new String[0]);
        boolean refused = false;
        for (String e : r.errors) {
            refused |= e.startsWith("Shooter.MANUAL_SPEED_MAX_TPS");
        }
        assertTrue("ConstantsCheck accepts MANUAL_SPEED_MAX_TPS above FLYWHEEL_MAX_TPS: " + r.errors, refused);
        assertEquals(BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS, DiagnosticsSettings.SHOOTER_TUNER_MAX_TPS, 0.0);
        assertTrue(DiagnosticsSettings.SHOOTER_TUNER_MAX_RANGE_IN >= FieldGeometry.SIZE_IN);
    }
}
