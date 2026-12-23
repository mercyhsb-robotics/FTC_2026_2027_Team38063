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

    /** The same for one class. */
    static List<Field> fieldsOf(Class<?> c) {
        List<Field> out = new ArrayList<Field>();
        addFields(c, out);
        return out;
    }

    /** True if Kinetic shows the setting: it can change and is not excluded. */
    private static boolean live(Field f) {
        KineticTunable a = f.getAnnotation(KineticTunable.class);
        return !Modifier.isFinal(f.getModifiers()) && (a == null || !a.exclude());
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
    static String name(Field f) {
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
     * Every field with {@code @KineticTunable} in the registered classes.
     * Min is not above max, the step is a number of 0 or more, a range sits only on a number field, and the value in the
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
     * The fields with role GAIN.
     * Exactly the four flywheel PIDF gains, all in class Shooter (the Kinetic PID tuner looks for GAIN fields whose class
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

    /** At most 90 live settings, each with a label, one short description, and a range if it is a number; the rest is final or excluded. */
    @Test
    public void atMost90SettingsAreLiveAndEachExplainsItself() {
        int live = 0;
        for (Field f : allFields()) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            if (live(f)) {
                live++;
                assertNotNull(name(f) + " needs @KineticTunable", a);
                assertFalse(name(f) + " needs a label", a.label().isEmpty());
                assertFalse(name(f) + " needs a description", a.description().isEmpty());
                assertTrue(name(f) + " needs a min", !NUMERIC_TYPES.contains(f.getType()) || a.min() > Double.NEGATIVE_INFINITY);
            }
            if (Modifier.isFinal(f.getModifiers()) && f.getType().isArray()) {
                assertTrue(name(f) + " is a final array: Kinetic could change it in place, so exclude it", a != null && a.exclude());
            }
        }
        assertTrue(live + " live settings: keep the list short", live > 0 && live <= 90);
    }

    /** Values the code reads only at INIT are locked while RUNNING, so Kinetic never shows a change that does nothing. */
    @Test
    public void initOnlyValuesAreLockedWhileRunning() throws Exception {
        for (String name : new String[]{"FLYWHEEL_APPLY_PIDF", "AT_SPEED_BELOW_FRAC", "AT_SPEED_ABOVE_FRAC"}) {
            KineticTunable a = BioBuzzConstants.Shooter.class.getField(name).getAnnotation(KineticTunable.class);
            assertFalse(name + " needs whileRunning = false", a.whileRunning());
        }
    }
}
