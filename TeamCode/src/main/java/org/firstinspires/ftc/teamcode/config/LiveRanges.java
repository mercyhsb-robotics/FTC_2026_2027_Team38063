package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * The INIT check's one-setting rules: every setting that can change must be inside the range of its own {@code @KineticTunable} line,
 * so Kinetic and INIT can never disagree. DiagnosticsSettings has its own check (RobotCheckConfig).
 */
final class LiveRanges {
    /** The settings Manual TeleOp uses; the ranges of all others cannot stop it. */
    private static final List<String> MANUAL = Arrays.asList("Driving.SLOW_MODE_SCALE", "Shooter.MANUAL_TARGET_TPS", "Shooter.MANUAL_MIN_TPS",
            "Shooter.MANUAL_SPEED_STEP_TPS", "Shooter.MANUAL_SPEED_MIN_TPS", "Shooter.MANUAL_SPEED_MAX_TPS", "Shooter.FEEDER_REVERSE_POWER",
            "Shovel.STOP_SERVO_DEG", "Shovel.STOWED_DEG", "Shovel.EXTENDED_DEG", "Shovel.EXTEND_SEC");
    /** Settings only the TeleOps use: a group ("Park.") or one setting. */
    private static final String[] TELEOP_ONLY = {"Driving.", "Park.", "Positioning.", "Light.", "Shooter.MANUAL_", "AutoShoot.PRESPIN_"};
    /** Settings of an AUTO_ONLY group that BioBuzzRobot uses too. */
    private static final String[] SHARED = {"Auto.ODOMETRY_FIX_", "Auto.TIME_PER_SHOT_SEC", "Checker.HIVE_SOLID_HEIGHT_IN"};
    private static final String[] AUTO_ONLY = {"Auto.", "Checker.", "Run."};

    /** One number setting and its range; found once, because reading annotations is slow on the hub and PLAY checks again. */
    private static final class Rule {
        final Field field;
        final KineticTunable range;
        final String name;

        Rule(Field field, KineticTunable range, String name) {
            this.field = field;
            this.range = range;
            this.name = name;
        }
    }

    private static final List<Rule> RULES = new ArrayList<Rule>();

    static {
        for (Class<?> file : new Class<?>[]{BioBuzzConstants.class, AutoAimSettings.class, AutoPlanning.class}) {
            for (Class<?> group : file.getDeclaredClasses()) {
                for (Field f : group.getDeclaredFields()) {
                    KineticTunable k = f.getAnnotation(KineticTunable.class);
                    String name = group.getSimpleName() + "." + f.getName();
                    boolean number = f.getType() == double.class || f.getType() == int.class;
                    boolean hasRange = k != null && (k.min() > Double.NEGATIVE_INFINITY || k.max() < Double.POSITIVE_INFINITY);
                    if (number && hasRange && !Modifier.isFinal(f.getModifiers())) {
                        RULES.add(new Rule(f, k, name));
                    }
                }
            }
        }
    }

    private LiveRanges() {
    }

    /** Adds an error for each setting outside its range to the report of the OpModes that use it. */
    static void check(ConstantsCheck.Report shared, ConstantsCheck.Report autoOnly, ConstantsCheck.Report teleOp) {
        for (Rule rule : RULES) {
            boolean auto = startsWithAny(rule.name, AUTO_ONLY) && !startsWithAny(rule.name, SHARED);
            check(startsWithAny(rule.name, TELEOP_ONLY) ? teleOp : auto ? autoOnly : shared, rule);
        }
    }

    /** The same for the settings Manual TeleOp uses. */
    static void checkManual(ConstantsCheck.Report r) {
        for (Rule rule : RULES) {
            if (MANUAL.contains(rule.name)) {
                check(r, rule);
            }
        }
    }

    private static void check(ConstantsCheck.Report r, Rule rule) {
        double value;
        try {
            value = rule.field.getDouble(null);
        } catch (IllegalAccessException e) {
            throw new IllegalStateException(rule.name, e);
        }
        KineticTunable k = rule.range;
        if (!(value >= k.min() && value <= k.max())) {
            String limits = k.max() == Double.POSITIVE_INFINITY ? "at least " + k.min() : k.min() + " to " + k.max();
            r.errors.add(rule.name + " (" + value + ") must be " + limits + (k.units().isEmpty() ? "" : " " + k.units())
                    + (k.description().isEmpty() ? "." : ": " + k.description()));
        }
    }

    private static boolean startsWithAny(String name, String[] starts) {
        for (String s : starts) {
            if (name.startsWith(s)) {
                return true;
            }
        }
        return false;
    }
}
