package org.firstinspires.ftc.teamcode.dashboard;

import com.kinetic.Kinetic;
import com.kinetic.KineticControls;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;

/**
 * Gamepad labels for the Kinetic app (Controllers page and the printable controller sheet). One map per OpMode, named
 * like the Driver Station shows it. Buttons are read from {@code Controls}, so the labels follow a button change made in
 * code. Same text as docs/CONTROLS.md. Sent at startup, or on the first loop after competition mode turns off; does
 * nothing in competition mode.
 */
public final class ControlLabels {
    /** Driver Station OpMode names (the name in each @TeleOp / @Autonomous line). */
    static final String MANUAL_TELEOP = "Manual TeleOp";
    static final String AUTO_ROUTE_PICKER = "Auto Route Picker";
    static final String BIOBUZZ_ROBOT = "BioBuzzRobot";
    static final String SHOOTER_TUNER = "Shooter Tuner";
    static final String ROBOT_CHECK = "00 Robot Check";
    static final String LIMELIGHT_DIAGNOSTIC = "Limelight Diagnostic";

    private static boolean sent; // true once the maps were sent (or tried) outside competition mode

    private ControlLabels() {
    }

    /** Publishes every map. At startup, or once from publishIfMissed; never throws. */
    public static void publishAll() {
        try {
            if (Kinetic.isCompetitionMode()) {
                return;
            }
            sent = true; // set first: a map that throws is not retried every loop
            for (Sheet s : all()) {
                publish(s);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Sends the maps if startup missed them (competition mode was on at boot). One boolean read once sent. */
    public static void publishIfMissed() {
        if (sent || Kinetic.isCompetitionMode()) {
            return;
        }
        publishAll();
    }

    /** Every map, in Driver Station menu order. */
    static List<Sheet> all() {
        List<Sheet> list = new ArrayList<Sheet>();
        list.add(manualTeleOp());
        list.add(autoRoutePicker());
        list.add(bioBuzzRobot());
        list.add(shooterTuner());
        list.add(robotCheck());
        list.add(limelightDiagnostic());
        return list;
    }

    /** Sends one map: clears the old one first, so a button that moved does not keep its old label. */
    private static void publish(Sheet s) {
        KineticControls map = Kinetic.controls(s.name).clear().opMode(s.name);
        for (Entry e : s.entries()) {
            map.bind(e.pad, e.control, e.action()).mode(e.mode());
            if (e.initOnly()) {
                map.initOnly();
            }
            if (e.note != null) {
                map.note(e.note);
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ the maps

    /** "Manual TeleOp": gamepad 1 drives; most buttons work on either gamepad (ManualTeleOp, ManualMechanisms). */
    static Sheet manualTeleOp() {
        Sheet s = new Sheet(MANUAL_TELEOP);
        s.driver("left_stick", "Drive (field-centric; robot-centric if the gyro failed)", KineticControls.AXIS, null);
        s.driver("right_stick_x", "Turn (right = clockwise)", KineticControls.AXIS, null);
        s.either("right_trigger", "SHOOT: flywheel spins up, feeds when fast enough", KineticControls.HOLD,
                "Let go: the flywheel brakes. " + jamButtons() + " (clear a jam) beats it.");
        s.either(id(Controls.INTAKE_BUTTON), "INTAKE: roller and corner servos pull POLLEN in", KineticControls.HOLD, null);
        s.either(id(Controls.SLOW_MODE_BUTTON), "Slow drive (" + num(BioBuzzConstants.Driving.SLOW_MODE_SCALE)
                + " of full speed)", KineticControls.HOLD, null);
        s.either(id(Controls.SPEED_UP_BUTTON), "Shoot speed +" + num(BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS)
                + " ticks/s", KineticControls.PRESS, null);
        s.either(id(Controls.SPEED_DOWN_BUTTON), "Shoot speed -" + num(BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS)
                + " ticks/s", KineticControls.PRESS, null);
        s.either(id(Controls.SPEED_RESET_BUTTON), "Shoot speed back to " + BioBuzzConstants.Shooter.MANUAL_TARGET_TPS
                + " ticks/s", KineticControls.PRESS, null);
        s.driver(id(Controls.DRIVE_MODE_BUTTON), "Switch field-centric / robot-centric", KineticControls.PRESS,
                "1 buzz = field, 2 blips = robot, long rumble = refused (no gyro).");
        s.driver(id(Controls.HEADING_RESET_BUTTON), "Zero heading: robot faces away from you (hold "
                + num(BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) + " s)", KineticControls.HOLD,
                "Works in INIT too. Two blips = done.");
        jamAndReverse(s, null);
        return s;
    }

    /** "Auto Route Picker": gamepad 1, INIT only; after PLAY the robot drives itself. */
    static Sheet autoRoutePicker() {
        Sheet s = new Sheet(AUTO_ROUTE_PICKER);
        s.init(id(Controls.MENU_PREVIOUS_ROUTE_BUTTON), "Previous route", null);
        s.init(id(Controls.MENU_NEXT_ROUTE_BUTTON), "Next route", null);
        s.init(id(Controls.ALLIANCE_RED_BUTTON), "Alliance RED", null);
        s.init(id(Controls.ALLIANCE_BLUE_BUTTON), "Alliance BLUE", null);
        return s;
    }

    /** "BioBuzzRobot": gamepad 1 drives and auto-scores; shoot, intake and jam buttons work on either gamepad. */
    static Sheet bioBuzzRobot() {
        Sheet s = new Sheet(BIOBUZZ_ROBOT);
        s.driver("left_stick", "Drive (field-centric by default)", KineticControls.AXIS,
                "Robot-centric while auto-score or park assist drives.");
        s.driver("right_stick_x", "Turn (right = clockwise)", KineticControls.AXIS, null);
        s.driver(id(Controls.SHOOT_BUTTON), "Auto-score: drive, aim, shoot every POLLEN", KineticControls.HOLD,
                "Let go to stop. " + jamButtons() + " cancels it.");
        s.driver(id(Controls.TOGGLE_HIVE_BUTTON), "Flip which HIVE cell is UP", KineticControls.PRESS, null);
        s.driver(id(Controls.PARK_BUTTON), "Park assist: drive into own LOADING ZONE", KineticControls.HOLD,
                "Needs Position: KNOWN. Let go to stop.");
        s.driver(id(Controls.DRIVE_MODE_BUTTON), "Switch field-centric / robot-centric", KineticControls.PRESS, null);
        s.driver(id(Controls.HEADING_RESET_BUTTON), "Set field heading: front faces away (hold "
                + num(BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) + " s)", KineticControls.HOLD,
                "Only when no automatic feature runs.");
        s.driver(id(Controls.SLOW_MODE_BUTTON), "Slow drive", KineticControls.HOLD, null);
        s.either("right_trigger", "SHOOT at " + BioBuzzConstants.Shooter.MANUAL_TARGET_TPS + " ticks/s",
                KineticControls.HOLD, null);
        s.either(id(Controls.INTAKE_BUTTON), "INTAKE: roller and corner servos pull POLLEN in", KineticControls.HOLD, null);
        jamAndReverse(s, "Also cancels auto-score and park assist.");
        // INIT (gamepad 1).
        s.init(id(Controls.ALLIANCE_RED_BUTTON), "Alliance RED", null);
        s.init(id(Controls.ALLIANCE_BLUE_BUTTON), "Alliance BLUE", null);
        s.init(id(Controls.SHOOT_BUTTON), "Next start pose", "INIT start poses: NONE, AUTO, START PLACE.");
        return s;
    }

    /** "Shooter Tuner": gamepad 1; its buttons are fixed in ShooterTuner.java. */
    static Sheet shooterTuner() {
        Sheet s = new Sheet(SHOOTER_TUNER);
        String speed = num(BioBuzzConstants.Shooter.TUNER_SPEED_STEP_TPS);
        String bigSpeed = num(BioBuzzConstants.Shooter.TUNER_SPEED_BIG_STEP_TPS);
        String range = num(BioBuzzConstants.Shooter.TUNER_RANGE_STEP_IN);
        String bigRange = num(BioBuzzConstants.Shooter.TUNER_RANGE_BIG_STEP_IN);
        s.driver("dpad_up", "Target speed +" + speed + " ticks/s", KineticControls.PRESS, null);
        s.driver("dpad_down", "Target speed -" + speed + " ticks/s", KineticControls.PRESS, null);
        s.driver("dpad_right", "Range +" + range + " in", KineticControls.PRESS, null);
        s.driver("dpad_left", "Range -" + range + " in", KineticControls.PRESS, null);
        s.driver("left_bumper", "Big steps with the D-pad", KineticControls.HOLD, null);
        s.driver("left_bumper+dpad_up", "Target speed +" + bigSpeed + " ticks/s", KineticControls.PRESS, null);
        s.driver("left_bumper+dpad_down", "Target speed -" + bigSpeed + " ticks/s", KineticControls.PRESS, null);
        s.driver("left_bumper+dpad_right", "Range +" + bigRange + " in", KineticControls.PRESS, null);
        s.driver("left_bumper+dpad_left", "Range -" + bigRange + " in", KineticControls.PRESS, null);
        s.driver("a", "Flywheel start / stop", KineticControls.TOGGLE, null);
        s.driver("b", "Feed POLLEN (only while the flywheel runs)", KineticControls.HOLD, null);
        s.driver("y", "Record a shot table row (range, speed)", KineticControls.PRESS, null);
        s.driver("x", "Forget all recorded rows", KineticControls.PRESS, null);
        return s;
    }

    /** "00 Robot Check": gamepad 1. In the gamepad step every button is only tested. */
    static Sheet robotCheck() {
        Sheet s = new Sheet(ROBOT_CHECK);
        s.driver(id(Controls.ROBOT_CHECK_YES_BUTTON), "Yes / continue / start this step", KineticControls.PRESS, null);
        s.driver(id(Controls.ROBOT_CHECK_NO_BUTTON), "No, there is a problem (also stops a motor)", KineticControls.PRESS, null);
        s.driver(id(Controls.ROBOT_CHECK_SKIP_BUTTON), "Skip this step (not the safety step)", KineticControls.PRESS, null);
        s.driver(id(Controls.ROBOT_CHECK_REPEAT_BUTTON), "Do this step again", KineticControls.PRESS, null);
        s.driver(id(Controls.ROBOT_CHECK_GAMEPAD_FINISH_BUTTON), "Finish the gamepad step early", KineticControls.PRESS, null);
        s.driver(id(Controls.ROBOT_CHECK_SCROLL_UP_BUTTON), "Scroll the summary up", KineticControls.PRESS, null);
        s.driver(id(Controls.ROBOT_CHECK_SCROLL_DOWN_BUTTON), "Scroll the summary down", KineticControls.PRESS, null);
        return s;
    }

    /** "Limelight Diagnostic": gamepad 1, INIT only. The robot does not drive. */
    static Sheet limelightDiagnostic() {
        Sheet s = new Sheet(LIMELIGHT_DIAGNOSTIC);
        s.init(id(Controls.ALLIANCE_RED_BUTTON), "Alliance RED", null);
        s.init(id(Controls.ALLIANCE_BLUE_BUTTON), "Alliance BLUE", null);
        return s;
    }

    /** The jam and reverse buttons of ManualMechanisms (both TeleOps, either gamepad). */
    private static void jamAndReverse(Sheet s, String jamNote) {
        s.either(id(Controls.UNJAM_INDEXER_BUTTON), "Indexer backward slowly (clear a jam)", KineticControls.HOLD, jamNote);
        s.either(id(Controls.UNJAM_SHOOTER_BUTTON), "Flywheel backward slowly (clear a jam)", KineticControls.HOLD,
                jamNote == null ? "Brakes when you let go." : "Brakes when you let go. " + jamNote);
        s.either(id(Controls.REVERSE_INTAKE_BUTTON), "Intake roller backward (push POLLEN out)", KineticControls.HOLD, null);
        s.either(id(Controls.REVERSE_FEELERS_BUTTON), "Corner servos backward (push POLLEN out)", KineticControls.HOLD, null);
    }

    /** Kinetic control id of a button: DPAD_UP -> "dpad_up", BACK -> "back". Null for null. */
    static String id(Button b) {
        return b == null ? null : b.name().toLowerCase(Locale.ROOT);
    }

    /** The two jam buttons as text, for example "Y or B". */
    static String jamButtons() {
        Button a = Controls.UNJAM_INDEXER_BUTTON;
        Button b = Controls.UNJAM_SHOOTER_BUTTON;
        return (a == null ? "?" : a.label()) + " or " + (b == null ? "?" : b.label());
    }

    /** A number without a useless ".0": 25.0 -> "25", 0.5 -> "0.5". */
    static String num(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v);
    }

    // ------------------------------------------------------------------------------------------------ building a map

    /**
     * One OpMode's labels before they are sent. Two labels on the same gamepad and control are merged into one line,
     * because Kinetic keeps only the last one (for example D-pad up in BioBuzzRobot: auto-score, and in INIT the start pose).
     */
    static final class Sheet {
        final String name;
        private final LinkedHashMap<String, Entry> entries = new LinkedHashMap<String, Entry>();

        Sheet(String name) {
            this.name = name;
        }

        /** Gamepad 1, after PLAY. */
        void driver(String control, String action, String mode, String note) {
            add(1, control, action, mode, false, note);
        }

        /** Gamepad 1 and gamepad 2, after PLAY. */
        void either(String control, String action, String mode, String note) {
            add(1, control, action, mode, false, note);
            add(2, control, action, mode, false, note);
        }

        /** Gamepad 1, during INIT only (one press). */
        void init(String control, String action, String note) {
            add(1, control, action, KineticControls.PRESS, true, note);
        }

        /** Adds a label, or merges it into the label already on that gamepad and control. A null control is skipped. */
        void add(int pad, String control, String action, String mode, boolean initOnly, String note) {
            if (control == null) {
                return;
            }
            String key = pad + ":" + control;
            Entry e = entries.get(key);
            if (e == null) {
                e = new Entry(pad, control);
                entries.put(key, e);
            }
            e.add(action, mode, initOnly, note);
        }

        /** The labels in the order they were first added. */
        List<Entry> entries() {
            return Collections.unmodifiableList(new ArrayList<Entry>(entries.values()));
        }
    }

    /** One gamepad control and everything it does in one OpMode. */
    static final class Entry {
        final int pad;
        final String control;
        private final List<String> play = new ArrayList<String>();
        private final List<String> init = new ArrayList<String>();
        private String playMode;
        private String initMode;
        String note;

        Entry(int pad, String control) {
            this.pad = pad;
            this.control = control;
        }

        void add(String action, String mode, boolean initOnly, String extraNote) {
            if (initOnly) {
                init.add(action);
                initMode = merge(initMode, mode);
            } else {
                play.add(action);
                playMode = merge(playMode, mode);
            }
            if (extraNote != null) {
                note = note == null ? extraNote : note + " " + extraNote;
            }
        }

        /** Two different modes on one control count as "other". */
        private static String merge(String old, String mode) {
            return old == null || old.equals(mode) ? mode : KineticControls.OTHER;
        }

        /** True when the control works only during INIT. */
        boolean initOnly() {
            return play.isEmpty();
        }

        /** "Auto-score ...", or with an INIT job too: "Auto-score ...; INIT: Next start pose". */
        String action() {
            String p = join(play);
            String i = join(init);
            if (p.isEmpty()) {
                return i;
            }
            return i.isEmpty() ? p : p + "; INIT: " + i;
        }

        /** The mode after PLAY, or the INIT mode for an INIT-only control. */
        String mode() {
            return playMode != null ? playMode : initMode;
        }

        private static String join(List<String> parts) {
            StringBuilder sb = new StringBuilder();
            for (String s : parts) {
                if (sb.length() > 0) {
                    sb.append(" / ");
                }
                sb.append(s);
            }
            return sb.toString();
        }
    }
}
