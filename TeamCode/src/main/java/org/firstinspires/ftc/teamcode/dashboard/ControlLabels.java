package org.firstinspires.ftc.teamcode.dashboard;

import com.kinetic.Kinetic;
import com.kinetic.KineticControls;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;

/**
 * Gamepad labels for the Kinetic app (Controllers page and printable sheet): one map per OpMode, named as on the Driver Station.
 * Buttons come from {@code Controls}, the two TeleOp maps from ControllerBindings (the booklet's table). Sent at startup, or on the
 * first loop after competition mode turns off.
 */
public final class ControlLabels {
    /** Driver Station OpMode names (the name in each @TeleOp / @Autonomous line). */
    static final String MANUAL_TELEOP = "Manual TeleOp";
    static final String AUTO_ROUTE_PICKER = "Auto Route Picker";
    static final String BIOBUZZ_ROBOT = "BioBuzzRobot";
    static final String SHOOTER_TUNER = "Shooter Tuner";
    static final String ROBOT_CHECK = "00 Robot Check";
    static final String LIMELIGHT_DIAGNOSTIC = "Limelight Diagnostic";
    static final String GATE_SERVO_SETUP = "Gate Servo Setup";
    static final String SHOVEL_SERVO_SETUP = "Shovel Servo Setup";
    /** Kinetic's map while no OpMode runs, and for every OpMode without its own map: the BioBuzzRobot layout. */
    static final String DEFAULT = "Default";

    /** OpModes with no gamepad buttons of their own: an empty map each, so the app does not show them the Default labels. */
    static final List<String> NO_LABELS = Collections.unmodifiableList(Arrays.asList(
            "Pedro Pose Live", "Pinpoint Live",
            "Pedro Path Test: Forward", "Pedro Path Test: Strafe",
            "Test Gamepad (Built-in)", "Test Hardware (Built-in)",
            "Kinetic Competition Mode", "Kinetic Device Tester", "Kinetic Drive Tuning", "Kinetic Mechanism Tuning"));

    private static boolean sent; // true once the maps were sent (or tried) outside competition mode

    private ControlLabels() {
    }

    /** Publishes every map. Never throws. */
    static void publishAll() {
        DashboardHooks.send(() -> {
            sent = true; // set first: a map that throws is not retried every loop
            for (Sheet s : all()) {
                publish(s);
            }
            for (String name : NO_LABELS) {
                Kinetic.controls(name).clear().opMode(name);
            }
        });
    }

    /** Sends the maps if startup missed them (competition mode was on at boot). */
    static void publishIfMissed() {
        if (!sent) {
            publishAll();
        }
    }

    /** Every map, in Driver Station menu order. */
    static List<Sheet> all() {
        return Arrays.asList(fromTable(MANUAL_TELEOP, ControllerBindings.manualTeleOp()), autoRoutePicker(),
                fromTable(BIOBUZZ_ROBOT, ControllerBindings.bioBuzzRobot()), shooterTuner(), robotCheck(), limelightDiagnostic(),
                gateServoSetup(), shovelServoSetup(), fromTable(DEFAULT, ControllerBindings.bioBuzzRobot()));
    }

    /** Sends one map, cleared first so a button that moved does not keep its old label. The Default map gets no OpMode name. */
    private static void publish(Sheet s) {
        KineticControls map = DEFAULT.equals(s.name) ? Kinetic.controls().clear() : Kinetic.controls(s.name).clear().opMode(s.name);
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

    // ---- the maps

    /** A map from the TeleOp table rows: gamepad 1 or both, INIT rows as INIT-only labels. */
    private static Sheet fromTable(String name, List<ControllerBindings.Binding> rows) {
        Sheet s = new Sheet(name);
        for (ControllerBindings.Binding b : rows) {
            String note = b.note.isEmpty() ? null : b.note;
            if (b.phase == ControllerBindings.Phase.INIT) {
                s.init(b.control.kineticId(), b.action, note);
            } else if (b.pad == ControllerBindings.Pad.EITHER) {
                s.either(b.control.kineticId(), b.action, mode(b.mode), note);
            } else {
                s.driver(b.control.kineticId(), b.action, mode(b.mode), note);
            }
        }
        return s;
    }

    /** The Kinetic mode of a table mode. */
    private static String mode(ControllerBindings.Mode m) {
        switch (m) {
            case HOLD:
                return KineticControls.HOLD;
            case AXIS:
                return KineticControls.AXIS;
            default:
                return KineticControls.PRESS;
        }
    }

    /** "Auto Route Picker": gamepad 1, INIT only; after PLAY the robot drives itself. */
    private static Sheet autoRoutePicker() {
        Sheet s = new Sheet(AUTO_ROUTE_PICKER);
        s.init(id(Controls.MENU_PREVIOUS_ROUTE_BUTTON), "Previous route in the set");
        s.init(id(Controls.MENU_NEXT_ROUTE_BUTTON), "Next route in the set");
        String sets = "Sets: " + RoutePicker.setTitles() + " (wraps).";
        s.init(id(Controls.MENU_PREVIOUS_SET_BUTTON), "Previous set of routes", sets);
        s.init(id(Controls.MENU_NEXT_SET_BUTTON), "Next set of routes", sets);
        s.init(id(Controls.ALLIANCE_RED_BUTTON), "Alliance RED");
        s.init(id(Controls.ALLIANCE_BLUE_BUTTON), "Alliance BLUE");
        s.init(id(Controls.MENU_PARK_SIDE_BUTTON), "Park at the other zone end", "LEFT / RIGHT as the drive team sees it. Team routes keep their park.");
        return s;
    }

    /** "Shooter Tuner": gamepad 1; its buttons are fixed in ShooterTuner.java. */
    private static Sheet shooterTuner() {
        Sheet s = new Sheet(SHOOTER_TUNER);
        String speed = num(BioBuzzConstants.Shooter.TUNER_SPEED_STEP_TPS);
        String bigSpeed = num(BioBuzzConstants.Shooter.TUNER_SPEED_BIG_STEP_TPS);
        String range = num(BioBuzzConstants.Shooter.TUNER_RANGE_STEP_IN);
        String bigRange = num(BioBuzzConstants.Shooter.TUNER_RANGE_BIG_STEP_IN);
        s.press("dpad_up", "Target speed +" + speed + " ticks/s");
        s.press("dpad_down", "Target speed -" + speed + " ticks/s");
        s.press("dpad_right", "Range +" + range + " in");
        s.press("dpad_left", "Range -" + range + " in");
        s.driver("left_bumper", "Big steps with the D-pad", KineticControls.HOLD, null);
        s.press("left_bumper+dpad_up", "Target speed +" + bigSpeed + " ticks/s");
        s.press("left_bumper+dpad_down", "Target speed -" + bigSpeed + " ticks/s");
        s.press("left_bumper+dpad_right", "Range +" + bigRange + " in");
        s.press("left_bumper+dpad_left", "Range -" + bigRange + " in");
        s.driver("a", "Flywheel start / stop", KineticControls.TOGGLE, null);
        s.driver("b", "Feed POLLEN (only while the flywheel runs)", KineticControls.HOLD, null);
        s.press("y", "Record a shot table row (range, speed)");
        s.press("x", "Forget all recorded rows");
        return s;
    }

    /** "Gate Servo Setup": gamepad 1 after PLAY; its buttons are fixed in GateServoSetup.java. No motors move. */
    private static Sheet gateServoSetup() {
        Sheet s = new Sheet(GATE_SERVO_SETUP);
        s.press("a", "Gate arm open / close");
        s.press("y", "Gate arm middle (straight up)");
        s.press("b", "3 open / close swings, 1 s apart (video)");
        return s;
    }

    /** "Shovel Servo Setup": gamepad 1 after PLAY; its buttons are fixed in ShovelServoSetup.java. No motors move. */
    private static Sheet shovelServoSetup() {
        Sheet s = new Sheet(SHOVEL_SERVO_SETUP);
        s.press("a", "Shovel STOWED");
        s.press("y", "Shovel EXTENDED");
        s.press("dpad_up", "1 deg more from the hard stop (toward the right)");
        s.press("dpad_down", "1 deg less from the hard stop");
        s.press("dpad_right", "10 deg more from the hard stop");
        s.press("dpad_left", "10 deg less from the hard stop (stops at STOWED)");
        s.press("x", "Record ZERO (the shovel just touches the hard stop)");
        s.press("b", "Record EXTENDED (full extension)");
        return s;
    }

    /** "00 Robot Check": gamepad 1. In the gamepad step every button is only tested. */
    private static Sheet robotCheck() {
        Sheet s = new Sheet(ROBOT_CHECK);
        s.press(id(Controls.ROBOT_CHECK_YES_BUTTON), "Yes / continue / start this step");
        s.press(id(Controls.ROBOT_CHECK_NO_BUTTON), "No, there is a problem (also stops a motor, closes the gate arm)");
        s.press(id(Controls.ROBOT_CHECK_SKIP_BUTTON), "Skip this step (not the safety step)");
        s.press(id(Controls.ROBOT_CHECK_REPEAT_BUTTON), "Do this step again");
        s.press(id(Controls.ROBOT_CHECK_GAMEPAD_FINISH_BUTTON), "Finish the gamepad step early");
        s.press(id(Controls.ROBOT_CHECK_SCROLL_UP_BUTTON), "Scroll the summary up");
        s.press(id(Controls.ROBOT_CHECK_SCROLL_DOWN_BUTTON), "Scroll the summary down");
        return s;
    }

    /** "Limelight Diagnostic": gamepad 1, INIT only. The robot does not drive. */
    private static Sheet limelightDiagnostic() {
        Sheet s = new Sheet(LIMELIGHT_DIAGNOSTIC);
        s.init(id(Controls.ALLIANCE_RED_BUTTON), "Alliance RED");
        s.init(id(Controls.ALLIANCE_BLUE_BUTTON), "Alliance BLUE");
        return s;
    }

    /** Kinetic control id of a button: DPAD_UP -> "dpad_up", BACK -> "back". Null for null. */
    static String id(Button b) {
        return b == null ? null : b.name().toLowerCase(Locale.ROOT);
    }

    /** A number without a useless ".0": 25.0 -> "25", 0.5 -> "0.5". */
    static String num(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v);
    }

    // ---- building a map

    /** One OpMode's labels. Two on the same gamepad and control are merged into one line: Kinetic keeps only the last one. */
    static final class Sheet {
        final String name;
        private final LinkedHashMap<String, Entry> entries = new LinkedHashMap<String, Entry>();

        Sheet(String name) {
            this.name = name;
        }

        /** Gamepad 1, after PLAY, one press. */
        void press(String control, String action) {
            driver(control, action, KineticControls.PRESS, null);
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
        void init(String control, String action) {
            init(control, action, null);
        }

        /** As above, with a note. */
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
