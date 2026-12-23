package org.firstinspires.ftc.teamcode.logic.robotcheck;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Numbers and wheel names as the Robot Check shows them. Wheel index: front-left, back-left, front-right, back-right. */
public final class RobotCheckText {
    private RobotCheckText() {
    }

    private static final String[] WHEELS = {"front-left", "back-left", "front-right", "back-right"};
    private static final String[] PEDRO_SETTINGS = {
            "c.frontLeftDirection", "c.backLeftDirection", "c.frontRightDirection", "c.backRightDirection"};
    private static final String[] LEGACY_SETTINGS = {"frontLeftMotor", "backLeftMotor", "frontRightMotor", "backRightMotor"};

    /** No decimals. */
    public static String f0(double value) {
        return String.format(Locale.US, "%.0f", value);
    }

    /** One decimal. */
    public static String f1(double value) {
        return String.format(Locale.US, "%.1f", value);
    }

    public static String wheel(int index) {
        return WHEELS[index];
    }

    /** The direction setting in pedro/Constants.java, drivetrainConfig. */
    public static String wheelPedroSetting(int index) {
        return PEDRO_SETTINGS[index];
    }

    /** The motor variable in {@code MecanumDrive.configureMotors()}. */
    public static String wheelLegacySetting(int index) {
        return LEGACY_SETTINGS[index];
    }

    // not String.join: it needs Android API 26
    public static String join(List<String> parts, String separator) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < parts.size(); i++) {
            if (i > 0) {
                sb.append(separator);
            }
            sb.append(parts.get(i));
        }
        return sb.toString();
    }

    /** Empty text = empty list. */
    public static List<String> lines(String text) {
        List<String> out = new ArrayList<String>();
        if (text == null || text.isEmpty()) {
            return out;
        }
        for (String line : text.split("\n")) {
            out.add(line);
        }
        return out;
    }
}
