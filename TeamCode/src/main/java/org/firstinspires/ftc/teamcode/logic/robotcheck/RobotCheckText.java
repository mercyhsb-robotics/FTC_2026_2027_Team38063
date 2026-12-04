package org.firstinspires.ftc.teamcode.logic.robotcheck;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Turns numbers and wheel names into the plain words the Robot Check shows on the Driver Station. Plain Java, no FTC SDK. */
public final class RobotCheckText {
    private RobotCheckText() {
    }

    /** A number with no decimals (ticks/s, whole degrees). */
    public static String f0(double value) {
        return String.format(Locale.US, "%.0f", value);
    }

    /** A number with one decimal (inches, volts, seconds). */
    public static String f1(double value) {
        return String.format(Locale.US, "%.1f", value);
    }

    /** Name of wheel {@code index} (0 front-left, 1 back-left, 2 front-right, 3 back-right), lower case. */
    public static String wheel(int index) {
        switch (index) {
            case 0:
                return "front-left";
            case 1:
                return "back-left";
            case 2:
                return "front-right";
            default:
                return "back-right";
        }
    }

    /** The Pedro setting for the direction of wheel {@code index} (pedro/Constants.java, drivetrainConfig). */
    public static String wheelPedroSetting(int index) {
        switch (index) {
            case 0:
                return "c.frontLeftDirection";
            case 1:
                return "c.backLeftDirection";
            case 2:
                return "c.frontRightDirection";
            default:
                return "c.backRightDirection";
        }
    }

    /** The variable for the direction of wheel {@code index} in the backup drive and Manual TeleOp ({@code MecanumDrive.configureMotors()}). */
    public static String wheelLegacySetting(int index) {
        switch (index) {
            case 0:
                return "frontLeftMotor";
            case 1:
                return "backLeftMotor";
            case 2:
                return "frontRightMotor";
            default:
                return "backRightMotor";
        }
    }

    /** Joins the parts with the separator between them. */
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

    /** Splits a text into its lines (empty text gives an empty list). */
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
