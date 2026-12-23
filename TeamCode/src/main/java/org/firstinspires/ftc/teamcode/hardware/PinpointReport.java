package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.dashboard.EventLog;

import java.util.Locale;

/** A Pinpoint message, written to the robot log (tag {@link PinpointInit#TAG}) and the Kinetic event log. */
final class PinpointReport {
    private PinpointReport() {
    }

    static void info(String format, Object... args) {
        String message = String.format(Locale.ROOT, format, args);
        RobotLog.ii(PinpointInit.TAG, "%s", message);
        EventLog.event("info", "pinpoint", message);
    }

    static void warn(String format, Object... args) {
        String message = String.format(Locale.ROOT, format, args);
        RobotLog.ww(PinpointInit.TAG, "%s", message);
        EventLog.event("warn", "pinpoint", message);
    }
}
