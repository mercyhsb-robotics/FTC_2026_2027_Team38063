package org.firstinspires.ftc.teamcode.dashboard;

import com.kinetic.Kinetic;

/**
 * Event lines for the Kinetic app's Logs page. Always next to a RobotLog line, never instead of it: tools/compare-pose-logs.py
 * reads the robot log. Send events only, never a line per loop. Nothing in competition mode; never throws.
 */
public final class EventLog {
    private EventLog() {
    }

    /**
     * @param level debug, info, warn or error
     * @param src   the tag the page filters on: "pinpoint", "auto", "teleop", "shooter" or "action"
     */
    public static void event(String level, String src, String text) {
        DashboardHooks.send(() -> Kinetic.log(level, src, text));
    }
}
