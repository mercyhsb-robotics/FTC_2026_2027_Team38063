package org.firstinspires.ftc.teamcode.dashboard;

import com.kinetic.Kinetic;

/**
 * Event lines for the Kinetic app's Logs page (and its session recordings): Pinpoint faults, route summaries, shooter rows and the
 * Act log, with a source the page can filter on ("pinpoint", "auto", "teleop", "shooter", "action"). Always next to the RobotLog line, never
 * instead of it: logcat tags and tools/compare-pose-logs.py keep working. Outside competition mode the robot log gets such a line
 * twice (once under each tag). Send events only, never a line per loop. Nothing in competition mode; never throws.
 */
public final class EventLog {
    private EventLog() {
    }

    /**
     * One line in the Kinetic log.
     *
     * @param level debug, info, warn or error
     * @param src   a short source tag: "pinpoint", "auto", "teleop", "shooter" or "action"
     * @param text  the line
     */
    public static void event(String level, String src, String text) {
        try {
            if (!Kinetic.isCompetitionMode()) {
                Kinetic.log(level, src, text);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }
}
