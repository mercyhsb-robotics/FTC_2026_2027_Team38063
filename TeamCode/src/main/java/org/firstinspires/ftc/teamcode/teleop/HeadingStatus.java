package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.autoshoot.core.Button;
import org.firstinspires.ftc.teamcode.autoshoot.core.RobotCheckText;

/** The "heading not zeroed" warning line of the Manual TeleOp screen. Plain Java, no FTC SDK, so a unit test can check it. */
public final class HeadingStatus {
    private HeadingStatus() {
    }

    /**
     * True while the warning must show: field-centric drive is on, the IMU works, and the heading was not zeroed this run.
     * Robot-centric drive does not use the heading, so it needs no warning.
     */
    public static boolean needsWarning(boolean imuOk, boolean fieldCentric, boolean headingZeroed) {
        return imuOk && fieldCentric && !headingZeroed;
    }

    /** The warning line, or null when none is needed. {@code holdSec} = seconds the button must be held. */
    public static String warning(boolean imuOk, boolean fieldCentric, boolean headingZeroed, Button resetButton, double holdSec) {
        if (!needsWarning(imuOk, fieldCentric, headingZeroed)) {
            return null;
        }
        return "HEADING NOT ZEROED: face the robot away from you and hold " + RobotCheckText.button(resetButton)
                + " for " + RobotCheckText.f1(holdSec) + " s";
    }
}
