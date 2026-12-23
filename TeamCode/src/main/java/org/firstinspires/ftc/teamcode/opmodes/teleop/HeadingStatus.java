package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText;

/** The "heading not zeroed" warning line of the Manual TeleOp screen. */
final class HeadingStatus {
    private HeadingStatus() {
    }

    /** The warning, or null: robot-centric drive or a failed IMU needs no heading. {@code holdSec} = how long the button is held. */
    static String warning(boolean imuOk, boolean fieldCentric, boolean headingZeroed, Button resetButton, double holdSec) {
        if (!imuOk || !fieldCentric || headingZeroed) {
            return null;
        }
        return "HEADING NOT ZEROED: face away, hold " + resetButton.shortLabel() + " for " + RobotCheckText.f1(holdSec) + " s";
    }
}
