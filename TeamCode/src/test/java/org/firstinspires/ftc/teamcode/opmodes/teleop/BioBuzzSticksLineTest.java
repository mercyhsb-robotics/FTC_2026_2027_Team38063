package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;

/** Tests the BioBuzzRobot "Sticks" line: it must say what the sticks really do. */
public class BioBuzzSticksLineTest {

    /** Situation: Pedro/Pinpoint failed, so the backup drive runs. Expected: robot-centric, no field-centric or View hint. */
    @Test
    public void legacyDriveSaysRobotCentric() {
        String line = BioBuzzRobot.sticksLine(true, true, false, false, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER);
        assertTrue(line, line.startsWith("robot-centric (LEGACY drive"));
        assertTrue(line, line.contains(Button.LEFT_BUMPER.label() + " = slow"));
        assertFalse(line, line.contains("FIELD-CENTRIC"));
        assertFalse(line, line.contains(Button.BACK.label()));
    }

    /** Situation: Pedro works, field-centric, heading not known. Expected: the old line, unchanged. */
    @Test
    public void pedroDriveLineIsUnchanged() {
        assertEquals("FIELD-CENTRIC, up = away from you (" + Button.DPAD_RIGHT.label() + " = robot-centric)  heading NOT known yet: hold "
                        + Button.BACK.label(),
                BioBuzzRobot.sticksLine(false, true, false, false, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER));
        assertEquals("robot-centric while the robot aims, shoots or parks (field-centric returns when you let go)",
                BioBuzzRobot.sticksLine(false, true, true, true, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER));
        assertEquals("robot-centric (" + Button.DPAD_RIGHT.label() + " = field-centric)",
                BioBuzzRobot.sticksLine(false, false, false, true, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER));
    }
}
