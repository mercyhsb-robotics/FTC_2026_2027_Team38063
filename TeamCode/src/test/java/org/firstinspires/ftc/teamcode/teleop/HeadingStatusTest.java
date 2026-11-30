package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.autoshoot.core.Button;

/** Tests the "heading not zeroed" warning: it shows only for field-centric drive with a working IMU and no zero yet. */
public class HeadingStatusTest {

    /** Situation: start of the run (field-centric, IMU fine, not zeroed). Expected: the warning shows and names the button and hold time. */
    @Test
    public void warnsAtStartUntilZeroed() {
        assertTrue(HeadingStatus.needsWarning(true, true, false));
        String line = HeadingStatus.warning(true, true, false, Button.BACK, 0.5);
        assertNotNull(line);
        assertEquals("HEADING NOT ZEROED: face the robot away from you and hold View (Back) for 0.5 s", line);
    }

    /** Situation: the button zeroed the heading. Expected: no warning. */
    @Test
    public void clearsOnceZeroed() {
        assertFalse(HeadingStatus.needsWarning(true, true, true));
        assertNull(HeadingStatus.warning(true, true, true, Button.BACK, 0.5));
    }

    /** Situation: the driver switched to robot-centric before zeroing. Expected: no warning (the heading is not used). */
    @Test
    public void clearsInRobotCentric() {
        assertFalse(HeadingStatus.needsWarning(true, false, false));
        assertNull(HeadingStatus.warning(true, false, false, Button.BACK, 0.5));
    }

    /** Situation: back to field-centric with no zero yet. Expected: the warning comes back. */
    @Test
    public void returnsWhenSwitchingBackToFieldCentric() {
        assertTrue(HeadingStatus.needsWarning(true, true, false));
    }

    /** Situation: IMU failed. Expected: no zero warning (the IMU FAILED line tells the story and drive is robot-centric). */
    @Test
    public void noWarningWithoutImu() {
        assertFalse(HeadingStatus.needsWarning(false, true, false));
        assertFalse(HeadingStatus.needsWarning(false, false, false));
        assertNull(HeadingStatus.warning(false, true, false, Button.BACK, 0.5));
    }

    /** Situation: all eight input combinations. Expected: the warning shows in exactly one of them. */
    @Test
    public void showsInExactlyOneCombination() {
        int shown = 0;
        for (int bits = 0; bits < 8; bits++) {
            if (HeadingStatus.needsWarning((bits & 1) != 0, (bits & 2) != 0, (bits & 4) != 0)) {
                shown++;
                assertEquals(3, bits);
            }
        }
        assertEquals(1, shown);
    }
}
