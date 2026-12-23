package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;

/** The "heading not zeroed" warning shows only for field-centric drive with a working IMU and no zero yet. */
public class HeadingStatusTest {
    @Test
    public void showsInExactlyOneCombination() {
        boolean[] tf = {false, true};
        for (boolean imuOk : tf) {
            for (boolean fieldCentric : tf) {
                for (boolean zeroed : tf) {
                    assertEquals(imuOk && fieldCentric && !zeroed ? "HEADING NOT ZEROED: face away, hold View for 0.5 s" : null,
                            HeadingStatus.warning(imuOk, fieldCentric, zeroed, Button.BACK, 0.5));
                }
            }
        }
    }
}
