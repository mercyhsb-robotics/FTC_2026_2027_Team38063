package org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** A drive that never got an IMU (the configuration has no "imu") must not crash: heading 0, no turning, nothing to reset. */
public class MecanumDriveNoImuTest {
    /**
     * Situation: a MecanumDrive whose init never found an IMU.
     * Expected: orientation and heading read 0 and resetHeading does nothing; none of them throws.
     */
    @Test
    public void noImuReadsZeroAndNeverThrows() {
        MecanumDrive drive = new MecanumDrive();
        assertArrayEquals(new double[]{0.0, 0.0, 0.0}, drive.orientationRad(), 0.0);
        assertEquals(0.0, drive.headingRad(), 0.0);
        drive.resetHeading();
    }
}
