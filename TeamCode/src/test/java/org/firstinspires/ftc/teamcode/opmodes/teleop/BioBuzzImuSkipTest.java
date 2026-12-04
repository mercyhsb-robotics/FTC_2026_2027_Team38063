package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/** Tests when BioBuzzRobot skips the hub IMU read (a slow I2C read) while auto-aim aims. */
public class BioBuzzImuSkipTest {

    /** Situation: auto-aim aligns or feeds and the IMU is not needed (not HUB_IMU, gyros agree). Expected: skip the read. */
    @Test
    public void alignOrFeedWithAgreeingGyrosSkipsTheRead() {
        assertTrue(BioBuzzRobot.skipImuRead(AutoShootController.State.ALIGN, false));
        assertTrue(BioBuzzRobot.skipImuRead(AutoShootController.State.FEED, false));
    }

    /** Situation: the IMU is needed (HUB_IMU, or the gyros disagreed). Expected: read the IMU every loop, even while aiming. */
    @Test
    public void afterTheGyrosDisagreeTheImuIsAlwaysRead() {
        assertFalse(BioBuzzRobot.skipImuRead(AutoShootController.State.ALIGN, true));
        assertFalse(BioBuzzRobot.skipImuRead(AutoShootController.State.FEED, true));
    }

    /** Situation: any other state (or none yet). Expected: read the IMU. */
    @Test
    public void otherStatesReadTheImu() {
        for (AutoShootController.State st : AutoShootController.State.values()) {
            if (st != AutoShootController.State.ALIGN && st != AutoShootController.State.FEED) {
                assertFalse(st.name(), BioBuzzRobot.skipImuRead(st, false));
                assertFalse(st.name(), BioBuzzRobot.skipImuRead(st, true));
            }
        }
        assertFalse(BioBuzzRobot.skipImuRead(null, false));
    }
}
