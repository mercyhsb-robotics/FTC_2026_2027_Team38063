package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Pinpoint heading against the hub IMU: trips on a drifting Pinpoint, turns itself off on a bad hub IMU. */
public class HeadingCrossCheckTest {
    private final HeadingCrossCheck check = new HeadingCrossCheck(10.0, 3, 45.0);

    @Test
    public void bothGyrosAgreeThroughTurnsAndTheWrap() {
        double imuZero = 1.234;                  // the hub IMU has its own zero
        for (int i = 0; i <= 200; i++) {
            double turn = Math.toRadians(2.0 * i);   // 400 deg of turning, through +-180
            double noise = Math.toRadians(0.5 * Math.sin(i));
            assertFalse("loop " + i, check.update(turn, imuZero + turn + noise));
        }
        assertEquals("", check.note());
    }

    @Test
    public void aPinpointThatHoldsStillWhileTheRobotTurnsTrips() {
        // A gyro zero taken while the robot moved: the Pinpoint heading stays where Pedro holds it, the real robot turns 15 deg/s.
        double pinpoint = Math.toRadians(90);
        boolean tripped = false;
        int loop = 0;
        for (; loop < 100 && !tripped; loop++) {
            tripped = check.update(pinpoint, Math.toRadians(-0.3 * loop));
        }
        assertTrue("tripped", tripped);
        assertTrue("about 10 deg, after " + loop + " loops", loop >= 34 && loop <= 40);
    }

    @Test
    public void aHubImuResetTurnsTheCheckOffInsteadOfTripping() {
        check.update(Math.toRadians(90), Math.toRadians(70));
        check.update(Math.toRadians(91), Math.toRadians(71));
        assertFalse(check.update(Math.toRadians(92), 0.0));   // the BHI260AP reset after static: yaw back to 0
        assertFalse(check.note().isEmpty());
        for (int i = 0; i < 50; i++) {
            assertFalse(check.update(Math.toRadians(92 + i), 0.0));
        }
    }

    @Test
    public void aHubImuResetNearZeroTurnsTheCheckOffToo() {
        check.update(Math.toRadians(90), Math.toRadians(20));
        assertFalse(check.update(Math.toRadians(90), 0.0));     // 20 deg back to exactly 0: under the jump limit, still a reset
        assertFalse(check.note().isEmpty());
    }

    @Test
    public void aFrozenHubImuTurnsTheCheckOffInsteadOfTripping() {
        check.update(0.0, 0.5);
        for (int i = 1; i < 30; i++) {
            assertFalse("loop " + i, check.update(Math.toRadians(6.0 * i), 0.5));   // the robot turns 300 deg/s, the IMU is stuck
        }
        assertFalse(check.note().isEmpty());
    }

    @Test
    public void missingHubImuReadsAreSkipped() {
        check.update(0.0, 0.0);
        for (int i = 1; i < 50; i++) {
            assertFalse(check.update(Math.toRadians(i), i % 2 == 0 ? Double.NaN : Math.toRadians(i)));
        }
        assertEquals("", check.note());
    }
}
