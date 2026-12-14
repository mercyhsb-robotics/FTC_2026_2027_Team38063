package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The pose guard in front of Pedro: bad Pinpoint readings never reach the follower. */
public class PoseGuardTest {
    private final PoseGuard guard = new PoseGuard(100.0, 540.0, 2.0, 5.0);

    @Test
    public void normalMotionIsUsed() {
        guard.reset(36.0, -60.0, Math.toRadians(90), 0.0);
        assertTrue(guard.check(37.0, -60.0, Math.toRadians(92), true, 0.02));
        assertTrue(guard.check(38.5, -59.8, Math.toRadians(95), true, 0.04));
        assertEquals("", guard.rejection());
    }

    @Test
    public void aZeroReadIsRefusedEvenRightAfterStart() {
        assertFalse("all-zero read (failed I2C read on firmware 3+, or a restart)", guard.check(0.0, 0.0, 0.0, true, 0.0));
        assertTrue(guard.rejection(), guard.rejection().contains("(0, 0, 0)"));
    }

    @Test
    public void notReadyAndNotANumberAreRefused() {
        guard.reset(10, 10, 1, 0.0);
        assertFalse(guard.check(10, 10, 1, false, 0.02));
        assertFalse(guard.check(Double.NaN, 10, 1, true, 0.04));
        assertFalse(guard.check(10, 10, Double.POSITIVE_INFINITY, true, 0.06));
        assertEquals(3, guard.rejectedInARow());
        assertTrue(guard.check(10, 10, 1, true, 0.08));
        assertEquals(0, guard.rejectedInARow());
    }

    @Test
    public void aJumpFasterThanTheRobotIsRefusedAndTheLastGoodOneStays() {
        guard.reset(36.0, -60.0, Math.toRadians(90), 0.0);
        assertFalse("10 in in 20 ms", guard.check(46.0, -60.0, Math.toRadians(90), true, 0.02));
        assertTrue(guard.rejection(), guard.rejection().contains("jumped"));
        assertFalse("heading 90 to 0 in 20 ms", guard.check(36.0, -60.0, Math.toRadians(1), true, 0.02));
        // The time since the last GOOD reading counts: after 0.2 s, 10 in is possible.
        assertTrue(guard.check(46.0, -60.0, Math.toRadians(90), true, 0.2));
    }

    @Test
    public void aRestartToNearZeroKeepsBeingRefused() {
        guard.reset(36.0, -60.0, Math.toRadians(180), 0.0);
        for (int i = 1; i <= 10; i++) {
            assertFalse("restarted Pinpoint counting from 0 at loop " + i, guard.check(0.01 * i, 0.0, 0.001 * i, true, 0.02 * i));
        }
        assertEquals(10, guard.rejectedInARow());
    }

    @Test
    public void headingWrapIsNotAJump() {
        guard.reset(0.0, 5.0, Math.toRadians(179), 0.0);
        assertTrue(guard.check(0.0, 5.0, Math.toRadians(-179), true, 0.02));
    }
}
