package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The INIT gyro zero check: zero once the robot is still, again after a movement, and refuse a gyro that keeps drifting. */
public class GyroStillCheckTest {
    private static final double DT = 0.02;

    private final GyroStillCheck check = new GyroStillCheck(8, 1.0, 0.3, 3);
    private double t;
    private int x;
    private int y;
    private double heading;
    /** What the simulated gyro adds each second while the robot stands still (rad/s). */
    private double biasRadS;
    private int zeros;

    /** Runs the check for {@code sec}; a zero request sets the bias to {@code biasAfterZero}. */
    private void run(double sec, double biasAfterZero) {
        double end = t + sec;
        while (t < end) {
            t += DT;
            heading += biasRadS * DT;
            if (check.update(t, x, y, heading, true)) {
                zeros++;
                biasRadS = biasAfterZero;
            }
            // every state's INIT line fits the Driver Hub (the numbers are in logLine, for the match log)
            assertTrue(check.screenLine(), check.screenLine().length() <= org.firstinspires.ftc.teamcode.logic.text.ScreenText.MAX);
        }
    }

    @Test
    public void aStillRobotIsZeroedOnceAndThenReadsGood() {
        biasRadS = Math.toRadians(20);           // Pedro's INIT zero was taken while a driver squared the robot up
        run(1.1, 0.0);
        assertEquals("one zero after 1 s still", 1, zeros);
        run(2.0, 0.0);
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertEquals(1, zeros);
        assertNull(check.refusal());
        assertEquals("Gyro: OK", check.screenLine());
        assertTrue(check.logLine(), check.logLine().startsWith("Gyro: OK, drift "));
    }

    @Test
    public void noZeroWhileTheRobotIsBeingMoved() {
        for (int i = 0; i < 200; i++) {          // 4 s of handling: the pods move every loop
            t += DT;
            x += 30;
            assertFalse(check.update(t, x, y, heading, true));
        }
        assertEquals(GyroStillCheck.State.WAITING_FOR_STILL, check.state());
        run(1.1, 0.0);
        assertEquals("zeroed once it was still", 1, zeros);
    }

    @Test
    public void aMovementAfterAGoodZeroAsksForANewZeroOnceStillAgain() {
        run(3.0, 0.0);
        assertEquals(1, zeros);
        t += DT;
        y += 100;                                // the robot is squared up again
        check.update(t, x, y, heading, true);
        assertEquals(GyroStillCheck.State.WAITING_FOR_STILL, check.state());
        run(1.1, 0.0);
        assertEquals(2, zeros);
    }

    @Test
    public void driftAfterAZeroIsZeroedAgainAndAGyroThatKeepsDriftingIsRefused() {
        run(1.1, Math.toRadians(2));             // every zero still drifts 2 deg/s (a shaking robot or a bad gyro)
        run(10.0, Math.toRadians(2));
        assertEquals(GyroStillCheck.State.REFUSED, check.state());
        assertEquals("the first zero and two more", 3, zeros);
        assertNotNull(check.refusal());
        assertTrue(check.refusal(), check.refusal().contains("drifts"));
        t += DT;
        x += 50;                                 // moved: a new try
        check.update(t, x, y, heading, true);
        assertNull(check.refusal());
    }

    @Test
    public void readingsWhileNotReadyOrCalibratingAreIgnored() {
        run(1.1, 0.0);
        assertEquals(GyroStillCheck.State.ZEROING, check.state());
        for (int i = 0; i < 10; i++) {           // CALIBRATING: the heading jumps around and the status is not READY
            t += DT;
            assertFalse(check.update(t, x, y, heading + i, false));
        }
        run(2.5, 0.0);
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertEquals(1, zeros);
    }

    @Test
    public void aRestartAsksForANewZero() {
        run(3.0, 0.0);
        assertEquals(1, zeros);
        check.markRestart();
        run(1.2, 0.0);
        assertEquals(2, zeros);
    }

    @Test
    public void aSmallDriftUnderTheLimitIsGood() {
        run(1.1, Math.toRadians(0.1));
        run(2.5, Math.toRadians(0.1));
        assertEquals(GyroStillCheck.State.GOOD, check.state());
        assertEquals(0.1, check.lastDriftDegS(), 0.02);
    }
}
