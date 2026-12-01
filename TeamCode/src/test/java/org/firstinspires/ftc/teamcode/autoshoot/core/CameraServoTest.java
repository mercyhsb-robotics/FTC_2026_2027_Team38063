package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link CameraServo}: the camera-first aim, move and turn. Signs (Pedro): forward +, strafe + = left, turn + = counter-clockwise.
 * The shooter is the robot's BACK, so an aim point straight behind the robot is at bearing 180 degrees.
 */
public class CameraServoTest {
    private final CameraServo.Config cfg = CameraServo.Config.fromConstants();

    /** Runs the servo for {@code seconds} at 50 Hz with fixed measurements and returns the last command. */
    private CameraServo.Command run(CameraServo servo, double seconds, double aimErrDeg, double rangeIn, double wantedIn) {
        CameraServo.Command c = null;
        for (int i = 0; i < Math.round(seconds * 50); i++) {
            c = servo.update(0.02, Math.toRadians(aimErrDeg), rangeIn, wantedIn);
        }
        return c;
    }

    /** Situation: aimed and in place (inside both dead zones). Expected: no power at all. */
    @Test
    public void insideTheDeadZonesItStaysStopped() {
        CameraServo.Command c = run(new CameraServo(cfg), 1.0, 0.3, 39.0, 39.0);
        assertEquals(0.0, c.forward, 1e-9);
        assertEquals(0.0, c.strafe, 1e-9);
        assertEquals(0.0, c.turn, 1e-9);
        assertTrue(c.aimed && c.ranged);
    }

    /** Situation: the aim point is straight behind and 10 in too far. Expected: drive BACKWARD (toward it), no strafe, no turn. */
    @Test
    public void tooFarAndAimedDrivesBackTowardTheAimPoint() {
        CameraServo.Command c = run(new CameraServo(cfg), 1.0, 0.0, 49.0, 39.0);
        assertTrue("forward " + c.forward, c.forward < -cfg.moveMin * 0.99);
        assertEquals(0.0, c.strafe, 1e-6);
        assertEquals(0.0, c.turn, 1e-9);
    }

    /** Situation: 10 in too near. Expected: drive FORWARD (away from the aim point behind the robot). */
    @Test
    public void tooNearDrivesForwardAwayFromTheAimPoint() {
        CameraServo.Command c = run(new CameraServo(cfg), 1.0, 0.0, 29.0, 39.0);
        assertTrue("forward " + c.forward, c.forward > cfg.moveMin * 0.99);
    }

    /** Situation: the camera says to turn 10 degrees counter-clockwise. Expected: positive turn power, within the limits. */
    @Test
    public void anAimErrorTurnsTheRobotTheRightWay() {
        CameraServo.Command c = run(new CameraServo(cfg), 1.0, 10.0, 39.0, 39.0);
        assertTrue("turn " + c.turn, c.turn >= cfg.turnMin * 0.99 && c.turn <= cfg.turnMax + 1e-9);
        CameraServo.Command d = run(new CameraServo(cfg), 1.0, -10.0, 39.0, 39.0);
        assertTrue("turn " + d.turn, d.turn <= -cfg.turnMin * 0.99);
    }

    /** Situation: a big error from a standstill. Expected: the first loop cannot step the power; it ramps at the slew limit. */
    @Test
    public void thePowerRampsInsteadOfStepping() {
        CameraServo servo = new CameraServo(cfg);
        CameraServo.Command first = servo.update(0.02, Math.toRadians(30.0), 70.0, 39.0);
        assertTrue("turn step " + first.turn, Math.abs(first.turn) <= cfg.turnSlewPerSec * 0.02 + 1e-9);
        assertTrue("move step " + Math.hypot(first.forward, first.strafe), Math.hypot(first.forward, first.strafe) <= cfg.moveSlewPerSec * 0.02 + 1e-9);
    }

    /** Situation: stopped inside the dead zone, the error grows to just under the exit ratio. Expected: it stays stopped (no twitching at the edge). */
    @Test
    public void itStaysStoppedUntilTheErrorGrowsPastTheExitRatio() {
        CameraServo servo = new CameraServo(cfg);
        run(servo, 0.5, 0.0, 39.0, 39.0);
        CameraServo.Command c = run(servo, 0.5, 0.0, 39.0 + cfg.rangeDeadbandIn * cfg.exitRatio * 0.9, 39.0);
        assertEquals(0.0, c.forward, 1e-9);
        CameraServo.Command d = run(servo, 1.0, 0.0, 39.0 + cfg.rangeDeadbandIn * cfg.exitRatio * 1.2, 39.0);
        assertTrue(Math.abs(d.forward) > 0.0);
    }
}
