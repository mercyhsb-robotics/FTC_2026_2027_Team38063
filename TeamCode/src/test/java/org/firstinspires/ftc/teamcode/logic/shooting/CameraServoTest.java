package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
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
        double moveStep = Math.hypot(first.forward, first.strafe);
        assertTrue("move step " + moveStep, moveStep <= cfg.moveSlewPerSec * 0.02 + 1e-9);
    }

    /** Situation: stopped inside the dead zone, the error grows to just under the exit ratio. Expected: it stays stopped (no twitching). */
    @Test
    public void itStaysStoppedUntilTheErrorGrowsPastTheExitRatio() {
        CameraServo servo = new CameraServo(cfg);
        run(servo, 0.5, 0.0, 39.0, 39.0);
        CameraServo.Command c = run(servo, 0.5, 0.0, 39.0 + cfg.rangeDeadbandIn * cfg.exitRatio * 0.9, 39.0);
        assertEquals(0.0, c.forward, 1e-9);
        CameraServo.Command d = run(servo, 1.0, 0.0, 39.0 + cfg.rangeDeadbandIn * cfg.exitRatio * 1.2, 39.0);
        assertTrue(Math.abs(d.forward) > 0.0);
    }
    /**
     * Situation: turning toward the aim point at 10 deg/s, 2 deg still to go.
     * Expected: the turn stops now (aimed), because the robot still turns after the power is cut (it coasts into the dead zone).
     * Not turning at that error, it keeps turning.
     */
    @Test
    public void aTurnThatWouldCoastIntoTheDeadZoneStopsEarly() {
        CameraServo moving = new CameraServo(cfg);
        run(moving, 1.0, 10.0, 39.0, 39.0);
        CameraServo.Command c = moving.update(0.02, Math.toRadians(2.0), 39.0, 39.0, Math.toRadians(10.0));
        assertTrue("aimed: it coasts the last degrees", c.aimed);
        CameraServo still = new CameraServo(cfg);
        run(still, 1.0, 10.0, 39.0, 39.0);
        CameraServo.Command d = still.update(0.02, Math.toRadians(2.0), 39.0, 39.0, 0.0);
        assertFalse("not turning: it still has to turn", d.aimed);
        assertTrue("turn " + d.turn, d.turn > 0.0);
    }

    /**
     * Situation: turning toward the aim point at 10 deg/s, 2.5 deg still to go, with no coast time and with TURN_COAST_SEC 0.15 s.
     * Expected: with no coast time it keeps pushing; with 0.15 s it stops now (a robot with more lag is cut earlier).
     */
    @Test
    public void aLongerCoastTimeStopsTheTurnEarlier() {
        CameraServo.Config none = CameraServo.Config.fromConstants();
        none.turnCoastSec = 0.0;
        CameraServo a = new CameraServo(none);
        run(a, 1.0, 10.0, 39.0, 39.0);
        assertFalse("no coast time: still turning", a.update(0.02, Math.toRadians(2.5), 39.0, 39.0, Math.toRadians(10.0)).aimed);
        CameraServo.Config laggy = CameraServo.Config.fromConstants();
        laggy.turnCoastSec = 0.15;
        CameraServo b = new CameraServo(laggy);
        run(b, 1.0, 10.0, 39.0, 39.0);
        assertTrue("0.15 s coast: stops now", b.update(0.02, Math.toRadians(2.5), 39.0, 39.0, Math.toRadians(10.0)).aimed);
    }

    /**
     * Situation: stopped inside the dead zone; the error reads just past the exit band, but the robot is still turning toward the aim
     * point (coasting in). Expected: it stays stopped. With no turn rate, the same error starts the turn again.
     */
    @Test
    public void whileCoastingInItDoesNotStartTurningAgain() {
        double past = cfg.aimDeadbandDeg * cfg.exitRatio + 0.2;
        CameraServo coasting = new CameraServo(cfg);
        run(coasting, 0.5, 0.3, 39.0, 39.0);
        CameraServo.Command c = coasting.update(0.02, Math.toRadians(past), 39.0, 39.0, Math.toRadians(20.0));
        assertTrue(c.aimed);
        assertEquals(0.0, c.turn, 1e-9);
        CameraServo stopped = new CameraServo(cfg);
        run(stopped, 0.5, 0.3, 39.0, 39.0);
        CameraServo.Command d = stopped.update(0.02, Math.toRadians(past), 39.0, 39.0, 0.0);
        assertFalse(d.aimed);
        assertTrue("turn " + d.turn, d.turn > 0.0);
    }

    /**
     * Situation: 3 deg to go, but turning so fast that the coast alone carries it past the aim point and out of the dead zone.
     * Expected: no more power that way (the turn power falls at the slew limit), and not aimed yet.
     */
    @Test
    public void aCoastPastTheAimPointCutsThePower() {
        CameraServo servo = new CameraServo(cfg);
        CameraServo.Command before = run(servo, 1.0, 10.0, 39.0, 39.0);
        CameraServo.Command c = servo.update(0.02, Math.toRadians(3.0), 39.0, 39.0, Math.toRadians(300.0));
        assertFalse(c.aimed);
        assertEquals(before.turn - cfg.turnSlewPerSec * 0.02, c.turn, 1e-9);
    }
}
