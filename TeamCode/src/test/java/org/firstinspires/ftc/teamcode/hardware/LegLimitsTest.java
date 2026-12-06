package org.firstinspires.ftc.teamcode.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.config.Validator;

import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.junit.After;
import org.junit.Test;

/**
 * The speed limit of one AUTO move on Pedro ({@link LegLimits}): set when the move starts, ramps by the clock on a gentle start,
 * follows the distance left on a gentle stop, stays at the cruise speed in between, and the old value comes back when the move
 * ends, so TELEOP never sees it.
 */
public class LegLimitsTest {
    private static final double INF = Double.POSITIVE_INFINITY;
    private static final double FULL = 48.0;
    private static final long SEC = 1_000_000_000L;
    private final ConfigVar<Double> vel = ConfigVar.of(INF, Validator.positive());

    @After
    public void cleanUp() {
        LegLimits.revertLeftover();
    }

    /** Situation: a gentle start and stop on a long leg. Expected: ramps from the start speed, holds cruise, slows by the distance left; revert puts it back. */
    @Test
    public void aGentleMoveRampsHoldsCruiseAndSlowsDown() {
        LegMotion m = new LegMotion(FULL, 75.0, 25.0, true, true);
        LegLimits l = new LegLimits(vel, m, 2.0, FULL, 100.0);
        l.apply();
        assertTrue(l.applied());
        assertEquals("starts at the speed the robot has", 2.0, vel.get(), 0.1);
        long t0 = System.nanoTime();
        l.update(t0 + SEC / 5, 95.0);
        assertTrue("ramps up", vel.get() > 2.0 && vel.get() < FULL);
        // ramp done, far from the end: the limit stays at cruise (never lifted to Pedro's full power)
        l.update(t0 + 10 * SEC, 60.0);
        assertEquals("cruise after the ramp", FULL, vel.get(), 1e-9);
        // near the end: the gentle stop limit
        l.update(t0 + 11 * SEC, 8.0);
        assertEquals(m.stopCapInS(8.0), vel.get(), 1e-9);
        assertTrue(vel.get() < FULL);
        l.update(t0 + 12 * SEC, 0.0);
        assertEquals("the creep speed at the end point", LegMotion.STOP_FLOOR_IN_S, vel.get(), 1e-9);
        l.revert();
        assertFalse(l.applied());
        assertEquals(INF, vel.get(), 0.0);
        l.update(t0 + 20 * SEC, 0.0);
        assertEquals("after revert nothing changes", INF, vel.get(), 0.0);
    }

    /** Situation: a gentle start on a leg longer than the ramp, no gentle stop. Expected: after the ramp the cruise limit stays on. */
    @Test
    public void aGentleStartKeepsTheCruiseLimitAfterTheRamp() {
        LegMotion m = new LegMotion(FULL, 75.0, 110.0, true, false);
        LegLimits l = new LegLimits(vel, m, 0.0, FULL, 109.0);
        l.apply();
        long t0 = System.nanoTime();
        l.update(t0 + 5 * SEC, 40.0);
        assertEquals(FULL, vel.get(), 1e-9);
        l.update(t0 + 6 * SEC, 1.0);
        assertEquals("no gentle stop: cruise to the end (Pedro's end brake)", FULL, vel.get(), 1e-9);
        l.revert();
    }

    /** Situation: Pedro applies the move again at a corner. Expected: the ramp keeps its time, it does not start again from 0. */
    @Test
    public void aCornerDoesNotRestartTheRamp() throws Exception {
        LegMotion m = new LegMotion(FULL, 75.0, 110.0, true, false);
        LegLimits l = new LegLimits(vel, m, 0.0, FULL, 80.0);
        l.apply();
        Thread.sleep(50);
        l.revert();
        l.apply();
        assertTrue("ramp time kept: " + vel.get(), vel.get() >= 75.0 * 0.04);
        l.revert();
    }

    /** Situation: a full-speed move with nothing gentle. Expected: Pedro's value stays as it was (the move drives as before). */
    @Test
    public void aPlainMoveChangesNothing() {
        LegMotion m = new LegMotion(FULL, 110.0, 110.0, false, false);
        LegLimits l = new LegLimits(vel, m, 0.0, FULL, 50.0);
        l.apply();
        assertEquals(INF, vel.get(), 0.0);
        l.update(System.nanoTime(), 1.0);
        assertEquals(INF, vel.get(), 0.0);
        l.revert();
    }

    /** Situation: a half-speed leg. Expected: the top speed is capped at once (no ramp), never below the 1 in/s floor. */
    @Test
    public void aSlowLegIsCapped() {
        LegMotion m = new LegMotion(24.0, 110.0, 110.0, false, false);
        LegLimits l = new LegLimits(vel, m, 0.0, FULL, 30.0);
        l.apply();
        assertEquals(24.0, vel.get(), 1e-9);
        l.revert();
        LegMotion still = new LegMotion(FULL, 75.0, 110.0, true, false);
        LegLimits s = new LegLimits(vel, still, 0.0, FULL, 30.0);
        s.apply();
        assertTrue(vel.get() >= LegLimits.MIN_CAP_IN_S && vel.get() < 2.0);
        s.revert();
    }

    /** Situation: an OpMode stopped in the middle of a move. Expected: the next drive puts the old value back. */
    @Test
    public void leftoverLimitsAreCleanedUp() {
        LegLimits l = new LegLimits(vel, new LegMotion(24.0, 75.0, 25.0, true, true), 0.0, FULL, 40.0);
        l.apply();
        assertTrue(vel.get() < INF);
        PedroDrive.releaseAutoLimits();
        assertEquals(INF, vel.get(), 0.0);
    }
}
