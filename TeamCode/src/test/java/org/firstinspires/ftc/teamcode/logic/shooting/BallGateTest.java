package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/** Tests the gate arm timing ({@link BallGate}) and the servo positions in {@code BioBuzzConstants.Gate}. */
public class BallGateTest {
    /** Shooting asked, flywheel not yet at speed. Expected: the gate stays closed and the feeder may not run. */
    @Test
    public void staysClosedUntilTheFlywheelIsAtSpeed() {
        BallGate g = new BallGate(0.25);
        g.update(0.0, true, false);
        g.update(1.0, true, false);
        assertFalse(g.commandedOpen());
        assertFalse(g.fullyOpen());
    }

    /** At speed at t = 1.0 s, open time 0.25 s. Expected: open command at once, fully open only from 1.25 s. */
    @Test
    public void theFeederWaitsForTheOpeningTime() {
        BallGate g = new BallGate(0.25);
        g.update(1.0, true, true);
        assertTrue(g.commandedOpen());
        assertFalse(g.fullyOpen());
        g.update(1.2, true, true);
        assertFalse(g.fullyOpen());
        g.update(1.25, true, true);
        assertTrue(g.fullyOpen());
    }

    /** Open, then the speed dips after a ball (not at speed). Expected: it stays open (closing on the next ball would jam). */
    @Test
    public void aSpeedDipDoesNotCloseIt() {
        BallGate g = new BallGate(0.25);
        g.update(0.0, true, true);
        g.update(0.5, true, false);
        assertTrue(g.commandedOpen());
        assertTrue(g.fullyOpen());
    }

    /** Shooting ends, then starts again. Expected: closed at once; the next opening waits the full time again. */
    @Test
    public void endingClosesItAndTheNextOpeningWaitsAgain() {
        BallGate g = new BallGate(0.25);
        g.update(0.0, true, true);
        g.update(0.5, false, true);
        assertFalse(g.commandedOpen());
        g.update(1.0, true, true);
        assertFalse(g.fullyOpen());
        g.update(1.3, true, true);
        assertTrue(g.fullyOpen());
    }

    private static final double LOOP = 0.02;     // s per loop in these tests

    private static BallGate stillGate() {
        return new BallGate(0.25, 3.0, 15.0, 0.1);
    }

    /** Runs loops from {@code from} to {@code to} (s) with the same motion; returns the last time. */
    private static double run(BallGate g, double from, double to, boolean ready, double speed, double turn, boolean drive) {
        double t = from;
        while (t <= to + 1e-9) {
            g.update(t, true, ready, speed, turn, drive);
            t += LOOP;
        }
        return t - LOOP;
    }

    /** The robot drives (10 in/s) until 1.0 s, then stands still; the flywheel is never at speed. */
    @Test
    public void opensEarlyOnlyOnceTheRobotStoodStill() {
        BallGate g = stillGate();
        run(g, 0.0, 0.98, false, 10.0, 0.0, false);
        assertFalse(g.commandedOpen());
        run(g, 1.0, 1.08, false, 0.0, 0.0, false);
        assertFalse("still for 0.08 s only", g.commandedOpen());
        g.update(1.1, true, false, 0.0, 0.0, false);
        assertTrue("still for 0.1 s: opens before the flywheel is at speed", g.commandedOpen());
        run(g, 1.12, 1.34, false, 0.0, 0.0, false);
        assertFalse("0.24 s after the open command", g.fullyOpen());
        g.update(1.355, true, false, 0.0, 0.0, false);
        assertTrue(g.fullyOpen());
    }

    /** Open after standing still, then the robot moves (5 in/s, or a drive command, or a 20 deg/s turn) before any POLLEN was fed. */
    @Test
    public void movingBeforeTheFirstPollenClosesItAndTheOpeningStartsOver() {
        double[][] moves = {{5.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 20.0, 0.0}};
        for (double[] m : moves) {
            BallGate g = stillGate();
            run(g, 0.0, 0.5, false, 0.0, 0.0, false);
            assertTrue(g.fullyOpen());
            g.update(0.52, true, true, m[0], m[1], m[2] > 0);
            assertFalse("moved before the first POLLEN: closed", g.commandedOpen());
            assertFalse(g.fullyOpen());
            run(g, 0.54, 0.62, true, 0.0, 0.0, false);
            assertFalse("still again for 0.08 s only", g.commandedOpen());
            g.update(0.645, true, true, 0.0, 0.0, false);
            assertTrue(g.commandedOpen());
            run(g, 0.66, 0.88, true, 0.0, 0.0, false);
            assertFalse("the opening time starts over", g.fullyOpen());
            g.update(0.905, true, true, 0.0, 0.0, false);
            assertTrue(g.fullyOpen());
        }
    }

    /** Speed 0 and turn 0, but the drive is told to move, for 2 s. Expected: it never opens. */
    @Test
    public void aDriveCommandCountsAsMoving() {
        BallGate g = stillGate();
        run(g, 0.0, 2.0, true, 0.0, 0.0, true);
        assertFalse(g.commandedOpen());
    }

    /** FeederRan() while still closed, then the robot moves. */
    @Test
    public void onceFedItStaysOpenThroughMovesAndSpeedDips() {
        BallGate g = stillGate();
        g.update(0.0, true, true, 0.0, 0.0, false);
        g.feederRan();
        run(g, 0.02, 0.2, true, 10.0, 0.0, false);
        assertFalse("feederRan() on a closed gate means nothing", g.commandedOpen());
        run(g, 0.22, 0.7, true, 0.0, 0.0, false);
        assertTrue(g.fullyOpen());
        g.feederRan();
        run(g, 0.72, 1.2, false, 10.0, 30.0, true);
        assertTrue("fed: moves and speed dips do not close it", g.fullyOpen());
    }

    /** Fed and open, then shooting ends (or close()). Expected: closed; the next shot waits the still and opening time again. */
    @Test
    public void endingTheShotResetsEverything() {
        for (int way = 0; way < 2; way++) {
            BallGate g = stillGate();
            run(g, 0.0, 0.5, true, 0.0, 0.0, false);
            g.feederRan();
            if (way == 0) {
                g.update(0.52, false, true, 0.0, 0.0, false);
            } else {
                g.close();
            }
            assertFalse(g.commandedOpen());
            run(g, 0.54, 0.62, true, 0.0, 0.0, false);
            assertFalse("still clock started over: 0.08 s only", g.commandedOpen());
            g.update(0.645, true, true, 0.0, 0.0, false);
            assertTrue(g.commandedOpen());
            assertFalse(g.fullyOpen());
            g.update(0.66, true, true, 10.0, 0.0, false);
            assertFalse("not fed any more: a move closes it again", g.commandedOpen());
        }
    }

    /** Still for a long time, close() (the auto-shoot left ALIGN), then a single still reading at once. */
    @Test
    public void closeRestartsTheStillClock() {
        BallGate g = stillGate();
        run(g, 0.0, 2.0, false, 0.0, 0.0, false);
        g.close();
        g.update(2.02, true, false, 0.0, 0.0, false);
        assertFalse(g.commandedOpen());
        run(g, 2.04, 2.1, false, 0.0, 0.0, false);
        assertFalse(g.commandedOpen());
        g.update(2.125, true, false, 0.0, 0.0, false);
        assertTrue(g.commandedOpen());
    }

    /** Still, then no update for 2 s (nobody watched the robot), then still readings again. */
    @Test
    public void aGapWithoutUpdatesRestartsTheStillClock() {
        BallGate g = stillGate();
        run(g, 0.0, 0.06, false, 0.0, 0.0, false);
        g.update(2.0, true, false, 0.0, 0.0, false);
        assertFalse(g.commandedOpen());
        run(g, 2.02, 2.08, false, 0.0, 0.0, false);
        assertFalse(g.commandedOpen());
        g.update(2.105, true, false, 0.0, 0.0, false);
        assertTrue(g.commandedOpen());
    }

    /** Speed NaN, or turn NaN, alone (no working odometry). */
    @Test
    public void anUnknownSpeedOrTurnUsesTheOldAtSpeedRule() {
        double[][] motions = {{Double.NaN, 0.0}, {0.0, Double.NaN}};
        for (double[] m : motions) {
            BallGate g = stillGate();
            run(g, 0.0, 1.0, false, m[0], m[1], false);
            assertFalse("not at speed: closed, however still it seems", g.commandedOpen());
            g.update(1.02, true, true, m[0], m[1], true);
            assertTrue("at speed: opens", g.commandedOpen());
            run(g, 1.04, 1.3, false, m[0], m[1], true);
            assertTrue(g.fullyOpen());
        }
    }

    /** Exactly at the limits counts as still; negative speed and turn use their size; the Kinetic edges of STILL_*. */
    @Test
    public void theEdgesOfTheStillRule() {
        BallGate g = stillGate();
        run(g, 0.0, 0.1, false, 3.0, 15.0, false);
        assertTrue("exactly at the limits counts as still", g.commandedOpen());
        g = stillGate();
        run(g, 0.0, 0.5, false, -3.5, 0.0, false);
        assertFalse("-3.5 in/s is 3.5 in/s: moving", g.commandedOpen());
        g = stillGate();
        run(g, 0.0, 0.5, false, 0.0, -16.0, false);
        assertFalse("-16 deg/s is 16 deg/s: turning", g.commandedOpen());

        g = new BallGate(0.25, 3.0, 15.0, 0.05);
        run(g, 0.0, 0.04, false, 0.0, 0.0, false);
        assertFalse(g.commandedOpen());
        g.update(0.06, true, false, 0.0, 0.0, false);
        assertTrue("STILL_SEC 0.05 s", g.commandedOpen());

        g = new BallGate(0.25, 3.0, 15.0, 1.0);
        run(g, 0.0, 0.98, false, 0.0, 0.0, false);
        assertFalse(g.commandedOpen());
        g.update(1.0, true, false, 0.0, 0.0, false);
        assertTrue("STILL_SEC 1.0 s", g.commandedOpen());

        g = new BallGate(0.25, 0.01, 0.01, 0.1);
        run(g, 0.0, 0.5, false, 0.02, 0.0, false);
        assertFalse("0.02 in/s is above a 0.01 in/s limit", g.commandedOpen());
        run(g, 0.52, 0.7, false, 0.01, 0.01, false);
        assertTrue(g.commandedOpen());
    }

    /** The live settings (no numbers given) with Gate.STILL_* set above the feeder's limits (AutoShoot.SHOT_MAX_*). */
    @Test
    public void theLiveStillLimitsAreNeverLooserThanTheFeeders() {
        double speed = BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC;
        double turn = BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC;
        try {
            BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC = 100.0;
            BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC = 100.0;
            BallGate g = new BallGate();
            run(g, 0.0, 1.0, false, 4.0, 0.0, false);
            assertFalse(g.commandedOpen());
            run(g, 1.02, 2.0, false, 0.0, 20.0, false);
            assertFalse(g.commandedOpen());
        } finally {
            BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC = speed;
            BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC = turn;
        }
    }

    /** The shipped angles (closed 20 deg up from left = 70 deg from middle; open 60 deg up from left = 30 deg from middle). */
    @Test
    public void theShippedAnglesGiveTheRightServoPositions() {
        double sign = BioBuzzConstants.Gate.LEFT_IS_LOWER_POSITION ? -1.0 : 1.0;
        assertEquals(0.5 + sign * 70.0 / 300.0, BioBuzzConstants.Gate.closedPosition(), 1e-9);
        assertEquals(0.5 + sign * 30.0 / 300.0, BioBuzzConstants.Gate.openPosition(), 1e-9);
        assertEquals(40.0, Math.abs(BioBuzzConstants.Gate.openPosition() - BioBuzzConstants.Gate.closedPosition()) * 300.0, 1e-9);
    }
}
