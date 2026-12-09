package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/** Tests the gate arm timing ({@link BallGate}) and the servo positions in {@code BioBuzzConstants.Gate}. */
public class BallGateTest {
    /** Situation: shooting asked, flywheel not yet at speed. Expected: the gate stays closed and the feeder may not run. */
    @Test
    public void staysClosedUntilTheFlywheelIsAtSpeed() {
        BallGate g = new BallGate(0.25);
        g.update(0.0, true, false);
        g.update(1.0, true, false);
        assertFalse(g.commandedOpen());
        assertFalse(g.fullyOpen());
    }

    /** Situation: at speed at t = 1.0 s, open time 0.25 s. Expected: open command at once, fully open only from 1.25 s. */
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

    /** Situation: open, then the speed dips after a ball (not at speed). Expected: it stays open (closing on the next ball would jam). */
    @Test
    public void aSpeedDipDoesNotCloseIt() {
        BallGate g = new BallGate(0.25);
        g.update(0.0, true, true);
        g.update(0.5, true, false);
        assertTrue(g.commandedOpen());
        assertTrue(g.fullyOpen());
    }

    /** Situation: shooting ends, then starts again. Expected: closed at once; the next opening waits the full time again. */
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

    /**
     * Situation: the shipped angles (closed 20 deg up from left = 70 deg from middle; open 60 deg up from left = 30 deg from middle).
     * Expected: on the 300 deg servo, closed = 0.5 -/+ 70/300 and open = 0.5 -/+ 0.1 (both on the left side), a 40 deg swing.
     */
    @Test
    public void theShippedAnglesGiveTheRightServoPositions() {
        double sign = BioBuzzConstants.Gate.LEFT_IS_LOWER_POSITION ? -1.0 : 1.0;
        assertEquals(0.5 + sign * 70.0 / 300.0, BioBuzzConstants.Gate.closedPosition(), 1e-9);
        assertEquals(0.5 + sign * 30.0 / 300.0, BioBuzzConstants.Gate.openPosition(), 1e-9);
        assertEquals(40.0, Math.abs(BioBuzzConstants.Gate.openPosition() - BioBuzzConstants.Gate.closedPosition()) * 300.0, 1e-9);
    }
}
