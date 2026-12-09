package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * The gate arm between the feeder and the flywheel (no FTC SDK, so it is unit-tested). Closed until a shot is ready (the flywheel
 * at speed); then it opens and the feeder may run only once the arm has had {@code openSec} (s) to swing fully open. It stays open
 * for the rest of that shooting (the speed dips after each ball must not close it on the next ball) and closes when shooting ends.
 */
public final class BallGate {
    // Time (s) the arm needs to swing fully open.
    private final double openSec;
    // True while the arm is told to be open.
    private boolean open;
    // When the open command was sent (s).
    private double openedAt = Double.NaN;
    // The time of the last update (s), for fullyOpen().
    private double lastNow = Double.NaN;

    /** A gate with the robot's timing ({@code Gate.OPEN_SEC}), read again each loop so Kinetic can change it. */
    public BallGate() {
        this(Double.NaN);
    }

    /** A gate that needs {@code openSec} (s) to open (NaN = use {@code Gate.OPEN_SEC} live). */
    public BallGate(double openSec) {
        this.openSec = openSec;
    }

    /**
     * Call once per loop. {@code shooting} = a shot is wanted now (button held, FEED state); false closes the gate.
     * {@code ready} = the flywheel is up to speed: the closed gate opens on the first ready loop. Time {@code nowSec} in s.
     */
    public void update(double nowSec, boolean shooting, boolean ready) {
        lastNow = nowSec;
        if (!shooting) {
            close();
            return;
        }
        if (!open && ready) {
            open = true;
            openedAt = nowSec;
        }
    }

    /** Closes the gate now (shooting is over). */
    public void close() {
        open = false;
        openedAt = Double.NaN;
    }

    /** True while the arm is told to be open (the servo goes to the open position). */
    public boolean commandedOpen() {
        return open;
    }

    /** True once the arm has had its opening time: only then may the feeder push a POLLEN. */
    public boolean fullyOpen() {
        return open && lastNow - openedAt >= openSeconds();
    }

    /** The opening time used now (s). */
    public double openSeconds() {
        return Double.isNaN(openSec) ? Math.max(0.0, BioBuzzConstants.Gate.OPEN_SEC) : openSec;
    }
}
