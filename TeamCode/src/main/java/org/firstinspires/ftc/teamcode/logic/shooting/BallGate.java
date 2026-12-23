package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Gate;

/**
 * The gate arm between the feeder and the flywheel. It opens once the robot has stood still for a moment, or, with no speed reading,
 * once the flywheel is at speed. Moving before the first POLLEN closes it again; once a POLLEN was fed it stays open until shooting ends.
 */
public final class BallGate {
    /** A longer gap between two updates (s) restarts the still clock (above the slow-loop limit, 0.2 s). */
    private static final double MAX_GAP_SEC = 0.25;
    // Set by tests and Robot Check; NaN = the live Gate setting.
    private final double openSec;
    private final double stillSpeedInPerSec;
    private final double stillTurnDegPerSec;
    private final double stillSec;
    private boolean open;
    private double openedAt = Double.NaN;
    private double lastNow = Double.NaN;
    // The feeder ran in this shooting.
    private boolean fed;
    // Since when the robot is still (s); NaN = moving or unknown.
    private double stillSince = Double.NaN;

    /** A gate with the live settings ({@code BioBuzzConstants.Gate}). */
    public BallGate() {
        this(Double.NaN);
    }

    /** A gate that needs {@code openSec} (s) to swing open. */
    public BallGate(double openSec) {
        this(openSec, Double.NaN, Double.NaN, Double.NaN);
    }

    /** For tests: opening time (s), still limits (in/s, deg/s) and still time (s). */
    public BallGate(double openSec, double stillSpeedInPerSec, double stillTurnDegPerSec, double stillSec) {
        this.openSec = openSec;
        this.stillSpeedInPerSec = stillSpeedInPerSec;
        this.stillTurnDegPerSec = stillTurnDegPerSec;
        this.stillSec = stillSec;
    }

    /** Call once per loop when the robot's speed is not known: opens once {@code ready} (flywheel at speed). */
    public void update(double nowSec, boolean shooting, boolean ready) {
        update(nowSec, shooting, ready, Double.NaN, Double.NaN, false);
    }

    /**
     * Call once per loop. {@code shooting} = a shot is wanted now; false closes the gate. {@code ready} = flywheel at speed, used only
     * if a speed is NaN (unknown). {@code driveCommanded} counts as moving.
     */
    public void update(double nowSec, boolean shooting, boolean ready, double speedInPerSec, double turnDegPerSec,
                       boolean driveCommanded) {
        if (!Double.isNaN(lastNow) && nowSec - lastNow > MAX_GAP_SEC) {
            stillSince = Double.NaN;
        }
        lastNow = nowSec;
        boolean known = !Double.isNaN(speedInPerSec) && !Double.isNaN(turnDegPerSec);
        boolean still = known && !driveCommanded && Math.abs(speedInPerSec) <= stillSpeedLimit()
                && Math.abs(turnDegPerSec) <= stillTurnLimit();
        if (!still) {
            stillSince = Double.NaN;
        } else if (Double.isNaN(stillSince)) {
            stillSince = nowSec;
        }
        if (!shooting) {
            close();
            return;
        }
        if (fed) {
            return;
        }
        if (open && known && !still) {
            open = false;
            openedAt = Double.NaN;
        } else if (!open && (known ? still && nowSec - stillSince >= stillSeconds() : ready)) {
            open = true;
            openedAt = nowSec;
        }
    }

    /** Tell the gate the feeder ran this loop. */
    public void feederRan() {
        fed |= open;
    }

    /** Closes the gate now; the next shot waits the full still time again. */
    public void close() {
        open = false;
        openedAt = Double.NaN;
        fed = false;
        stillSince = Double.NaN;
    }

    /** True while the arm is told to be open. */
    public boolean commandedOpen() {
        return open;
    }

    /** True once the arm has had its opening time: only then may the feeder push a POLLEN. */
    public boolean fullyOpen() {
        return open && lastNow - openedAt >= (Double.isNaN(openSec) ? Math.max(0.0, Gate.OPEN_SEC) : openSec);
    }

    private double stillSeconds() {
        return Double.isNaN(stillSec) ? Math.max(0.0, Gate.STILL_SEC) : stillSec;
    }

    // The live limits are never looser than the feeder's own (SHOT_MAX_*).
    private double stillSpeedLimit() {
        return Double.isNaN(stillSpeedInPerSec) ? Math.min(Gate.STILL_SPEED_IN_PER_SEC, AutoShoot.SHOT_MAX_SPEED_IN_S) : stillSpeedInPerSec;
    }

    private double stillTurnLimit() {
        return Double.isNaN(stillTurnDegPerSec) ? Math.min(Gate.STILL_TURN_DEG_PER_SEC, AutoShoot.SHOT_MAX_OMEGA_DEG_S) : stillTurnDegPerSec;
    }
}
