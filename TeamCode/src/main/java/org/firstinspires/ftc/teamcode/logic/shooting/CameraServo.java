package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Aims, moves and turns the robot from what the Limelight measures (bearing and range to the aim point); no field pose.
 * Output: robot-centric power (Pedro signs): forward +, strafe + = left, turn + = counter-clockwise.
 */
public final class CameraServo {

    /** Powers are 0-1; defaults come from {@link BioBuzzConstants.CameraServo}. */
    public static final class Config {
        /** Drive power per inch of range error, and its limits while moving. */
        public double moveKp, moveMin, moveMax;
        /** Turn power per degree of aim error, and its limits while turning. */
        public double turnKp, turnMin, turnMax;
        /** Errors below these count as zero (deg, in). */
        public double aimDeadbandDeg, rangeDeadbandIn;
        /** Once stopped, move again only when the error grows past the dead zone times this. */
        public double exitRatio;
        /** Largest change of the power per second. */
        public double moveSlewPerSec, turnSlewPerSec;
        /** The robot keeps turning this long after the turn power is cut (s). */
        public double turnCoastSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.moveKp = BioBuzzConstants.CameraServo.MOVE_KP;
            c.moveMin = BioBuzzConstants.CameraServo.MOVE_MIN_POWER;
            c.moveMax = BioBuzzConstants.CameraServo.MOVE_MAX_POWER;
            c.turnKp = BioBuzzConstants.CameraServo.TURN_KP;
            c.turnMin = BioBuzzConstants.CameraServo.TURN_MIN_POWER;
            c.turnMax = BioBuzzConstants.CameraServo.TURN_MAX_POWER;
            c.aimDeadbandDeg = BioBuzzConstants.CameraServo.AIM_DEADBAND_DEG;
            c.rangeDeadbandIn = BioBuzzConstants.CameraServo.RANGE_DEADBAND_IN;
            c.exitRatio = BioBuzzConstants.CameraServo.DEADBAND_EXIT_RATIO;
            c.moveSlewPerSec = BioBuzzConstants.CameraServo.MOVE_SLEW_PER_SEC;
            c.turnSlewPerSec = BioBuzzConstants.CameraServo.TURN_SLEW_PER_SEC;
            c.turnCoastSec = BioBuzzConstants.CameraServo.TURN_COAST_SEC;
            return c;
        }
    }

    /** What to command this loop. */
    public static final class Command {
        public final double forward, strafe, turn;
        /** True while the aim / the range error is inside its dead zone (that motion is stopped). */
        public final boolean aimed, ranged;

        Command(double forward, double strafe, double turn, boolean aimed, boolean ranged) {
            this.forward = forward;
            this.strafe = strafe;
            this.turn = turn;
            this.aimed = aimed;
            this.ranged = ranged;
        }
    }

    private final Config cfg;
    // The power last sent (the slew limiter starts from it).
    private double lastForward;
    private double lastStrafe;
    private double lastTurn;
    // Stopped inside the dead zone.
    private boolean turnHeld;
    private boolean moveHeld;

    public CameraServo(Config cfg) {
        this.cfg = cfg;
    }

    /** Call when a new alignment starts. */
    public void reset() {
        lastForward = 0.0;
        lastStrafe = 0.0;
        lastTurn = 0.0;
        turnHeld = false;
        moveHeld = false;
    }

    /**
     * One step. {@code dtSec}: since the last call. {@code aimErrorRad}: turn still needed NOW (counter-clockwise +). Ranges are from the
     * ball exit to the aim point (in). {@code turnRateRadS}: how fast the robot turns now (0 = unknown).
     */
    public Command update(double dtSec, double aimErrorRad, double rangeIn, double wantedRangeIn, double turnRateRadS) {
        double dt = Math.max(0.0, dtSec);

        // Turn. After the power is cut the robot still turns: one loop, half the slew ramp down, then its own lag. endErrDeg = where it
        // stops if cut now, so it coasts into the dead zone, not past it.
        double aimErrDeg = Math.toDegrees(aimErrorRad);
        double rampDownSec = cfg.turnSlewPerSec > 0.0 ? Math.abs(lastTurn) / cfg.turnSlewPerSec : 0.0;
        double coastSec = dt + rampDownSec / 2.0 + Math.max(0.0, cfg.turnCoastSec);
        double rate = Double.isNaN(turnRateRadS) || Double.isInfinite(turnRateRadS) ? 0.0 : turnRateRadS;
        double endErrDeg = aimErrDeg - Math.toDegrees(rate) * coastSec;
        turnHeld = turnHeld ? Math.min(Math.abs(aimErrDeg), Math.abs(endErrDeg)) <= cfg.aimDeadbandDeg * cfg.exitRatio
                : Math.abs(endErrDeg) < cfg.aimDeadbandDeg;
        boolean coastsPast = aimErrDeg * endErrDeg < 0.0;       // no more power this way
        double turnWanted = 0.0;
        if (!turnHeld && !coastsPast) {
            double p = Math.min(Math.max(Math.abs(aimErrDeg) * cfg.turnKp, cfg.turnMin), cfg.turnMax);
            turnWanted = Math.copySign(p, aimErrDeg);
        }

        // Move along the line to the aim point, which lies at bearing PI + aim error (the shooter fires out the back).
        double rangeErr = rangeIn - wantedRangeIn;     // + = too far
        moveHeld = moveHeld ? Math.abs(rangeErr) <= cfg.rangeDeadbandIn * cfg.exitRatio : Math.abs(rangeErr) < cfg.rangeDeadbandIn;
        double forwardWanted = 0.0;
        double strafeWanted = 0.0;
        if (!moveHeld) {
            double speed = Math.min(Math.max(Math.abs(rangeErr) * cfg.moveKp, cfg.moveMin), cfg.moveMax);
            double toward = rangeErr > 0.0 ? speed : -speed;
            forwardWanted = toward * Math.cos(Math.PI + aimErrorRad);
            strafeWanted = toward * Math.sin(Math.PI + aimErrorRad);
        }

        // Slew limit: nothing may step.
        double dvF = forwardWanted - lastForward;
        double dvS = strafeWanted - lastStrafe;
        double change = Math.hypot(dvF, dvS);
        double maxChange = cfg.moveSlewPerSec * dt;
        double scale = change > maxChange && change > 1e-9 ? maxChange / change : 1.0;
        lastForward += dvF * scale;
        lastStrafe += dvS * scale;
        double maxTurnChange = cfg.turnSlewPerSec * dt;
        lastTurn += Math.max(-maxTurnChange, Math.min(maxTurnChange, turnWanted - lastTurn));
        return new Command(lastForward, lastStrafe, lastTurn, turnHeld, moveHeld);
    }
}
