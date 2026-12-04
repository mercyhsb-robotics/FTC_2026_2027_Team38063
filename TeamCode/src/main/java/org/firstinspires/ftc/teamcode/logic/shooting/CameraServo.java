package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Camera-first aim, move and turn from what the Limelight measures (bearing and range to the aim point); no field pose.
 * Turn: until the shooter (robot back) points at the aim point. Move: along the line to the aim point until at the wanted range.
 * Dead zones stay stopped until the error passes dead zone x {@code exitRatio}; every command is slew-limited.
 * Output: robot-centric power (Pedro signs): forward +, strafe + = left, turn + = counter-clockwise.
 */
public final class CameraServo {

    /** The numbers; defaults come from {@link BioBuzzConstants.CameraServo}. All are TUNE values. */
    public static final class Config {
        /** Drive power (0-1) per inch of range error. */
        public double moveKp;
        /** Smallest and largest drive power while moving (0-1). */
        public double moveMin, moveMax;
        /** Turn power (0-1) per degree of aim error. */
        public double turnKp;
        /** Smallest and largest turn power (0-1). */
        public double turnMin, turnMax;
        /** Errors below these count as zero: aim in degrees, range in inches. */
        public double aimDeadbandDeg, rangeDeadbandIn;
        /** Once stopped inside a dead zone, move again only when the error grows past the dead zone times this. */
        public double exitRatio;
        /** Largest change of the drive and turn power per second (0-1 per s). */
        public double moveSlewPerSec, turnSlewPerSec;
        /** Seconds the robot keeps turning after the turn power is cut (s). */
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

    /** What to command this loop, and whether each axis is inside its dead zone. */
    public static final class Command {
        /** Robot-centric power: forward +. */
        public final double forward;
        /** Robot-centric power: strafe, + = left. */
        public final double strafe;
        /** Robot-centric power: turn, + = counter-clockwise. */
        public final double turn;
        /** True while the aim error is inside its dead zone (the turn is stopped). */
        public final boolean aimed;
        /** True while the range error is inside its dead zone (the drive is stopped). */
        public final boolean ranged;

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
    // Hysteresis memory: true = stopped inside the dead zone.
    private boolean turnHeld;
    private boolean moveHeld;

    public CameraServo(Config cfg) {
        this.cfg = cfg;
    }

    /** Forget the last command and the held flags (call when a new alignment starts). */
    public void reset() {
        lastForward = 0.0;
        lastStrafe = 0.0;
        lastTurn = 0.0;
        turnHeld = false;
        moveHeld = false;
    }

    /** One step without a measured turn rate (same as {@link #update(double, double, double, double, double)} with 0). */
    public Command update(double dtSec, double aimErrorRad, double rangeIn, double wantedRangeIn) {
        return update(dtSec, aimErrorRad, rangeIn, wantedRangeIn, 0.0);
    }

    /**
     * One step. {@code aimErrorRad}: turn still needed NOW (rad, counter-clockwise +; the caller takes off the turn made since the image).
     * {@code rangeIn}: ball exit to aim point (in). {@code wantedRangeIn}: where to stand (in). {@code dtSec}: seconds since the last call.
     * {@code turnRateRadS}: how fast the robot turns now (rad/s, counter-clockwise +; 0 = unknown).
     */
    public Command update(double dtSec, double aimErrorRad, double rangeIn, double wantedRangeIn, double turnRateRadS) {
        double aimErrDeg = Math.toDegrees(aimErrorRad);
        double rangeErr = rangeIn - wantedRangeIn;     // + = too far from the aim point
        double dt = Math.max(0.0, dtSec);

        // ---- turn: P with a stay-stopped dead zone.
        // After the power is cut the robot still turns: one loop until the motors hear it, half the slew ramp down, then the robot's
        // own lag (turnCoastSec). endErrDeg = where it stops if cut now; stop early so it coasts into the dead zone, not past it.
        double rampDownSec = cfg.turnSlewPerSec > 0.0 ? Math.abs(lastTurn) / cfg.turnSlewPerSec : 0.0;
        double coastSec = dt + rampDownSec / 2.0 + Math.max(0.0, cfg.turnCoastSec);
        double rate = Double.isNaN(turnRateRadS) || Double.isInfinite(turnRateRadS) ? 0.0 : turnRateRadS;
        double endErrDeg = aimErrDeg - Math.toDegrees(rate) * coastSec;
        if (turnHeld) {
            // Start again only once both now and the coast end are past the exit band (not while still coasting in).
            turnHeld = Math.min(Math.abs(aimErrDeg), Math.abs(endErrDeg)) <= cfg.aimDeadbandDeg * cfg.exitRatio;
        } else {
            turnHeld = Math.abs(endErrDeg) < cfg.aimDeadbandDeg;
        }
        // The coast alone carries it past the aim point: no more power this way (it turns back later if it ends too far).
        boolean coastsPast = aimErrDeg * endErrDeg < 0.0;
        double turnWanted = 0.0;
        if (!turnHeld && !coastsPast) {
            double p = Math.min(Math.max(Math.abs(aimErrDeg) * cfg.turnKp, cfg.turnMin), cfg.turnMax);
            turnWanted = Math.copySign(p, aimErrDeg);
        }

        // ---- move: one speed from the error length, direction along the line to the aim point
        moveHeld = heldInDeadZone(moveHeld, Math.abs(rangeErr), cfg.rangeDeadbandIn);
        double forwardWanted = 0.0;
        double strafeWanted = 0.0;
        if (!moveHeld) {
            double speed = Math.min(Math.max(Math.abs(rangeErr) * cfg.moveKp, cfg.moveMin), cfg.moveMax);
            // The shooter fires out the BACK, so the aim point lies at bearing PI + aim error in the robot frame (forward, left).
            double bearing = Math.PI + aimErrorRad;
            double toAimForward = Math.cos(bearing);
            double toAimLeft = Math.sin(bearing);
            double along = rangeErr > 0.0 ? 1.0 : -1.0;       // too far: toward the aim point; too near: away from it
            forwardWanted = along * speed * toAimForward;
            strafeWanted = along * speed * toAimLeft;
        }

        // ---- slew limit: nothing may step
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

    /** Dead zone with hysteresis: stop once below {@code deadband}, start again only past {@code deadband x exitRatio}. */
    private boolean heldInDeadZone(boolean held, double absError, double deadband) {
        if (held ? absError > deadband * cfg.exitRatio : absError < deadband) {
            return !held;
        }
        return held;
    }
}
