package org.firstinspires.ftc.teamcode.autoshoot.core;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Camera-first aim, move and turn (the control law of the team's FRC 9143 AprilTag tracker, in FTC units). No field pose and no odometry heading
 * are used: it works on what the Limelight measures in the ROBOT frame, the bearing to the aim point and the range to it.
 * <ul>
 * <li>Turn: spin until the shooter (the robot's back) points at the aim point (aim error to zero).</li>
 * <li>Move: drive along the line to the aim point until the range equals the wanted range (too far = toward the HIVE).</li>
 * </ul>
 * One speed is chosen from the length of the range error and the direction is along the line of sight (never one controller per axis, which makes
 * the direction jump near the dead zones). Dead zones have a hysteresis (stay stopped until the error grows past the dead zone times
 * {@code exitRatio}), the smallest command beats static friction, and every command is slew-limited so nothing steps. Plain Java, unit-tested.
 * Output is robot-centric power fractions in Pedro's signs: forward +, strafe + = LEFT, turn + = counter-clockwise.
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

    /**
     * One step. {@code aimErrorRad}: turn still needed (rad, counter-clockwise positive, the camera's value). {@code rangeIn}: distance from the ball
     * exit to the aim point (in). {@code wantedRangeIn}: where to stand. {@code dtSec}: seconds since the last call.
     */
    public Command update(double dtSec, double aimErrorRad, double rangeIn, double wantedRangeIn) {
        double aimErrDeg = Math.toDegrees(aimErrorRad);
        double rangeErr = rangeIn - wantedRangeIn;     // + = too far from the aim point

        // ---- turn: P with a stay-stopped dead zone
        double exit = cfg.exitRatio;
        if (turnHeld ? Math.abs(aimErrDeg) > cfg.aimDeadbandDeg * exit : Math.abs(aimErrDeg) < cfg.aimDeadbandDeg) {
            turnHeld = !turnHeld;
        }
        double turnWanted = 0.0;
        if (!turnHeld) {
            double p = Math.min(Math.max(Math.abs(aimErrDeg) * cfg.turnKp, cfg.turnMin), cfg.turnMax);
            turnWanted = Math.copySign(p, aimErrDeg);
        }

        // ---- move: one speed from the error length, direction along the line to the aim point
        if (moveHeld ? Math.abs(rangeErr) > cfg.rangeDeadbandIn * exit : Math.abs(rangeErr) < cfg.rangeDeadbandIn) {
            moveHeld = !moveHeld;
        }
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
        double dt = Math.max(0.0, dtSec);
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
