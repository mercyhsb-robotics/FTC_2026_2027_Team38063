package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.config.Modifier;

import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;

/**
 * The speed limit of ONE auto move on Pedro, set every loop through Pedro's max velocity: cruise speed, a clock ramp on a gentle
 * start, speed zones, and a stop limit from the distance left on the whole path. A plain full-speed leg sets nothing.
 * Keep the stop limit below Pedro's naturalForwardDeceleration (measured 38.75 in/s^2) or the robot falls behind it.
 */
final class LegLimits implements Modifier {
    /** Pedro refuses 0 or less: the lowest limit we set (in/s). */
    static final double MIN_CAP_IN_S = 1.0;
    private static final double NANOS_PER_SEC = 1e9;
    /** The limit on Pedro now (null = none), so a later OpMode can clean it up. */
    private static LegLimits active;

    private final ConfigVar<Double> maxVelocity;
    private final LegMotion motion;
    private final double startSpeedInS;
    private final boolean limited;
    private long startNanos;
    private boolean started;
    private boolean applied;
    private double savedVelocity;
    /** Distance left on the whole path (in). */
    private double remainingIn;
    private final double pathLengthIn;

    /**
     * @param maxVelocity Pedro's max velocity setting (in/s)
     * @param startSpeedInS speed along the move at its start (in/s), so a moving robot is not braked
     * @param fullCruiseInS a lower cruise speed than this (in/s) is a slow leg
     */
    LegLimits(ConfigVar<Double> maxVelocity, LegMotion motion, double startSpeedInS, double fullCruiseInS, double pathLengthIn) {
        this.maxVelocity = maxVelocity;
        this.motion = motion;
        this.startSpeedInS = Math.max(0.0, startSpeedInS);
        this.limited = motion.cruiseInS < fullCruiseInS - 1e-6 || motion.gentleStart || motion.gentleStop || motion.hasZones();
        this.remainingIn = Math.max(0.0, pathLengthIn);
        this.pathLengthIn = Math.max(0.0, pathLengthIn);
    }

    @Override
    public void apply() {
        if (applied) {
            return;
        }
        if (active != null && active != this) {
            active.revert();
        }
        long now = System.nanoTime();
        if (!started) {
            started = true;
            startNanos = now;                      // once: Pedro applies this again at a corner
        }
        savedVelocity = maxVelocity.get();
        applied = true;
        active = this;
        update(now, remainingIn);
    }

    @Override
    public void revert() {
        if (!applied) {
            return;
        }
        maxVelocity.set(savedVelocity);
        applied = false;
        if (active == this) {
            active = null;
        }
    }

    /** Call every loop before Pedro runs. {@code remainingIn} = distance left on the whole path (in). */
    void update(long nowNanos, double remainingIn) {
        this.remainingIn = Math.max(0.0, remainingIn);
        if (!applied || !limited) {
            return;
        }
        double cap = motion.cruiseInS;
        if (motion.gentleStart) {
            cap = Math.min(cap, motion.rampCapInS((nowNanos - startNanos) / NANOS_PER_SEC, startSpeedInS));
        }
        if (motion.gentleStop) {
            cap = Math.min(cap, motion.stopCapInS(this.remainingIn));
        }
        if (motion.hasZones()) {
            cap = Math.min(cap, motion.zoneCapInS(pathLengthIn - this.remainingIn));
        }
        maxVelocity.set(Math.max(MIN_CAP_IN_S, cap));
    }

    /** Puts Pedro's old value back if an OpMode stopped mid-move. */
    static void revertLeftover() {
        if (active != null) {
            active.revert();
        }
    }
}
