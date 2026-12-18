package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.config.Modifier;

import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;

/**
 * The speed limit of ONE auto move ({@link LegMotion}) on Pedro's follower, set every loop through Pedro's max velocity:
 * <ul>
 * <li>a slow leg, or a leg that turns a lot: its cruise speed;</li>
 * <li>a gentle start: a limit that ramps up by the clock (Pedro's own acceleration limit starts from the measured speed, so the
 * robot would barely start);</li>
 * <li>a speed zone of the leg's plan: its top speed inside it, and a slow-down before it;</li>
 * <li>a gentle stop: a limit from the distance left on the WHOLE path, so the robot slows down at the stop limit and does not stop
 * at a corner of a path with several pieces. Pedro's max deceleration is not used: it only picks when Pedro starts to coast.</li>
 * </ul>
 * A gentle leg keeps its cruise speed as the limit all the way. A plain full-speed leg sets nothing and drives as before.
 * Pedro calls {@link #apply} when the move starts (and again at each corner) and {@link #revert} when it ends, so a TeleOp never
 * sees the limit. Pedro drives with power = kV x limit and never brakes below 0 until its end brake, so keep the stop limit below
 * Pedro's naturalForwardDeceleration (about 38.75 in/s^2, measured 2026-12-16), or the robot falls behind it.
 */
final class LegLimits implements Modifier {
    /** Pedro refuses 0 or less: the lowest limit we set (in/s). */
    static final double MIN_CAP_IN_S = 1.0;
    private static final double NANOS_PER_SEC = 1e9;
    /** The limit set on Pedro right now (null = none): cleaned up if an OpMode stopped in the middle of a move. */
    private static LegLimits active;

    private final ConfigVar<Double> maxVelocity;
    private final LegMotion motion;
    private final double startSpeedInS;
    /** True if this move needs a limit: a slow top speed, a gentle start or a gentle stop. */
    private final boolean limited;
    private long startNanos;
    private boolean started;
    private boolean applied;
    private double savedVelocity;
    /** Distance left on the whole path (in), from the last {@link #update}. */
    private double remainingIn;
    /** The whole path's length (in), for how far along a speed zone is. */
    private final double pathLengthIn;

    /**
     * @param maxVelocity Pedro's max velocity setting (in/s)
     * @param startSpeedInS the robot's speed along the move when it starts (in/s), so a moving robot is not braked
     * @param fullCruiseInS the cruise speed of a full-speed leg (in/s): a lower top speed is a slow leg
     * @param pathLengthIn the whole path's length (in): the distance left before the first {@link #update}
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
            startNanos = now;                      // the ramp starts once, even if Pedro applies this again at a corner
        }
        savedVelocity = maxVelocity.get();
        applied = true;
        active = this;
        update(now, remainingIn);                  // at a corner: the ramp time so far, not a new start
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

    /**
     * Sets the limit for this loop; call every loop before Pedro runs. Does nothing once Pedro has put the old value back.
     * @param remainingIn distance left on the whole path (in)
     */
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
            cap = Math.min(cap, motion.zoneCapInS(pathLengthIn - this.remainingIn));     // a speed zone of the plan
        }
        maxVelocity.set(Math.max(MIN_CAP_IN_S, cap));
    }

    boolean applied() {
        return applied;
    }

    /** Puts Pedro's old value back if an earlier OpMode stopped in the middle of an auto move (call when a drive is made). */
    static void revertLeftover() {
        if (active != null) {
            active.revert();
        }
    }
}
