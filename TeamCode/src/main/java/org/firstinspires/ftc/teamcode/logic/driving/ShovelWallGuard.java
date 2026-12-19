package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.ShovelClearance;

/**
 * The shovel wall guard (user 2026-12-19, Shovel.WALL_GUARD_MARGIN_IN): after backing clear of a FLOWER the shovel stays out a little
 * (the side-to-side wiggle; in AUTO also Shovel.AUTO_STOW_DELAY_SEC while the next drive starts). Every loop this checks, from the
 * Pinpoint pose, the gap of the shovel's swing envelope ({@link ShovelClearance}: Shovel.swingReachIn() ahead, halfWidthIn() each side,
 * the extended shovel inside it) to the field walls, the HIVE and the FLOWER plates, now and where the robot's present velocity takes
 * it while the shovel swings in (the stow time). That is the margin plus the distance the robot covers toward the obstacle in the
 * stow time. Below the margin: stow NOW. Only for the stay-out after the robot is clear: the caller never asks during the FLOWER
 * line-up, drive in, wait, wiggles or back-out (the shovel is meant to be at that FLOWER there). Pure logic, no hardware.
 */
public final class ShovelWallGuard {
    /** Steps the stow time is sampled in. */
    private static final int STEPS = 10;
    /** Shortest time (s) between two poses the velocity is measured over (a Pinpoint reading can repeat). */
    private static final double MIN_DT_SEC = 0.04;
    /** Longest time (s) between two poses still used for a velocity (older: start again). */
    private static final double MAX_DT_SEC = 0.5;

    private final AllianceField field;
    private Pose2 lastPose;
    private double lastSec = Double.NaN;
    // the robot's velocity from the last two poses: field in/s and rad/s (0 until measured)
    private double vx;
    private double vy;
    private double omega;

    public ShovelWallGuard(AllianceField field) {
        this.field = field;
    }

    /** Every loop, shovel out or not: the pose (null = none, forgets the velocity) at {@code nowSec}; keeps the velocity up to date. */
    public void observe(double nowSec, Pose2 pose) {
        if (pose == null) {
            lastPose = null;
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
            return;
        }
        if (lastPose == null || Double.isNaN(lastSec) || nowSec - lastSec > MAX_DT_SEC || nowSec < lastSec) {
            lastPose = pose;
            lastSec = nowSec;
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
            return;
        }
        double dt = nowSec - lastSec;
        if (dt < MIN_DT_SEC) {
            return;
        }
        vx = (pose.x - lastPose.x) / dt;
        vy = (pose.y - lastPose.y) / dt;
        omega = Angles.error(lastPose.heading, pose.heading) / dt;
        lastPose = pose;
        lastSec = nowSec;
    }

    /** The robot's speed (in/s) the guard measured. */
    public double speedInS() {
        return Math.hypot(vx, vy);
    }

    /**
     * The obstacle the out shovel would come within {@code marginIn} (in) of, at {@code pose} or anywhere the robot's velocity takes it
     * during {@code stowSec} (s, the swing in), leaving out FLOWER {@code skipFlower} (-1 = none); null = clear, the shovel may stay out.
     * Its gap is the one at {@code pose} (now).
     */
    public ShovelClearance.Gap check(Pose2 pose, int skipFlower, double stowSec, double marginIn) {
        ShovelClearance.Gap worst = null;
        for (int k = 0; k <= STEPS; k++) {
            double dt = Math.max(0.0, stowSec) * k / STEPS;
            Pose2 p = new Pose2(pose.x + vx * dt, pose.y + vy * dt, pose.heading + omega * dt);
            ShovelClearance.Gap g = ShovelClearance.nearest(field, p, skipFlower);
            if (worst == null || g.gapIn < worst.gapIn) {
                worst = g;
            }
        }
        if (worst == null || worst.gapIn >= marginIn) {
            return null;
        }
        return ShovelClearance.gapAt(field, pose, worst.obstacle);
    }

    /** The match log line for a stow the guard made: "shovel stowed early: 3.1 in from the field wall". */
    public static String logLine(ShovelClearance.Gap g) {
        return String.format(Locale.ROOT, "shovel stowed early: %.1f in from %s", g.gapIn, g.what());
    }
}
