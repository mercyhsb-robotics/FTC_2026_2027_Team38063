package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.ShovelClearance;

/**
 * After backing clear of a FLOWER the shovel stays out a little. Every loop this checks that its swing envelope keeps a margin from the
 * walls, the HIVE and the FLOWERS, now and where the robot is heading while the shovel swings in; if not: stow NOW. The caller asks only
 * once the robot is clear (at the FLOWER the shovel is meant to be close).
 */
public final class ShovelWallGuard {
    /** Steps the stow time is sampled in. */
    private static final int STEPS = 10;
    /** Shortest time (s) between two poses the velocity is measured over (a Pinpoint reading can repeat). */
    private static final double MIN_DT_SEC = 0.04;
    /** Older poses than this (s) are not used for a velocity. */
    private static final double MAX_DT_SEC = 0.5;

    private final AllianceField field;
    private Pose2 lastPose;
    private double lastSec;
    // Velocity from the last two poses (field in/s, rad/s).
    private double vx;
    private double vy;
    private double omega;

    public ShovelWallGuard(AllianceField field) {
        this.field = field;
    }

    /** Call every loop with the pose (null = none): keeps the velocity up to date. */
    public void observe(double nowSec, Pose2 pose) {
        if (pose == null) {
            restart(null, nowSec);
            return;
        }
        if (lastPose == null || nowSec - lastSec > MAX_DT_SEC || nowSec < lastSec) {
            restart(pose, nowSec);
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

    /** Forgets the velocity. */
    private void restart(Pose2 pose, double nowSec) {
        lastPose = pose;
        lastSec = nowSec;
        vx = 0.0;
        vy = 0.0;
        omega = 0.0;
    }

    /**
     * The obstacle the out shovel would come within {@code marginIn} (in) of during the swing in ({@code stowSec}, s), with its gap now;
     * null = clear. FLOWER {@code skipFlower} (-1 = none) does not count.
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

    /** The match log line for a stow the guard made. */
    public static String logLine(ShovelClearance.Gap g) {
        return String.format(Locale.ROOT, "shovel stowed early: %.1f in from %s", g.gapIn, g.what());
    }
}
