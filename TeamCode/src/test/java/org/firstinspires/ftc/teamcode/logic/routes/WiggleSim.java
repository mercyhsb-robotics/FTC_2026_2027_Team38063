package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A simulated drive for the FLOWER wiggle tests: a second-order loop (10 ms steps) that follows the commanded pose, position and heading.
 * It can be dead (never moves) or blocked (stops after moving a set distance), like a robot stuck on the FLOWER.
 */
final class WiggleSim {
    /** Time step, s. */
    static final double DT = 0.01;
    /** Natural frequency of the loop, rad/s. */
    private static final double WN = 14.0;

    private final double zeta;
    private final boolean dead;
    private final Pose2 origin;
    private double vx;
    private double vy;
    private double vh;
    /** The robot pose now (in, rad). */
    Pose2 pose;
    /** If not null: the robot stops moving once it is this far (in) from where it started. */
    Double blockedAfterIn;

    /**
     * @param start where the robot stands
     * @param zeta  damping ratio: 1 = no overshoot, 0.7 = about 5% overshoot
     * @param dead  true = the drive does nothing
     */
    WiggleSim(Pose2 start, double zeta, boolean dead) {
        this.pose = start;
        this.origin = start;
        this.zeta = zeta;
        this.dead = dead;
    }

    /** One step toward {@code target}. */
    void step(Pose2 target) {
        if (dead) {
            return;
        }
        vx += (WN * WN * (target.x - pose.x) - 2.0 * zeta * WN * vx) * DT;
        vy += (WN * WN * (target.y - pose.y) - 2.0 * zeta * WN * vy) * DT;
        vh += (WN * WN * Angles.error(pose.heading, target.heading) - 2.0 * zeta * WN * vh) * DT;
        Pose2 next = new Pose2(pose.x + vx * DT, pose.y + vy * DT, pose.heading + vh * DT);
        if (blockedAfterIn != null && origin.distanceTo(next) > blockedAfterIn) {
            vx = 0.0;
            vy = 0.0;
            vh = 0.0;
            return;
        }
        pose = next;
    }
}
