package org.firstinspires.ftc.teamcode.autoshoot.run;

import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.routes.DrivePath;

/**
 * What the route runner asks the drive to do this loop. Plain data with no Pedro Pathing (a unit-test robot can use it too).
 * The drive tracks the command by IDENTITY: a different {@code waypoints} or {@code leg} object restarts the move, so reuse one object.
 */
public final class DriveCommand {
    /**
     * HOLD: stay at one pose, push back if bumped. WAYPOINTS: drive through points, turning once, evenly ({@code HeadingProfile}).
     * LEG: follow the {@link DrivePath} of a DRIVE step, the same path the validator swept.
     */
    public enum Kind { HOLD, WAYPOINTS, LEG }

    public final Kind kind;
    /** HOLD: the pose to hold. WAYPOINTS: where the route ends, with its heading. LEG: the pose the leg ends in. */
    public final Pose2 pose;
    /** WAYPOINTS: the points to drive through, each {@code {x, y}} in inches; the last is the destination. Empty for the other kinds. */
    public final List<double[]> waypoints;
    /** WAYPOINTS: keep the current heading for this many inches (in) before turning (see {@code HeadingProfile}). */
    public final double turnHoldIn;
    /** WAYPOINTS: finish turning this many inches (in) before the route ends. */
    public final double turnSettleIn;
    /** LEG: the path to follow (null for the other kinds). */
    public final DrivePath leg;
    /** LEG: the fraction (0, 1] of the cruise speed to drive at; 1 for the other kinds. */
    public final double speedFraction;

    private DriveCommand(Kind kind, Pose2 pose, List<double[]> waypoints, double turnHoldIn, double turnSettleIn, DrivePath leg,
                         double speedFraction) {
        this.kind = kind;
        this.pose = pose;
        this.waypoints = waypoints;
        this.turnHoldIn = turnHoldIn;
        this.turnSettleIn = turnSettleIn;
        this.leg = leg;
        this.speedFraction = speedFraction;
    }

    /** Stay at {@code pose}. */
    public static DriveCommand hold(Pose2 pose) {
        return new DriveCommand(Kind.HOLD, pose, Collections.<double[]>emptyList(), 0.0, 0.0, null, 1.0);
    }

    /** Drive through {@code waypoints} (the list object is kept, not copied) and end at {@code end}, turning evenly. */
    public static DriveCommand waypoints(List<double[]> waypoints, Pose2 end, double turnHoldIn, double turnSettleIn) {
        return new DriveCommand(Kind.WAYPOINTS, end, waypoints, turnHoldIn, turnSettleIn, null, 1.0);
    }

    /** Follow a DRIVE leg at {@code speedFraction} of the cruise speed. */
    public static DriveCommand leg(DrivePath leg, double speedFraction) {
        return new DriveCommand(Kind.LEG, leg.end(), Collections.<double[]>emptyList(), 0.0, 0.0, leg, speedFraction);
    }

    @Override
    public String toString() {
        switch (kind) {
            case WAYPOINTS:
                return "WAYPOINTS(" + waypoints.size() + " points) to " + pose;
            case LEG:
                return "LEG(" + leg.mode() + ", " + String.format(java.util.Locale.ROOT, "%.1f", leg.length()) + " in) to " + pose;
            default:
                return "HOLD " + pose;
        }
    }
}
