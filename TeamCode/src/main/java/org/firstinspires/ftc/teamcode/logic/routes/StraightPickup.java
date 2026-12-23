package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A straight GARDEN or floor pick-up: line up, drive in, back out. A floor pick-up stands for its
 * dwell; a GARDEN one wiggles at the wall instead, may seat on a wall first, and a SWEEP drives
 * along the row (a sideways move would knock the POLLEN away).
 */
public final class StraightPickup {
    /**
     * Start of the drive in: the pick-up pose backed off along its heading. The step ends here too.
     */
    public final Pose2 lineUp;
    /** Where the robot takes the POLLEN. */
    public final Pose2 pickUp;
    public final double standoffIn;
    /** From the line-up pose (or where the robot stands on that line) to the pick-up pose. */
    public final DrivePath approach;
    public final DrivePath retreatPath;
    /** True = stands for the dwell (floor); false = GARDEN. */
    public final boolean dwells;
    /** GARDEN wiggles after the drive in (0 = none). */
    public final int wiggles;
    /** How far (in) one wiggle backs up, at most the standoff. */
    public final double wiggleBackIn;
    /** One wiggle back and in again; null if none. */
    public final DrivePath wiggleOut;
    public final DrivePath wiggleIn;
    /** A GARDEN pick-up driven in along the row. */
    public final boolean sweep;
    /**
     * Wall seat: axis (true = end wall), direction to it (-1, +1; 0 = no seat) and the robot's
     * coordinate with the bumper on it.
     */
    private final boolean seatAxisY;
    private final int seatWallSign;
    private final double seatContact;

    /** A side bumper planned at most this far (in) off a wall seats on it. */
    static final double SEAT_WALL_NEAR_IN = 3.0;
    /** A side or the heading this square (deg) to a wall or row counts as facing or along it. */
    private static final double SEAT_SQUARE_DEG = 10.0;

    private StraightPickup(Pose2 pickUp, double standoffIn, Pose2 approachStart, boolean dwells, int wiggles, double wiggleBackIn,
                           boolean sweep, boolean seatAxisY, int seatWallSign, double seatContact) {
        this.sweep = sweep;
        this.seatAxisY = seatAxisY;
        this.seatWallSign = seatWallSign;
        this.seatContact = seatContact;
        this.pickUp = pickUp;
        this.standoffIn = standoffIn;
        this.dwells = dwells;
        this.lineUp = pointBehind(pickUp, standoffIn);
        this.approach = DrivePath.straight(approachStart == null ? lineUp : approachStart, pickUp);
        this.retreatPath = DrivePath.straight(pickUp, lineUp);
        double back = Math.max(0.0, Math.min(wiggleBackIn, standoffIn));
        this.wiggles = back > 0.0 && !dwells ? Math.max(0, wiggles) : 0;
        this.wiggleBackIn = this.wiggles > 0 ? back : 0.0;
        Pose2 backed = pointBehind(pickUp, this.wiggleBackIn);
        this.wiggleOut = this.wiggles > 0 ? DrivePath.straight(pickUp, backed) : null;
        this.wiggleIn = this.wiggles > 0 ? DrivePath.straight(backed, pickUp) : null;
    }

    /** The pose {@code in} inches behind {@code p}. */
    public static Pose2 pointBehind(Pose2 p, double in) {
        return new Pose2(p.x - in * Math.cos(p.heading), p.y - in * Math.sin(p.heading), p.heading);
    }

    /** True for a GARDEN SWEEP: a GARDEN pick-up heading along the row (heading 0 or 180). */
    public static boolean isSweep(Step.Intake step) {
        if (step.source() != IntakeSource.GARDEN || step.robotPose() == null) {
            return false;
        }
        return Math.abs(Math.cos(step.robotPose().heading)) >= Math.cos(Math.toRadians(SEAT_SQUARE_DEG));
    }

    /**
     * The pick-up of a GARDEN or floor INTAKE; null for a FLOWER (see {@link FlowerCollectPlan}).
     */
    public static StraightPickup of(Step.Intake step) {
        if (step.source() == IntakeSource.FLOWER || step.robotPose() == null) {
            return null;
        }
        double standoffIn = isSweep(step) ? BioBuzzConstants.Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN : BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
        boolean garden = step.source() == IntakeSource.GARDEN;
        Pose2 p = step.robotPose();
        // seat wall: the nearer one the robot's left or right side faces (GARDEN only)
        boolean axisY = false;
        int sign = 0;
        double contact = Double.NaN;
        if (garden && BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC > 0.0) {
            double best = Double.POSITIVE_INFINITY;
            for (int side = -1; side <= 1; side += 2) {
                // the robot's left (+1) or right (-1) direction, field frame
                double[] dir = {-side * Math.sin(p.heading), side * Math.cos(p.heading)};
                double extent = side > 0 ? BioBuzzConstants.Robot.LEFT_EXTENT_IN : BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
                for (int axis = 0; axis < 2; axis++) {
                    if (Math.abs(dir[axis]) < Math.cos(Math.toRadians(SEAT_SQUARE_DEG))) {
                        continue;
                    }
                    int s = dir[axis] < 0 ? -1 : 1;
                    double c = s < 0 ? extent : FieldGeometry.SIZE_IN - extent;
                    double gap = (c - (axis == 1 ? p.y : p.x)) * s;
                    if (gap >= -SEAT_WALL_NEAR_IN && gap <= SEAT_WALL_NEAR_IN && Math.abs(gap) < best) {
                        best = Math.abs(gap);
                        axisY = axis == 1;
                        sign = s;
                        contact = c;
                    }
                }
            }
        }
        return new StraightPickup(p, standoffIn, null, !garden, garden ? BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT : 0,
                BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, isSweep(step), axisY, sign, contact);
    }

    /** True if this GARDEN pick-up slides onto a wall before the drive in. */
    public boolean seats() {
        return seatWallSign != 0;
    }

    /** True if the seat wall is an end wall (y is reset there), not a side wall. */
    public boolean seatsOnEndWall() {
        return seats() && seatAxisY;
    }

    /** Strafe sign toward the seat wall (+ = left); 0 = no seat. */
    public int seatStrafeSign() {
        double left = seatAxisY ? seatWallSign * Math.cos(pickUp.heading) : -seatWallSign * Math.sin(pickUp.heading);
        return seatWallSign == 0 ? 0 : left < 0 ? -1 : 1;
    }

    /** {@code p} with the seat-side bumper on the wall; {@code p} if no seat. */
    public Pose2 onSeatWall(Pose2 p) {
        if (!seats()) {
            return p;
        }
        return seatAxisY ? new Pose2(p.x, seatContact, p.heading) : new Pose2(seatContact, p.y, p.heading);
    }

    /** {@code p} with the wedge tips on the wall the robot faces. */
    public Pose2 onFrontWall(Pose2 p) {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        double cos = Math.cos(pickUp.heading);
        double sin = Math.sin(pickUp.heading);
        if (Math.abs(cos) > Math.abs(sin)) {
            return new Pose2(cos < 0 ? front : FieldGeometry.SIZE_IN - front, p.y, p.heading);
        }
        return new Pose2(p.x, sin < 0 ? front : FieldGeometry.SIZE_IN - front, p.heading);
    }

    /** {@code p} moved {@code in} toward the seat wall; {@code p} if no seat. */
    public Pose2 towardSeatWall(Pose2 p, double in) {
        if (!seats()) {
            return p;
        }
        return seatAxisY ? new Pose2(p.x, p.y + seatWallSign * in, p.heading) : new Pose2(p.x + seatWallSign * in, p.y, p.heading);
    }

    /** The same pick-up with the drive in starting where {@code p} is on the line. */
    public StraightPickup startingAt(Pose2 p) {
        return new StraightPickup(pickUp, standoffIn, pointOnLine(p), dwells, wiggles, wiggleBackIn, sweep, seatAxisY, seatWallSign, seatContact);
    }

    /**
     * The same pick-up moved sideways onto a parallel line through {@code p}, so it still drives in
     * straight.
     */
    public StraightPickup alongside(Pose2 p) {
        double left = lineUp.leftOf(p.x, p.y);   // + = left of the line (in)
        double h = pickUp.heading;
        Pose2 moved = new Pose2(pickUp.x - left * Math.sin(h), pickUp.y + left * Math.cos(h), h);
        return new StraightPickup(moved, standoffIn, null, dwells, wiggles, wiggleBackIn, sweep, seatAxisY, seatWallSign, seatContact).startingAt(p);
    }

    /** How far (in) {@code p} is past the line-up pose. */
    public double alongIn(Pose2 p) {
        return lineUp.forwardOf(p.x, p.y);
    }

    public double offLineIn(Pose2 p) {
        return Math.abs(lineUp.leftOf(p.x, p.y));
    }

    /**
     * True if {@code p} is on the straight line in, within {@code tolIn} and {@code headingTolRad}.
     */
    public boolean onLine(Pose2 p, double tolIn, double headingTolRad) {
        double along = alongIn(p);
        return along >= -tolIn && along <= standoffIn + tolIn && offLineIn(p) <= tolIn
                && Angles.distance(p.heading, pickUp.heading) <= headingTolRad;
    }

    /** The point of the line nearest {@code p}. */
    public Pose2 pointOnLine(Pose2 p) {
        double along = Math.max(0.0, Math.min(standoffIn, alongIn(p)));
        return new Pose2(lineUp.x + along * Math.cos(pickUp.heading), lineUp.y + along * Math.sin(pickUp.heading), pickUp.heading);
    }
}
