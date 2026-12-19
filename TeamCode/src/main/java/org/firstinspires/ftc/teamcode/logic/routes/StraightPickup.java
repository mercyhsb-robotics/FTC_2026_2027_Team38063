package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A GARDEN or floor pick-up done STRAIGHT: line up in front of the POLLEN (same x side and heading as the pick-up pose, backed off
 * {@code Auto.INTAKE_LINEUP_STANDOFF_IN}), drive straight in slowly with the intake on, then back straight out to the line-up pose.
 * A floor pick-up stands at the pick-up pose for its dwell first ({@link #dwells}).
 * A GARDEN pick-up ALWAYS wiggles and never stands still: as soon as the drive in reaches the wall it backs up
 * {@code Auto.GARDEN_WIGGLE_BACK_IN} and drives in again until the wall, {@code Auto.GARDEN_WIGGLE_COUNT} times, intake on, to knock
 * the POLLEN off the wall; then it backs out. Never deeper than the pick-up pose, never behind the line-up pose. Taking fewer than 4,
 * the runner's G407 clock turns the intake off in time while the wiggle goes on.
 * A GARDEN pick-up next to a side wall SEATS first ({@link #seats()}): from the line-up it slides sideways onto that wall (the wedge
 * tips are 4.4 in short of the POLLEN there), so the wall-side wedge tip is outboard of the corner POLLEN; its planned pick-up pose has
 * that side's bumper on the wall.
 * A GARDEN SWEEP ({@link #sweep}, 2026-12-18) drives in ALONG the row instead (heading along the end wall), one side bumper seated on
 * the end wall: its line-up is {@code Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN} back and it drives at {@code Auto.GARDEN_SIDE_SPEED_FRACTION}.
 * A sideways move into the POLLEN row would knock the POLLEN away. Used by {@link RouteAnalysis}, the validator and the runner.
 */
public final class StraightPickup {
    /** Where the straight drive in starts: the pick-up pose backed off along its heading. The INTAKE step ends here too. */
    public final Pose2 lineUp;
    /** Where the robot takes the POLLEN (the step's robot pose). */
    public final Pose2 pickUp;
    /** How far the line-up pose is behind the pick-up pose (in). */
    public final double standoffIn;
    /** The straight drive in: from the line-up pose (or the point of the line the robot already stands on) to the pick-up pose. */
    public final DrivePath approach;
    /** The straight back-out: pick-up pose to line-up pose. */
    public final DrivePath retreatPath;
    /**
     * True = the robot stands at the pick-up pose for the step's dwell (floor). False = a GARDEN pick-up: no standing, it backs up as
     * soon as it reaches the wall.
     */
    public final boolean dwells;
    /** Front-back wiggles after the drive in (GARDEN pick-up only; 0 = none). */
    public final int wiggles;
    /** How far (in) one wiggle backs up from the pick-up pose; never more than the standoff, so it stays on the line in. */
    public final double wiggleBackIn;
    /** One wiggle: the back-up from the pick-up pose, and the drive in again to it (null if no wiggle). */
    public final DrivePath wiggleOut;
    public final DrivePath wiggleIn;
    /** True for a GARDEN SWEEP: a GARDEN pick-up driven in along the row (heading along the end wall), not straight at the wall. */
    public final boolean sweep;
    /**
     * GARDEN wall seat: the wall's axis (true = an end wall at y 0 or the field size, false = a side wall at x 0 or the field size), the
     * direction toward it along that axis (-1 = the wall at 0, +1 = the wall at the field size; 0 = no seat), and the robot's coordinate
     * on that axis with that side's bumper on it (NaN = no seat). (2026-12-18: was the side walls only.)
     */
    private final boolean seatAxisY;
    private final int seatWallSign;
    private final double seatContact;

    /** A planned side bumper at most this far (in) off a side wall seats on it (the routes plan 0). */
    static final double SEAT_WALL_NEAR_IN = 3.0;
    /** The robot's side counts as facing a wall when its side direction is this square to the wall (deg); a GARDEN pick-up this close to along the row is a sweep. */
    private static final double SEAT_SQUARE_DEG = 10.0;

    private StraightPickup(Pose2 pickUp, double standoffIn, Pose2 approachStart, boolean dwells, int wiggles, double wiggleBackIn) {
        this(pickUp, standoffIn, approachStart, dwells, wiggles, wiggleBackIn, false, false, 0, Double.NaN);
    }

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

    /** The pose {@code in} inches behind {@code p} along its heading, same heading. */
    public static Pose2 pointBehind(Pose2 p, double in) {
        return new Pose2(p.x - in * Math.cos(p.heading), p.y - in * Math.sin(p.heading), p.heading);
    }

    /**
     * The straight pick-up of a GARDEN or floor INTAKE with the robot's standoff (a GARDEN SWEEP: its own); null for a FLOWER (it has its
     * own, {@link FlowerCollectPlan}).
     */
    public static StraightPickup of(Step.Intake step) {
        return of(step, isSweep(step) ? BioBuzzConstants.Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN : BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
    }

    /**
     * True if this INTAKE is a GARDEN SWEEP: a GARDEN pick-up whose heading is within {@link #SEAT_SQUARE_DEG} of along the GARDEN row
     * (the row lies along the end wall, x for both alliances: heading 0 or 180).
     */
    public static boolean isSweep(Step.Intake step) {
        if (step.source() != IntakeSource.GARDEN || step.robotPose() == null) {
            return false;
        }
        return Math.abs(Math.cos(step.robotPose().heading)) >= Math.cos(Math.toRadians(SEAT_SQUARE_DEG));
    }

    /** As {@link #of(Step.Intake)} with another standoff (in). */
    public static StraightPickup of(Step.Intake step, double standoffIn) {
        if (step.source() == IntakeSource.FLOWER || step.robotPose() == null) {
            return null;
        }
        boolean garden = step.source() == IntakeSource.GARDEN;
        Pose2 p = step.robotPose();
        // GARDEN: the wall the robot seats on (the nearer one its left or right side faces, if near enough; never a floor pick-up):
        // a side wall for a straight-on pick-up, the end wall for a GARDEN SWEEP
        boolean axisY = false;
        int sign = 0;
        double contact = Double.NaN;
        if (garden && BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC > 0.0) {
            double best = Double.POSITIVE_INFINITY;
            for (int side = -1; side <= 1; side += 2) {
                // the robot's left (+1) or right (-1) direction, field frame: its x part faces a side wall, its y part an end wall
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

    /** True if this GARDEN pick-up slides onto a wall from the line-up before the drive in (false for a floor pick-up). */
    public boolean seats() {
        return seatWallSign != 0;
    }

    /** True if the seat wall is an end wall (the robot's y is reset there); false for a side wall (x) or no seat. */
    public boolean seatsOnEndWall() {
        return seats() && seatAxisY;
    }

    /** Robot strafe power sign toward the seat wall (strafe + = left): -1 = to the robot's right, +1 = to its left; 0 = no seat. */
    public int seatStrafeSign() {
        // the robot-left part of the field direction toward the wall: (seatWallSign, 0) or (0, seatWallSign)
        double left = seatAxisY ? seatWallSign * Math.cos(pickUp.heading) : -seatWallSign * Math.sin(pickUp.heading);
        return seatWallSign == 0 ? 0 : left < 0 ? -1 : 1;
    }

    /** {@code p} with the seat wall side's bumper on the wall: x (side wall) or y (end wall) moved, the rest kept. {@code p} itself if there is no seat. */
    public Pose2 onSeatWall(Pose2 p) {
        if (!seats()) {
            return p;
        }
        return seatAxisY ? new Pose2(p.x, seatContact, p.heading) : new Pose2(seatContact, p.y, p.heading);
    }

    /** {@code p} moved {@code in} inches toward the seat wall (along the seat axis only). {@code p} itself if there is no seat. */
    public Pose2 towardSeatWall(Pose2 p, double in) {
        if (!seats()) {
            return p;
        }
        return seatAxisY ? new Pose2(p.x, p.y + seatWallSign * in, p.heading) : new Pose2(p.x + seatWallSign * in, p.y, p.heading);
    }

    /** The same pick-up done the old way: it stands at the pick-up pose for the dwell, no wiggle (no route uses it for a GARDEN now). */
    public StraightPickup standing() {
        return dwells ? this : new StraightPickup(pickUp, standoffIn, approach.start(), true, 0, 0.0, sweep, seatAxisY, seatWallSign, seatContact);
    }

    /** The same pick-up, but the drive in starts where {@code p} stands on the line (for a robot that is already on it). */
    public StraightPickup startingAt(Pose2 p) {
        return new StraightPickup(pickUp, standoffIn, pointOnLine(p), dwells, wiggles, wiggleBackIn, sweep, seatAxisY, seatWallSign, seatContact);
    }

    /**
     * The same pick-up moved sideways onto a parallel line through {@code p}, drive in starting where {@code p} stands. For a robot that
     * stopped a little beside the line (a wall, or a small error the drive will not fix): it still drives in straight, never sideways.
     */
    public StraightPickup alongside(Pose2 p) {
        double left = lineUp.leftOf(p.x, p.y);   // + = robot is left of the line (in)
        double h = pickUp.heading;
        Pose2 moved = new Pose2(pickUp.x - left * Math.sin(h), pickUp.y + left * Math.cos(h), h);
        return new StraightPickup(moved, standoffIn, null, dwells, wiggles, wiggleBackIn, sweep, seatAxisY, seatWallSign, seatContact).startingAt(p);
    }

    /** How far (in) {@code p} is past the line-up pose toward the pick-up pose: 0 at the line-up, {@link #standoffIn} at the pick-up. */
    public double alongIn(Pose2 p) {
        return lineUp.forwardOf(p.x, p.y);
    }

    /** How far (in) {@code p} is beside the straight line in (either side). */
    public double offLineIn(Pose2 p) {
        return Math.abs(lineUp.leftOf(p.x, p.y));
    }

    /**
     * True if the robot at {@code p} is on the straight line in: between the line-up and pick-up poses (give or take {@code tolIn}),
     * at most {@code tolIn} beside it, and turned to the pick-up heading within {@code headingTolRad}.
     */
    public boolean onLine(Pose2 p, double tolIn, double headingTolRad) {
        double along = alongIn(p);
        return along >= -tolIn && along <= standoffIn + tolIn && offLineIn(p) <= tolIn
                && Angles.distance(p.heading, pickUp.heading) <= headingTolRad;
    }

    /** The point of the line (line-up to pick-up) nearest to {@code p}, with the pick-up heading. */
    public Pose2 pointOnLine(Pose2 p) {
        double along = Math.max(0.0, Math.min(standoffIn, alongIn(p)));
        return new Pose2(lineUp.x + along * Math.cos(pickUp.heading), lineUp.y + along * Math.sin(pickUp.heading), pickUp.heading);
    }
}
