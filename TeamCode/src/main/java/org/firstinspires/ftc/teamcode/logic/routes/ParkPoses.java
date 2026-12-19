package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The LOADING ZONE parks every general auto uses (RED frame). The LOW parks sit at the zone's HIVE end ({@link ParkSide#RIGHT}): 6.5 in
 * overlap (PARK needs 3), the robot's nearest edge {@link #WALL_GAP_IN} (2.0 in) off the red wall (LEAVE needs 1.5), so 16 in of zone
 * length stays free at the corner end for the partner. {@link #at} gives the same park at the corner end ({@link ParkSide#LEFT}): the LOW
 * pose mirrored in the zone's middle. Every x is worked out from the gap and the robot's extents, so a new measurement keeps the gap.
 */
public final class ParkPoses {
    /** How far (in) the parked robot reaches into the zone from its end. */
    static final double ZONE_OVERLAP_IN = 6.5;
    /**
     * Gap (in) from the robot's nearest edge to the red wall at every AUTO park, the team routes too (user 2026-12-18: 2.0, was about
     * 3.8 in from hard-coded x values that drifted with each new robot measurement). At least Checker.LEAVE_WALL_MARGIN_IN (1.5, QA21:
     * touching a wall at the end of AUTO loses LEAVE).
     */
    static final double WALL_GAP_IN = 2.0;
    /** Robot y (in) of both parks: the robot's side edge is {@link #ZONE_OVERLAP_IN} past the zone's audience end. */
    private static final double LOW_Y = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN + ZONE_OVERLAP_IN;

    /** Facing +x (the front toward the field), the back bumper {@link #WALL_GAP_IN} off the red wall (x 10.228 = 2.0 + 8.228 rear). */
    public static final Pose2 LOW_FACING_FIELD = Pose2.ofDegrees(WALL_GAP_IN + BioBuzzConstants.Robot.REAR_EXTENT_IN, LOW_Y, 0.0);
    /** Facing the red wall (front first), the wedge tips {@link #WALL_GAP_IN} off it (x 10.639 = 2.0 + 8.639 front). */
    public static final Pose2 LOW_FACING_WALL = Pose2.ofDegrees(WALL_GAP_IN + BioBuzzConstants.Robot.FRONT_EXTENT_IN, LOW_Y, 180.0);
    /**
     * Robot x (in) of a park turned side-on to the red wall (heading 90 or -90, the team routes WATER BEARS and M&Ms): the side bumper
     * {@link #WALL_GAP_IN} off the wall (x 10.996 = 2.0 + 8.996). The robot is as wide left as right, so either side may face the wall.
     */
    public static final double SIDE_ON_X = WALL_GAP_IN + BioBuzzConstants.Robot.LEFT_EXTENT_IN;

    private ParkPoses() {
    }

    /**
     * A LOW park moved to the chosen end of the zone: RIGHT keeps it, LEFT mirrors it in the zone's middle line (same x, same overlap
     * and wall gap; the heading mirrors too, so facing the field or the wall stays). The robot is as wide left as right, so it fits.
     */
    public static Pose2 at(ParkSide side, Pose2 low) {
        if (side == ParkSide.RIGHT) {
            return low;
        }
        double mirroredY = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - low.y;
        return Pose2.ofDegrees(low.x, mirroredY, -low.headingDegrees());
    }
}
