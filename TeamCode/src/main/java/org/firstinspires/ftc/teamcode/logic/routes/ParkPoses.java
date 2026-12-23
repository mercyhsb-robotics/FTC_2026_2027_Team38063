package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * LOADING ZONE parks of the general autos (RED frame), at the zone's HIVE end; {@link #at} gives
 * the corner end.
 */
public final class ParkPoses {
    /** How far (in) the parked robot reaches into the zone. */
    static final double ZONE_OVERLAP_IN = 6.5;
    /**
     * Gap (in) from the robot to the red wall at every AUTO park; at least
     * Checker.LEAVE_WALL_MARGIN_IN (QA21).
     */
    static final double WALL_GAP_IN = 2.0;
    private static final double LOW_Y = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN + ZONE_OVERLAP_IN;

    /** Front toward the field. */
    public static final Pose2 LOW_FACING_FIELD = Pose2.ofDegrees(WALL_GAP_IN + BioBuzzConstants.Robot.REAR_EXTENT_IN, LOW_Y, 0.0);
    /** Front toward the red wall. */
    public static final Pose2 LOW_FACING_WALL = Pose2.ofDegrees(WALL_GAP_IN + BioBuzzConstants.Robot.FRONT_EXTENT_IN, LOW_Y, 180.0);
    /** Robot x (in) of a park side-on to the wall (heading 90 or -90, WATER BEARS and M&Ms). */
    public static final double SIDE_ON_X = WALL_GAP_IN + BioBuzzConstants.Robot.LEFT_EXTENT_IN;

    private ParkPoses() {
    }

    /** A LOW park at the chosen end: LEFT mirrors it in the zone's middle line. */
    public static Pose2 at(ParkSide side, Pose2 low) {
        if (side == ParkSide.RIGHT) {
            return low;
        }
        double mirroredY = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - low.y;
        return Pose2.ofDegrees(low.x, mirroredY, -low.headingDegrees());
    }
}
