package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A FLOWER collect in AUTO (same as the TeleOp assist): stand centered at {@link #spot}, shovel
 * out, drive straight in, wait, wiggle, back out to {@link #clear}, side wiggle, stow. The robot
 * must come EMPTY (G407).
 */
public final class FlowerCollectPlan {
    /** Index in {@code FieldGeometry.FLOWER_CENTERS_IN}. */
    public final int flower;
    /** Where the shovel goes out. */
    public final Pose2 spot;
    /** Planned end of the drive in. */
    public final Pose2 collected;
    /** End of the back-out: the shovel stows and the step ends. */
    public final Pose2 clear;
    /**
     * Front edge to plate edge at the spot, longest drive in, and front edge to plate edge where
     * the shovel may stow (in).
     */
    public final double standoffIn;
    public final double driveInIn;
    public final double clearIn;
    /** Wiggle after the wait: back this far (in) and in again; 0 = none. */
    public final double wiggleIn;
    /** Side-to-side strafe (in) after the back-out; 0 = none. */
    public final double sideWiggleIn;
    /** Shovel out on both. */
    public final DrivePath driveIn;
    public final DrivePath backOut;
    /** Null if no wiggle. */
    public final DrivePath wiggleBack;
    /**
     * True if the shovel must stow standing at {@link #clear} because swinging in during the next
     * leg would hit something.
     */
    public final boolean stowFirst;

    private FlowerCollectPlan(AllianceField field, int flower) {
        double plateEdge = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
        double frontExtentIn = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        this.flower = flower;
        this.standoffIn = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
        this.driveInIn = BioBuzzConstants.Shovel.driveInMaxIn();
        this.clearIn = BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN;
        this.wiggleIn = BioBuzzConstants.Shovel.wiggleIn();
        this.sideWiggleIn = BioBuzzConstants.Shovel.sideWiggleIn();
        this.spot = FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, standoffIn);
        this.collected = FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, standoffIn - driveInIn);
        this.clear = FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, clearIn);
        this.driveIn = DrivePath.straight(spot, collected);
        this.backOut = DrivePath.straight(collected, clear);
        this.wiggleBack = wiggleIn > 0.0
                ? DrivePath.straight(collected, FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, standoffIn - driveInIn + wiggleIn))
                : null;
        this.stowFirst = false;
    }

    /** A copy of {@code o} with {@link #stowFirst} set. */
    private FlowerCollectPlan(FlowerCollectPlan o, boolean stowFirst) {
        this.flower = o.flower;
        this.spot = o.spot;
        this.collected = o.collected;
        this.clear = o.clear;
        this.standoffIn = o.standoffIn;
        this.driveInIn = o.driveInIn;
        this.clearIn = o.clearIn;
        this.wiggleIn = o.wiggleIn;
        this.sideWiggleIn = o.sideWiggleIn;
        this.driveIn = o.driveIn;
        this.backOut = o.backOut;
        this.wiggleBack = o.wiggleBack;
        this.stowFirst = stowFirst;
    }

    public FlowerCollectPlan withStowFirst(boolean stowFirst) {
        return stowFirst == this.stowFirst ? this : new FlowerCollectPlan(this, stowFirst);
    }

    public static FlowerCollectPlan plan(AllianceField field, int flower) {
        return new FlowerCollectPlan(field, flower);
    }
}
