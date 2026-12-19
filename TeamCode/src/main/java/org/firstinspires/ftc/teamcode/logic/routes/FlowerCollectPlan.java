package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A FLOWER COLLECT in AUTO, the same as the TeleOp assist: the robot stands CENTERED on the FLOWER, front (the intake) toward it,
 * {@code Shovel.COLLECT_STANDOFF_IN} from the plate ({@link #spot}); the shovel goes out there, standing still; it drives straight in
 * slowly until it stalls or {@code COLLECT_DRIVE_IN_MAX_IN} ({@link #collected}: where it comes to rest; the power is cut
 * {@code COLLECT_ROLL_ALLOWANCE_IN} short of it and the robot rolls the rest); waits {@code COLLECT_SEC} with the intake on; wiggles
 * {@code COLLECT_WIGGLE_COUNT} times ({@code COLLECT_WIGGLE_IN} back and in again, {@link #wiggleBack}); backs straight out until the
 * front is {@code CLEAR_BEFORE_STOW_IN} from the plate ({@link #clear}); there, shovel still out, the side-to-side wiggle
 * ({@link #sideWiggleIn} left, right, back to center); then the shovel stows. The robot must
 * come EMPTY (G407: a FLOWER holds 4). Used by {@link RouteAnalysis}, the validator and the runner.
 */
public final class FlowerCollectPlan {
    /** Index of the FLOWER (position in {@code FieldGeometry.FLOWER_CENTERS_IN}). */
    public final int flower;
    /** Where the robot stands while the shovel goes out (and where the move to the FLOWER ends). */
    public final Pose2 spot;
    /** The planned end of the drive in: the spot moved {@link #driveInIn} toward the FLOWER. The robot waits here with the intake on. */
    public final Pose2 collected;
    /** The end of the back-out: the shovel stows here. The INTAKE step ends here. */
    public final Pose2 clear;
    /** Front edge to plate edge at the spot, the longest drive in, and front edge to plate edge where the shovel may stow (in). */
    public final double standoffIn;
    public final double driveInIn;
    public final double clearIn;
    /** The wiggle after the wait: back this far (in) and in again. 0 = none. */
    public final double wiggleIn;
    /** After the back-out, shovel out: strafe this far (in) left, then right, then back to center at {@link #clear}. 0 = none. */
    public final double sideWiggleIn;
    /** The straight drive in (spot to collected) and the straight back-out (collected to clear), shovel out on both. */
    public final DrivePath driveIn;
    public final DrivePath backOut;
    /** One half of the wiggle (collected to {@link #wiggleIn} further out); the robot drives it out and back in. Null if no wiggle. */
    public final DrivePath wiggleBack;
    /**
     * True if the shovel stows standing at {@link #clear} before the next step starts (Shovel.extendSec() more in the plan): swinging in
     * while the next leg starts would reach into a wall, the HIVE or another FLOWER, or within Shovel.WALL_GUARD_MARGIN_IN of one
     * ({@link ShovelClearance#stowFirst}). Today route 12 needs it (both shovels), and routes 3, 7 and 8 with V2; set by {@link RouteAnalysis}
     * from the next leg.
     */
    public final boolean stowFirst;

    private FlowerCollectPlan(AllianceField field, int flower, double frontExtentIn, double standoffIn, double driveInIn, double clearIn,
                              double wiggleIn, double sideWiggleIn) {
        double plateEdge = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
        this.flower = flower;
        this.standoffIn = standoffIn;
        this.driveInIn = driveInIn;
        this.clearIn = clearIn;
        this.wiggleIn = wiggleIn;
        this.sideWiggleIn = sideWiggleIn;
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

    /** This collect with the shovel stowed at {@link #clear} before the next step if {@code stowFirst} (see {@link #stowFirst}). */
    public FlowerCollectPlan withStowFirst(boolean stowFirst) {
        return stowFirst == this.stowFirst ? this : new FlowerCollectPlan(this, stowFirst);
    }

    /** The collect at FLOWER {@code flower} with the real robot's numbers (Robot.FRONT_EXTENT_IN, Shovel.*, the shovel on the robot). */
    public static FlowerCollectPlan plan(AllianceField field, int flower) {
        return plan(field, flower, BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, BioBuzzConstants.Shovel.driveInMaxIn(),
                BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN);
    }

    /** As {@link #plan(AllianceField, int)} with other distances (in): tests use it for a collect that is NOT the real one. */
    public static FlowerCollectPlan plan(AllianceField field, int flower, double standoffIn, double driveInIn, double clearIn) {
        return new FlowerCollectPlan(field, flower, BioBuzzConstants.Robot.FRONT_EXTENT_IN, standoffIn, driveInIn, clearIn,
                BioBuzzConstants.Shovel.wiggleIn(), BioBuzzConstants.Shovel.sideWiggleIn());
    }

    /** The collect an INTAKE step makes, or null if it is not from a FLOWER or no FLOWER is near its target (the validator warns). */
    public static FlowerCollectPlan of(Step.Intake step, AllianceField field) {
        if (step.source() != IntakeSource.FLOWER) {
            return null;
        }
        int f = field.nearestFlower(step.target());
        return f < 0 ? null : plan(field, f);
    }

    /** One short line for lists, e.g. "FLOWER 2: shovel out 6.0 in from the plate, in 6.0 in, out until 6.0 in". */
    public String describe() {
        return String.format(Locale.ROOT, "FLOWER %d: shovel out %.1f in from the plate, in %.1f in, out until %.1f in", flower + 1, standoffIn,
                driveInIn, clearIn);
    }
}
