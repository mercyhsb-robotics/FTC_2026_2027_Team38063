package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.List;

/**
 * TeleOp: the side of the HIVE to give {@link HiveTracker#update}. The tracker guesses a tip when our tags vanish while the robot
 * stands on the UP side. In TeleOp the driver often turns the camera away on that side, which is not a tip, so the guess is only
 * allowed while auto-aim aims at the cell (ALIGN or FEED), the field pose is known, and the camera saw our tags during this aim.
 * Otherwise the side opposite the UP cell is given, which switches the guess off (the camera still reads UP / DOWN itself).
 */
public final class TeleOpTipGate {
    // True once the camera saw our tags during the current aim (ALIGN or FEED in a row).
    private boolean seenThisAim;

    /**
     * Call once per loop, before {@link HiveTracker#update}. {@code fieldPose} null = not known; {@code state} = the auto-aim state
     * of the previous loop; {@code views} = this frame's clusters of our HIVE.
     */
    public Side side(HiveTracker tracker, FieldModel field, Pose2 fieldPose, AutoShootController.State state,
                     VisionFrame frame, List<ClusterView> views) {
        boolean aiming = state == AutoShootController.State.ALIGN || state == AutoShootController.State.FEED;
        if (!aiming) {
            seenThisAim = false;
        } else if (frame.usable() && frame.newFrame && !views.isEmpty()) {
            seenThisAim = true;
        }
        if (fieldPose != null && aiming && seenThisAim) {
            return HiveTracker.sideOf(fieldPose, field);
        }
        return tracker.upSide().opposite();
    }
}
