package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;

/** The shovel AUTO left out in a FLOWER: held out from INIT until the robot has backed clear (stowing it there would hit the plate). */
final class AutoShovelHold {
    /** One loop never drives this far (in): more is a jump of the odometry. */
    static final double JUMP_IN = 6.0;

    private boolean active = PoseStore.shovelLeftOut(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC);
    // Odometry poses: where the back-out is measured from, and last loop's.
    private Pose2 start;
    private Pose2 last;

    boolean active() {
        return active;
    }

    /** At PLAY: the assist waits to stow. AUTO's saved pose names the FLOWER; without one only odometry tells when it is clear. */
    void startWaiting(FlowerAssist assist, PoseStore.Snapshot auto) {
        if (active) {
            assist.holdShovelFromAuto(auto != null && auto.pose != null ? assist.nearestFlower(auto.pose) : -1);
        }
    }

    /**
     * Once per loop. FlowerAssist ends the hold from the field pose; here odometry ends it after {@link #backOutIn} of driving. Without
     * Pedro, the FLOWER button takes the shovel over. Clears the PoseStore note, so a restarted TeleOp does not hold it out again.
     */
    void update(FlowerAssist assist, boolean hasDrive, Pose2 odom, boolean flowerHeld) {
        if (!active) {
            return;
        }
        if (!hasDrive) {
            active = !flowerHeld;
            if (!active) {
                assist.clearOfFlower();     // without Pedro no pose ever ends the wait to stow
            }
        } else {
            start = backOutStart(start, last, odom);
            if (odom != null) {
                last = odom;
            }
            if (odom != null && assist.state() == FlowerAssist.State.IDLE && odom.distanceTo(start) >= backOutIn()) {
                assist.clearOfFlower();
            }
            active = assist.waitingToStow();
        }
        if (!active) {
            PoseStore.clearShovelOut();
            ActionLog.log("shovel from AUTO: clear of the FLOWER");
        }
    }

    /** Distance back (in) that counts as clear without a field pose: enough from the deepest collect. */
    static double backOutIn() {
        return BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN
                + Math.max(0.0, BioBuzzConstants.Shovel.driveInMaxIn() - BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN);
    }

    /** Where the back-out is measured from: the first pose, and again after a jump (the first read after PLAY can be AUTO's old pose). */
    static Pose2 backOutStart(Pose2 start, Pose2 last, Pose2 odom) {
        if (odom != null && (start == null || (last != null && odom.distanceTo(last) > JUMP_IN))) {
            return odom;
        }
        return start;
    }
}
