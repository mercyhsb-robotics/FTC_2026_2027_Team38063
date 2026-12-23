package org.firstinspires.ftc.teamcode.logic.shooting;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;

/** What the camera has shown of the HIVE tags since the shoot button was pressed (G417: launch only into a cell that is UP). */
final class TagWatch {
    /** An other-alliance tag this close (deg) to where our cell's tags should be = the robot is aimed at the OTHER goal. */
    static final double OTHER_GOAL_AIM_MARGIN_DEG = 5.0;

    private final Alliance alliance;
    private final FieldModel field;
    private final HiveTracker tracker;
    private final AutoShootController.Config cfg;
    // TeleOp: the camera gave an image in this press.
    private boolean cameraWorked;
    private boolean sawUpCell;
    private double upCellSeenSec;
    private boolean sawOurTags;
    private boolean sawOtherGoal;
    // Standing at the pose without having seen the tags since when (s); NaN = not waiting.
    private double unseenSince;
    private int flips;
    // The camera works but showed no tags at all: the match-start belief is trusted (AUTO's first volley).
    private boolean blindTrusted;

    TagWatch(Alliance alliance, FieldModel field, HiveTracker tracker, AutoShootController.Config cfg) {
        this.alliance = alliance;
        this.field = field;
        this.tracker = tracker;
        this.cfg = cfg;
        reset();
    }

    /** A new press: forget everything. */
    void reset() {
        cameraWorked = false;
        sawUpCell = false;
        upCellSeenSec = Double.NEGATIVE_INFINITY;
        sawOurTags = false;
        sawOtherGoal = false;
        unseenSince = Double.NaN;
        flips = 0;
        blindTrusted = false;
    }

    /** Call once per loop while a press is running. {@code upCellInView}: this frame shows the UP cell we aim at. */
    void update(AutoShootController.Inputs in, CellSpec cell, boolean upCellInView) {
        cameraWorked |= cfg.fused && in.frame.usable();
        if (cell == null || !in.frame.usable() || !in.frame.newFrame) {
            return;
        }
        sawOurTags |= !in.views.isEmpty();
        boolean otherGoal = seesOtherGoal(in, cell);
        sawOtherGoal |= otherGoal;
        if ((otherGoal || !in.views.isEmpty()) && !tracker.confirmed()) {
            blindTrusted = false;           // tags showed up: the camera must confirm the cell now
        }
        if (upCellInView) {
            sawUpCell = true;
            upCellSeenSec = in.nowSec;
            unseenSince = Double.NaN;
        }
    }

    /** True if the camera must still confirm which cell is UP. TeleOp: in this press, the HIVE may have tipped unseen since the last one. */
    boolean unconfirmed() {
        boolean notThisPress = cfg.fused && !sawUpCell;
        return AutoShoot.REQUIRE_HIVE_CONFIRMATION && (notThisPress || !tracker.confirmed()) && !blindTrusted;
    }

    /** True if the camera has a say on the UP cell: it works now or (TeleOp) worked in this press, so one lost image never opens the gate. */
    boolean cameraDecides(AutoShootController.Inputs in) {
        return in.frame.usable() || cameraWorked;
    }

    /** True if the UP cell's tags were seen but have been gone too long: it may be tipping. */
    boolean tagsLost(double nowSec) {
        return sawUpCell && nowSec - upCellSeenSec >= AutoShoot.VISION_LOSS_PAUSE_SEC;
    }

    /** The target changed to the other cell: that one needs its own proof. */
    void newTarget() {
        blindTrusted = false;
        if (cfg.fused) {
            sawUpCell = false;
            upCellSeenSec = Double.NEGATIVE_INFINITY;
            unseenSince = Double.NaN;
        }
    }

    /** TeleOp: the robot drives to a spot again, so the "tags unseen" time starts over there. */
    void drivingAgain() {
        if (cfg.fused) {
            unseenSince = Double.NaN;
        }
    }

    /** Call while standing at the pose. True once the tags stayed unseen too long: the HIVE may be tipped the other way. */
    boolean unseenTooLong(AutoShootController.Inputs in) {
        if (!in.frame.usable() || sawUpCell || !unconfirmed()) {
            return false;
        }
        if (Double.isNaN(unseenSince)) {
            unseenSince = in.nowSec;
        }
        return in.nowSec - unseenSince >= AutoShoot.HIVE_UNSEEN_FLIP_SEC;
    }

    /** Trusts the match-start belief if no tag at all was seen and the belief never changed. False = it may not be trusted. */
    boolean trustStartBelief() {
        blindTrusted = !sawOurTags && !sawOtherGoal && tracker.changeCount() == 0;
        return blindTrusted;
    }

    /** Assumes the other cell is up, at most {@code maxFlips} times per press; false = no flip left. */
    boolean flip(int maxFlips) {
        if (flips >= maxFlips) {
            return false;
        }
        flips++;
        unseenSince = Double.NaN;
        tracker.flipBecauseUnseen();
        return true;
    }

    /** True if the camera saw the other alliance's goal and none of our tags. */
    boolean onlyOtherGoal() {
        return sawOtherGoal && !sawOurTags;
    }

    /** Extra status text while the camera works but has seen none of our tags; empty otherwise. */
    String note() {
        if (blindTrusted) {
            return " (camera sees no tags: start cell assumed up)";
        }
        return Double.isNaN(unseenSince) ? "" : unseenText();
    }

    String unseenText() {
        return onlyOtherGoal() ? " (camera sees the OTHER goal)" : " (camera sees no tags)";
    }

    /**
     * True if a tag of the OTHER alliance's HIVE is where our cell's tags should be (from the odometry pose): the robot stands on the
     * other alliance's start. The other alliance's cell seen off to the side does not count.
     */
    private boolean seesOtherGoal(AutoShootController.Inputs in, CellSpec cell) {
        Pose2 pose = in.pose;
        if (pose == null) {
            return false;
        }
        // bearings from the robot: our cell's middle, and half the width of its tag row
        double mid = Math.atan2(cell.tagRowY - pose.y, cell.axisX - pose.x) - pose.heading;
        double half = 0.0;
        for (int i = 0; i < cell.tagCount(); i++) {
            double tag = Math.atan2(cell.tagRowY - pose.y, cell.tagFieldX(i) - pose.x) - pose.heading;
            half = Math.max(half, Angles.distance(mid, tag));
        }
        half += Math.toRadians(OTHER_GOAL_AIM_MARGIN_DEG);
        for (TagObservation t : in.frame.tags) {
            CellSpec c = field.cellForTag(t.id);
            if (c != null && c.alliance != alliance && Angles.distance(mid, t.azimuthRad) <= half) {
                return true;
            }
        }
        return false;
    }
}
