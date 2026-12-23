package org.firstinspires.ftc.teamcode.opmodes.teleop;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;
import org.firstinspires.ftc.teamcode.logic.position.OdometryFix;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * BioBuzzRobot's field position: the estimator (odometry, both gyros, HIVE tags), Kinetic's pose filter next to it for the hub log
 * (PoseCmp), and the AprilTag reset while standing to shoot. The Pinpoint itself is never written.
 */
final class TeleOpPosition {
    final FieldPoseEstimator estimator;
    private final KineticShadow shadow;
    private final OdometryFix tagReset;
    // The reset runs once per auto-score press.
    private boolean tagResetDone;
    // Both filters' poses before this loop's camera image, and when the robot first stood still for this reset (null = unknown).
    private Pose2 curBefore;
    private Pose2 shadowBefore;
    private Pose2 curAtStill;
    private Pose2 shadowAtStill;

    TeleOpPosition(FieldModel field) {
        estimator = new FieldPoseEstimator(field, new TagPoseSolver(field, TagPoseSolver.Config.fromConstants()),
                FieldPoseEstimator.Config.fromConstants());
        tagReset = new OdometryFix(field);
        shadow = KineticFusedPose.shadow(field);
        // id: tells runs apart in the log
        shadow.note("MODE where=teleop filter=" + AutoAimSettings.Positioning.POSE_FILTER + " id=" + System.currentTimeMillis());
    }

    /** PLAY with a chosen start pose: a first guess only, the camera replaces it. */
    void start(Pose2 start, Pose2 odomStart) {
        estimator.seedStart(start, odomStart);
        shadow.startWhenOdometryShows(start, odomStart, false, "start pose");   // the Pinpoint may show it a loop late
    }

    /** The driver's heading reset: the robot faces {@code headingRad} on the field now. */
    void setHeading(double headingRad, Pose2 odom) {
        estimator.setHeading(headingRad, odom);
        shadow.setHeading(headingRad);
    }

    /** One loop: odometry, hub IMU yaw (rad, NaN = not read) and the camera image. */
    void update(double now, Pose2 odom, PedroDrive drive, double imuYaw, VisionFrame frame) {
        curBefore = estimator.poseKnown() ? estimator.toField(odom) : null;
        shadowBefore = shadow.pose();
        estimator.update(now, odom, drive.speedInPerSec(), drive.omegaRadPerSec(), imuYaw, frame);
        try {
            shadow.followGyro(estimator.gyroTurnTotal());
            shadow.update(now, odom, drive.speedInPerSec(), drive.omegaRadPerSec(), frame, curBefore);
            if (kineticSteers()) {
                estimator.followPose(shadow.pose(), odom, now, shadow.acceptedAt(now));
            }
            for (String line : shadow.drainLines()) {
                ActionLog.poseCompare(line);
            }
            shadow.send();
        } catch (RuntimeException e) {
            ActionLog.log("Kinetic shadow failed: " + e);   // never stop the TeleOp for the comparison
        }
    }

    /** True if the field pose follows Kinetic's filter (POSE_FILTER = KINETIC). */
    private boolean kineticSteers() {
        return AutoAimSettings.Positioning.POSE_FILTER == AutoAimSettings.Positioning.PoseFilter.KINETIC && shadow.started();
    }

    /**
     * While auto-score has the robot standing still in ALIGN, once per press: the field position is reset to where the AprilTags put it
     * (Auto.ODOMETRY_FIX_*, as in AUTO). Not in FEED: a moved pose would look like a push and close the gate.
     *
     * @param mayReset Pinpoint READY, no assist holds a frozen correction, and auto-score holds no planned spot
     */
    void resetWhileShooting(double now, AutoShootController.State state, boolean mayReset, Pose2 odom, PedroDrive drive, VisionFrame frame) {
        if (state != AutoShootController.State.ALIGN) {
            tagResetDone = false;
            notStill();
            return;
        }
        if (tagResetDone || odom == null || BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN <= 0.0 || !estimator.poseKnown() || !mayReset) {
            return;
        }
        if (!(Math.abs(drive.speedInPerSec()) <= BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_IN_S)
                || !(Math.abs(drive.omegaRadPerSec()) <= Math.toRadians(BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_DEG_S))) {
            notStill();
            return;
        }
        Pose2 before = estimator.fieldPose();
        if (curAtStill == null) {
            curAtStill = curBefore;
            shadowAtStill = shadowBefore;
        }
        Pose2 camera = tagReset.add(frame, before);
        if (camera == null) {
            return;
        }
        tagResetDone = true;
        double moved = camera.distanceTo(before);
        boolean tooFar = moved > BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN;
        boolean kinetic = kineticSteers();
        String applied = tooFar ? "skipped-too-far" : kinetic ? "skipped-kinetic" : "camera";
        shadow.note(String.format(Locale.ROOT, "RESET where=teleop filter=%s applied=%s moved=%.2f cam=%s cur=%s shadow=%s curAtStill=%s shadowAtStill=%s",
                AutoAimSettings.Positioning.POSE_FILTER, applied, moved, KineticShadow.fmt(camera), KineticShadow.fmt(before),
                KineticShadow.fmt(shadow.pose()), KineticShadow.fmt(curAtStill), KineticShadow.fmt(shadowAtStill)));
        if (tooFar) {
            ActionLog.log(String.format(Locale.ROOT, "AprilTag reset skipped: %.1f in from the pose (too far)", moved));
        } else if (!kinetic) {            // Kinetic's filter already took these images
            estimator.snapPosition(camera, odom, now);
            ActionLog.log(String.format(Locale.ROOT, "AprilTag reset while shooting: moved %.1f in (x %+.1f, y %+.1f)", moved,
                    camera.x - before.x, camera.y - before.y));
        }
    }

    private void notStill() {
        tagReset.reset();
        curAtStill = null;
    }

    /**
     * The field pose and speed on the dashboard. Odometry measures speed in its own frame, so it is turned by the same angle as the
     * pose. Drawn as a tag fix only if a camera image was used just now.
     */
    void sendToDashboard(Pose2 fieldPose, Pose2 odom, PedroDrive drive, double now) {
        DashboardHooks.send(() -> {
            double turn = fieldPose.heading - odom.heading;
            double cos = Math.cos(turn);
            double sin = Math.sin(turn);
            double vx = drive.vxInPerSec();
            double vy = drive.vyInPerSec();
            int tags = DashboardHooks.tagsUsed(estimator.lastTagCount(), estimator.secondsSinceCamera(now));
            DashboardHooks.pose(fieldPose, cos * vx - sin * vy, sin * vx + cos * vy, drive.omegaRadPerSec(), tags);
        });
    }
}
