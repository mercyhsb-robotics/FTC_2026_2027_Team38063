package org.firstinspires.ftc.teamcode.logic.run;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.HeadingCrossCheck;

/**
 * Checks the Pinpoint every loop. A dead Pinpoint keeps its last pose, so a move would never arrive and the robot would push at full
 * speed: the run then stops for good.
 */
final class OdometryWatch {
    private final RouteExecutor run;
    private final HeadingCrossCheck crossCheck =
            new HeadingCrossCheck(Run.HEADING_CROSS_CHECK_DEG, Run.HEADING_CROSS_CHECK_LOOPS, Run.HEADING_CROSS_CHECK_IMU_JUMP_DEG);
    private boolean crossCheckNoteLogged;
    /** Which of the last loops were faults (a ring), and how many. */
    private final boolean[] window = new boolean[Run.ODOMETRY_FAULT_WINDOW_LOOPS];
    private int windowNext;
    private int windowFaults;
    /** Loops in a row without a READY Pinpoint. */
    private int faultsInARow;
    /** True once the odometry showed the start pose after START. */
    boolean startPoseSeen;
    /** True once it failed: zero drive power from then on, and no pose for the TeleOp. */
    boolean failed;

    OdometryWatch(RouteExecutor run) {
        this.run = run;
    }

    /** True if the last loop was not READY. */
    boolean faultedNow() {
        return faultsInARow > 0;
    }

    private void count(boolean faulted) {
        faultsInARow = faulted ? faultsInARow + 1 : 0;
    }

    /** Checks this loop; returns why the run must stop, or null. */
    String check(String fault, double sinceStartSec) {
        count(!fault.isEmpty());
        String why = startPoseSeen ? faultWhileRunning(fault) : waitForStartPose(fault, sinceStartSec);
        failed |= why != null;
        return why;
    }

    /** The run has already stopped: a fault that lasts means the stop pose cannot be held either. */
    void checkAfterStop(String fault) {
        count(!fault.isEmpty());
        failed |= faultsInARow >= Run.ODOMETRY_FAULT_LOOPS;
    }

    /** One bad read now and then is normal. */
    private String faultWhileRunning(String fault) {
        if (faultsInARow >= Run.ODOMETRY_FAULT_LOOPS) {
            return String.format(Locale.ROOT, "the odometry reports a fault (%s) for %d loops in a row: check the Pinpoint I2C and pod cables",
                    fault, faultsInARow);
        }
        if (run.cfg.odometryFaultWindowMax > 0 && faultsInWindow(!fault.isEmpty()) >= run.cfg.odometryFaultWindowMax) {
            return String.format(Locale.ROOT, "the odometry reports a fault in %d of the last %d loops (last: %s): check the Pinpoint I2C and pod cables",
                    windowFaults, window.length, fault.isEmpty() ? "READY" : fault);
        }
        if (fault.isEmpty() && headingsDisagree()) {
            return String.format(Locale.ROOT, "the Pinpoint heading and the hub IMU disagree by %.0f deg: the Pinpoint gyro drifts"
                    + " (moved while it zeroed?) or it restarted; keep hands off after INIT and check the Pinpoint cable",
                    Math.toDegrees(Math.abs(crossCheck.lastDiffRad())));
        }
        return null;
    }

    /** Only a clean read may confirm the start pose; until then the robot gets zero power. */
    private String waitForStartPose(String fault, double sinceStartSec) {
        Pose2 start = run.route.startPose();
        startPoseSeen = fault.isEmpty() && run.pose.distanceTo(start) <= Run.START_POSE_TOL_IN
                && Angles.distance(run.pose.heading, start.heading) <= Math.toRadians(Run.START_POSE_TOL_DEG);
        if (startPoseSeen || sinceStartSec <= Run.START_POSE_CONFIRM_SEC) {
            return null;
        }
        return "the odometry never showed the start pose " + start + " (it says " + run.pose
                + (fault.isEmpty() ? "" : ", " + fault) + "): the Pinpoint did not take it, check its I2C cable";
    }

    private boolean headingsDisagree() {
        boolean disagree = crossCheck.update(run.pose.heading, run.cur.imuYawRad);
        if (!crossCheck.note().isEmpty() && !crossCheckNoteLogged) {
            crossCheckNoteLogged = true;
            run.event(crossCheck.note());
        }
        return disagree;
    }

    private int faultsInWindow(boolean faulted) {
        windowFaults += (faulted ? 1 : 0) - (window[windowNext] ? 1 : 0);
        window[windowNext] = faulted;
        windowNext = (windowNext + 1) % window.length;
        return windowFaults;
    }
}
