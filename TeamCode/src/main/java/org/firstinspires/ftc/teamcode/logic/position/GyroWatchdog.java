package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning.HeadingSource;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/** Compares the turns of the Pinpoint and the hub IMU for {@link FieldPoseEstimator}, and follows the IMU when the settings say so. */
final class GyroWatchdog {
    private final FieldPoseEstimator.Config cfg;
    private double prevImu = Double.NaN;
    private double prevOdomHeading = Double.NaN;
    /** Total turn of each gyro since the IMU appeared (rad). */
    private double imuTurn;
    private double odomTurn;
    /** {time (s), IMU turn, odometry turn} over the last imuWindowSec, oldest first. */
    private final List<double[]> window = new ArrayList<double[]>();
    private boolean imuValid;
    private boolean disagreed;
    /** The IMU turned the other way from the Pinpoint (wrong mount setting?): AUTO never follows it then. */
    private boolean imuWrongWay;

    GyroWatchdog(FieldPoseEstimator.Config cfg) {
        this.cfg = cfg;
    }

    /** True once the gyros have disagreed this run (stays true). */
    boolean disagreed() {
        return disagreed;
    }

    /** True when the heading follows the hub IMU: HUB_IMU, or AUTO after the gyros disagreed. */
    boolean followsImu() {
        return imuValid && (cfg.headingSource == HeadingSource.HUB_IMU
                || (cfg.headingSource == HeadingSource.AUTO && disagreed && !imuWrongWay));
    }

    /** Call every loop (rad, rad/s; {@code imuYaw} NaN = not read). Returns the turn (rad) to add to the odometry heading; NaN = none. */
    double update(double nowSec, double odomHeading, double imuYaw, double omegaRadS) {
        imuValid = !Double.isNaN(imuYaw) && !Double.isInfinite(imuYaw);
        if (!imuValid) {
            prevImu = Double.NaN;      // the comparison starts over when the IMU is back
            return Double.NaN;
        }
        if (Double.isNaN(prevImu)) {
            prevImu = imuYaw;
            prevOdomHeading = odomHeading;
            imuTurn = 0.0;
            odomTurn = 0.0;
            window.clear();
            window.add(new double[]{nowSec, 0.0, 0.0});
            return Double.NaN;
        }
        double dImu = Angles.error(prevImu, imuYaw);
        double dOdom = Angles.error(prevOdomHeading, odomHeading);
        prevImu = imuYaw;
        prevOdomHeading = odomHeading;
        imuTurn += dImu;
        odomTurn += dOdom;
        window.add(new double[]{nowSec, imuTurn, odomTurn});
        while (window.size() > 1 && window.get(0)[0] < nowSec - cfg.imuWindowSec) {
            window.remove(0);
        }
        double imuWin = imuTurn - window.get(0)[1];
        double odomWin = odomTurn - window.get(0)[2];
        double diff = imuWin - odomWin;

        boolean wasFollowing = followsImu();
        // The limit grows with the turn, as a gyro's scale error does. Fast spins are not compared: the gyros are read at different times.
        double limit = Math.toRadians(cfg.imuDisagreeDeg) + cfg.imuDisagreePct / 100.0 * Math.abs(odomWin);
        boolean slow = Math.abs(omegaRadS) <= Math.toRadians(cfg.cameraMaxOmegaDegS);
        if (slow && Math.abs(diff) > limit) {
            disagreed = true;
            // Both turned a real amount (over a quarter of the gap), opposite ways: the IMU is wrong.
            if (imuWin * odomWin < 0.0 && 4 * Math.min(Math.abs(imuWin), Math.abs(odomWin)) > Math.abs(diff)) {
                imuWrongWay = true;
            }
        }
        if (!followsImu()) {
            return Double.NaN;
        }
        // Just switched to the IMU: also take back what the Pinpoint got wrong within the window.
        return wasFollowing ? dImu - dOdom : diff;
    }
}
