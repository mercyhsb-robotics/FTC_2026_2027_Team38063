package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.OdomTargets;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Park assist with {@link OdomTargets}, a perfect follower, and a camera that moves the odometry-to-field correction T while the
 * robot drives: the robot must still end PARKED within the arrive tolerance, not time out a little short of the spot.
 */
public class ParkShiftingCorrectionTest {
    private static final double DT = 0.02;
    private static final double SPEED_IN_S = 30.0;

    /** Field pose of an odometry pose under correction t = {tx, ty, theta}. */
    private static Pose2 toField(Pose2 odom, double[] t) {
        double c = Math.cos(t[2]);
        double s = Math.sin(t[2]);
        return new Pose2(c * odom.x - s * odom.y + t[0], s * odom.x + c * odom.y + t[1], Angles.normalize(odom.heading + t[2]));
    }

    private static ParkAssist.Inputs inputs(double nowSec, boolean held, Pose2 pose, double speedInS) {
        ParkAssist.Inputs in = new ParkAssist.Inputs();
        in.nowSec = nowSec;
        in.parkHeld = held;
        in.pose = pose;
        in.speedInS = speedInS;
        in.poseTrusted = true;
        in.stickMagnitude = 0.0;
        return in;
    }

    /**
     * Drives park assist from field (40, 60, 90 deg) with T moved by {@code shiftIn} (in) and turned {@code turnDeg} (deg, about the
     * robot) one second into the drive. Returns the field distance (in) from the robot to the park spot at the end; fails if park assist
     * did not end PARKED.
     */
    private double drive(double shiftIn, double turnDeg) {
        FieldModel field = new FieldModel();
        ShotTable table = ShotTable.fromConstants();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(table));
        ParkAssist park = new ParkAssist(Alliance.RED, field, planner, ParkAssist.Config.fromConstants());
        OdomTargets targets = OdomTargets.fromConstants();

        double[] t = {0.0, 0.0, 0.0};
        Pose2 odom = Pose2.ofDegrees(40.0, 60.0, 90.0);
        double now = 0.0;
        double speed = 0.0;
        boolean shifted = false;
        Pose2 spot = null;
        ParkAssist.Outputs out = park.update(inputs(now, false, toField(odom, t), 0.0));
        for (int i = 0; i < 1500 && out.state != ParkAssist.State.PARKED; i++) {
            now += DT;
            if (targets.routeShifted(t)) {
                park.replan();
            }
            out = park.update(inputs(now, true, toField(odom, t), speed));
            if (park.plan() != null) {
                spot = park.plan().pose;
            }
            AutoShootController.Outputs cmd = targets.convert(out.toDriveCommand(), t);
            if (cmd.holdPose != null) {
                double dx = cmd.holdPose.x - odom.x;
                double dy = cmd.holdPose.y - odom.y;
                double d = Math.hypot(dx, dy);
                double step = Math.min(d, SPEED_IN_S * DT);
                speed = step / DT;
                odom = d < 1e-9 ? new Pose2(odom.x, odom.y, cmd.holdPose.heading)
                        : new Pose2(odom.x + dx / d * step, odom.y + dy / d * step, cmd.holdPose.heading);
            }
            if (!shifted && now >= 1.0) {
                shifted = true;
                // The camera moves T and keeps the robot's field position under the turn, then translates.
                Pose2 robotField = toField(odom, t);
                double theta = t[2] + Math.toRadians(turnDeg);
                double c = Math.cos(theta);
                double s = Math.sin(theta);
                t = new double[]{robotField.x - (c * odom.x - s * odom.y) + shiftIn, robotField.y - (s * odom.x + c * odom.y), theta};
            }
        }
        assertEquals("shift " + shiftIn + " in, turn " + turnDeg + " deg: " + out.fault, ParkAssist.State.PARKED, out.state);
        return toField(odom, t).distanceTo(spot);
    }

    /**
     * Situation: the correction moves 0 to 3.5 in (under and over the 3 in route limit) one second into a park drive.
     * Expected: every case ends PARKED within the arrive tolerance, never in a TIMEOUT fault short of the spot.
     */
    @Test
    public void aCorrectionShiftMidDriveStillEndsParked() {
        for (double shift : new double[]{0.0, 1.0, 1.9, 2.3, 2.5, 2.9, 3.5}) {
            double err = drive(shift, 0.0);
            assertTrue("shift " + shift + " in: ends " + err + " in from the spot", err <= AutoAimSettings.Park.ARRIVE_IN);
        }
    }

    /** Situation: the correction turns 2.5 deg about the robot mid-drive. Expected: PARKED within the arrive tolerance. */
    @Test
    public void aCorrectionTurnMidDriveStillEndsParked() {
        double err = drive(0.0, 2.5);
        assertTrue("ends " + err + " in from the spot", err <= AutoAimSettings.Park.ARRIVE_IN);
    }
}
