package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/** The Control Hub's IMU, a second gyro next to the Pinpoint's. Never throws: a missing or failed IMU reads NaN. */
public final class HubImu {
    private final IMU imu;
    private final boolean ok;
    private final String note;

    public HubImu(HardwareMap hardwareMap) {
        IMU found = null;
        boolean started = false;
        String why;
        try {
            found = hardwareMap.tryGet(IMU.class, HardwareNames.IMU);
            if (found == null) {
                why = "no \"" + HardwareNames.IMU + "\" in the robot configuration";
            } else {
                RevHubOrientationOnRobot mount = new RevHubOrientationOnRobot(
                        MecanumDrive.logoDirection(HardwareNames.HUB_LOGO_FACING),
                        MecanumDrive.usbDirection(HardwareNames.HUB_USB_FACING));
                // returns false (no throw) if the IMU firmware is not running
                started = found.initialize(new IMU.Parameters(mount));
                why = started ? "hub IMU ok" : "hub IMU did not start";
            }
        } catch (RuntimeException e) {
            why = "hub IMU failed: " + e.getMessage();
        }
        this.imu = found;
        this.ok = started;
        this.note = why;
    }

    public boolean ok() {
        return ok;
    }

    /** Ok, or why there is no IMU. */
    public String note() {
        return note;
    }

    /** Yaw in rad, counter-clockwise positive, any zero; NaN if missing or failed. */
    public double yawRad() {
        if (!ok) {
            return Double.NaN;
        }
        try {
            YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
            // A failed read comes back with acquisition time 0.
            if (a == null || a.getAcquisitionTime() == 0) {
                return Double.NaN;
            }
            double yaw = a.getYaw(AngleUnit.RADIANS);
            return Double.isInfinite(yaw) ? Double.NaN : yaw;
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }
}
