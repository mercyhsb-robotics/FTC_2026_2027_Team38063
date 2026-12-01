package org.firstinspires.ftc.teamcode.autoshoot.hardware;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.HubFacing;

/**
 * The Control Hub's built-in gyro (IMU), as a second gyro next to the Pinpoint's. Mounting: {@code Hardware.HUB_LOGO_FACING} and
 * {@code HUB_USB_FACING} (same as the legacy MecanumDrive). It never throws: a missing or failed IMU reads NaN.
 */
public final class HubImu {
    // null when the configuration has no "imu".
    private final IMU imu;
    // False if the IMU is missing or did not start.
    private final boolean ok;
    private final String note;

    /** Finds the IMU named {@code Hardware.IMU} and tells it how the hub is mounted. Call from init(). */
    public HubImu(HardwareMap hardwareMap) {
        IMU found = null;
        boolean started = false;
        String why;
        try {
            found = hardwareMap.tryGet(IMU.class, BioBuzzConstants.Hardware.IMU);
            if (found == null) {
                why = "no \"" + BioBuzzConstants.Hardware.IMU + "\" in the robot configuration";
            } else {
                RevHubOrientationOnRobot mount = new RevHubOrientationOnRobot(
                        logoDirection(BioBuzzConstants.Hardware.HUB_LOGO_FACING),
                        usbDirection(BioBuzzConstants.Hardware.HUB_USB_FACING));
                // initialize() returns false (does not throw) if the IMU firmware is not running.
                started = found.initialize(new IMU.Parameters(mount));
                why = started ? "hub IMU ok" : "hub IMU did not start";
            }
        } catch (RuntimeException e) {
            why = "hub IMU failed: " + e.getMessage();
            started = false;
        }
        this.imu = found;
        this.ok = started;
        this.note = why;
    }

    /** True if the IMU started. */
    public boolean ok() {
        return ok;
    }

    /** One short line for the screen: ok, or why there is no IMU. */
    public String note() {
        return note;
    }

    /** Yaw in rad, counter-clockwise positive, any zero. NaN if the IMU is missing or a read failed. */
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

    /** Converts a {@link HubFacing} to the SDK's logo direction (same names). */
    private static RevHubOrientationOnRobot.LogoFacingDirection logoDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.LogoFacingDirection.valueOf(facing.name());
    }

    /** Converts a {@link HubFacing} to the SDK's USB direction (same names). */
    private static RevHubOrientationOnRobot.UsbFacingDirection usbDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.UsbFacingDirection.valueOf(facing.name());
    }
}
