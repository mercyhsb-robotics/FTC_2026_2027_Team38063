package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.HubFacing;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.driving.FieldCentric;

/** Mecanum drive without odometry: Manual TeleOp, and the backup if Pedro or the Pinpoint fails to start. */
public class MecanumDrive {
    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;

    private IMU imu;
    // false: field-centric would silently act robot-centric, so the OpMode says so
    private boolean imuOk = true;

    public void init(HardwareMap hardwareMap) {
        configureMotors(hardwareMap.get(DcMotor.class, HardwareNames.FRONT_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, HardwareNames.BACK_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, HardwareNames.FRONT_RIGHT_MOTOR),
                hardwareMap.get(DcMotor.class, HardwareNames.BACK_RIGHT_MOTOR));

        imu = hardwareMap.tryGet(IMU.class, HardwareNames.IMU);
        if (imu == null) {
            imuOk = false;
            return;
        }

        RevHubOrientationOnRobot revOrientation = new RevHubOrientationOnRobot(
                logoDirection(HardwareNames.HUB_LOGO_FACING),
                usbDirection(HardwareNames.HUB_USB_FACING));

        // returns false (no throw) if the IMU is missing or its firmware is not running
        imuOk = imu.initialize(new IMU.Parameters(revOrientation));
    }

    /** If false, field-centric drive cannot work. */
    public boolean imuOk() {
        return imuOk;
    }

    /** SDK direction of the same name (also used by HubImu). */
    public static RevHubOrientationOnRobot.LogoFacingDirection logoDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.LogoFacingDirection.valueOf(facing.name());
    }

    public static RevHubOrientationOnRobot.UsbFacingDirection usbDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.UsbFacingDirection.valueOf(facing.name());
    }

    /** Directions, speed control and braking; public for tests. */
    public void configureMotors(DcMotor frontLeft, DcMotor backLeft, DcMotor frontRight, DcMotor backRight) {
        frontLeftMotor = frontLeft;
        backLeftMotor = backLeft;
        frontRightMotor = frontRight;
        backRightMotor = backRight;

        // With these, a NEGATIVE power drives the robot forward.
        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor}) {
            // a loose encoder cable makes a wheel run away: Robot Check step 3 tests them
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /**
     * Raw stick values, each -1..1: forward NEGATIVE = forward, strafe + = right, rotate + = clockwise.
     * (Pedro differs: forward +, strafe + = LEFT, turn + = counter-clockwise.)
     */
    public void drive(double forward, double strafe, double rotate) {
        double frontLeftPower = forward - strafe - rotate;
        double backLeftPower = forward + strafe - rotate;
        double frontRightPower = forward + strafe + rotate;
        double backRightPower = forward - strafe + rotate;

        // scale all four so none passes 1.0
        double maxPower = Math.max(1.0, Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))));

        double fl = frontLeftPower / maxPower;
        double bl = backLeftPower / maxPower;
        double fr = frontRightPower / maxPower;
        double br = backRightPower / maxPower;
        frontLeftMotor.setPower(fl);
        backLeftMotor.setPower(bl);
        frontRightMotor.setPower(fr);
        backRightMotor.setPower(br);
        // the dashboard wants + = forward
        DashboardHooks.wheels(-fl, -fr, -bl, -br);
    }

    /**
     * Field-centric ({@link FieldCentric}): right = driver's right, forward (+, unlike {@link #drive}) = away from the driver,
     * rotate + = clockwise, {@code headingRad} counter-clockwise +.
     */
    public void driveFieldCentric(double right, double forward, double rotate, double headingRad) {
        FieldCentric.Push push = FieldCentric.toRobotFrame(right, forward, headingRad);
        drive(-push.forward, push.right, rotate);
    }

    /** Field-centric from the raw sticks (left_stick_y NEGATIVE = up); {@code scale} 1 = full speed. */
    public void driveFieldCentricFromSticks(double rawLeftX, double rawLeftY, double rawRightX, double scale, double headingRad) {
        driveFieldCentric(rawLeftX * scale, -rawLeftY * scale, rawRightX * scale, headingRad);
    }

    /** Robot-centric from the raw sticks, scaled for slow mode. */
    public void driveRobotCentricFromSticks(double rawLeftX, double rawLeftY, double rawRightX, double scale) {
        drive(rawLeftY * scale, rawLeftX * scale, rawRightX * scale);
    }

    /**
     * IMU {heading, pitch, roll} in rad: heading counter-clockwise +, pitch + = front up, roll + = left side up. All NaN if the
     * read failed. Pitch and roll not near 0 on level ground: check HardwareNames.HUB_LOGO_FACING and HUB_USB_FACING.
     */
    public double[] orientationRad() {
        if (imu == null) {
            return new double[]{0.0, 0.0, 0.0};
        }
        return toOrientationRad(imu.getRobotYawPitchRollAngles());
    }

    /** The SDK does not throw on a failed read: it gives 0 angles with acquisition time 0. */
    public static double[] toOrientationRad(YawPitchRollAngles a) {
        if (a == null || a.getAcquisitionTime() == 0) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }
        double yaw = a.getYaw(AngleUnit.RADIANS);
        if (Double.isNaN(yaw) || Double.isInfinite(yaw)) {
            return new double[]{Double.NaN, Double.NaN, Double.NaN};
        }
        return new double[]{yaw, a.getPitch(AngleUnit.RADIANS), a.getRoll(AngleUnit.RADIANS)};
    }

    /** rad, counter-clockwise +; zero after {@link #resetHeading}, not after INIT. 0 if there is no IMU. */
    public double headingRad() {
        if (imu == null) {
            return 0.0;
        }
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /** The way the robot faces now becomes field-centric "forward". */
    public void resetHeading() {
        if (imu != null) {
            imu.resetYaw();
        }
    }
}
