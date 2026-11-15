package org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.FieldCentric;
import org.firstinspires.ftc.teamcode.autoshoot.core.HubFacing;

/**
 * The LEGACY mecanum drive: turns forward, strafe (sideways) and rotate requests into power for the four wheels. No odometry.
 * {@code BioBuzzRobot} uses it only if Pedro or the Pinpoint fails to start (auto-shoot is then off).
 */
public class MecanumDrive {
    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;

    // The Control Hub's built-in IMU (gyroscope); only field-centric driving uses its heading.
    private IMU imu;
    // False if the IMU could not be started. The heading would then read 0 forever, so field-centric drive would silently
    // act like robot-centric drive: the OpMode checks this and says so.
    private boolean imuOk = true;

    /** Finds the four motors and the IMU and sets them up. Call once, from init(). */
    public void init (HardwareMap hardwareMap) {
        configureMotors(hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.FRONT_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.BACK_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.FRONT_RIGHT_MOTOR),
                hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.BACK_RIGHT_MOTOR));

        // IMU: heading for field-centric driving. tryGet gives null (no crash) if the configuration has no "imu": field-centric is then off.
        imu = hardwareMap.tryGet(IMU.class, BioBuzzConstants.Hardware.IMU);
        if (imu == null) {
            imuOk = false;
            return;
        }

        // Tells the IMU how the Control Hub is mounted (logo and USB port directions): Hardware.HUB_LOGO_FACING and HUB_USB_FACING.
        RevHubOrientationOnRobot revOrientation = new RevHubOrientationOnRobot(
                logoDirection(BioBuzzConstants.Hardware.HUB_LOGO_FACING),
                usbDirection(BioBuzzConstants.Hardware.HUB_USB_FACING));

        // initialize() returns false (does not throw) if the IMU is missing or its firmware is not running.
        imuOk = imu.initialize(new IMU.Parameters(revOrientation));
    }

    /** True if the IMU started. If false, field-centric drive cannot work. */
    public boolean imuOk() {
        return imuOk;
    }

    /** Converts a {@link HubFacing} to the SDK's logo direction (same names). */
    static RevHubOrientationOnRobot.LogoFacingDirection logoDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.LogoFacingDirection.valueOf(facing.name());
    }

    /** Converts a {@link HubFacing} to the SDK's USB direction (same names). */
    static RevHubOrientationOnRobot.UsbFacingDirection usbDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.UsbFacingDirection.valueOf(facing.name());
    }

    /** Sets up the four wheel motors: directions, speed-regulated mode and braking. Public so a unit test can pass pretend motors. */
    public void configureMotors(DcMotor frontLeft, DcMotor backLeft, DcMotor frontRight, DcMotor backRight) {
        frontLeftMotor = frontLeft;
        backLeftMotor = backLeft;
        frontRightMotor = frontRight;
        backRightMotor = backRight;

        // Left side FORWARD, right side REVERSE (mirror images). With this, a NEGATIVE power drives the robot forward (see drive()).
        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        // RUN_USING_ENCODER: the controller regulates each wheel's speed (power is a fraction of top speed).
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // BRAKE: at zero power the motors resist turning, so the robot stops quickly instead of coasting.
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Drives from raw stick values, each -1..1. Signs: forward NEGATIVE = forward (raw stick Y), strafe + = right, rotate + = clockwise.
     * Pedro uses other signs: forward +, strafe + = LEFT, turn + = counter-clockwise.
     */
    public void drive(double forward, double strafe, double rotate) {
        // Mix the three requests into power for each wheel.
        double frontLeftPower = forward - strafe - rotate;
        double backLeftPower = forward + strafe - rotate;
        double frontRightPower = forward + strafe + rotate;
        double backRightPower = forward - strafe + rotate;

        // Normalize: if any wheel would pass 1.0, divide all four by the largest so the direction stays the same (only slower).
        double maxPower = 1.0;
        // Overall speed limit, 0..1 (1.0 = full speed).
        double maxSpeed = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        frontLeftMotor.setPower(maxSpeed * frontLeftPower / maxPower);
        backLeftMotor.setPower(maxSpeed * backLeftPower / maxPower);
        frontRightMotor.setPower(maxSpeed * frontRightPower / maxPower);
        backRightMotor.setPower(maxSpeed * backRightPower / maxPower);

    }

    /**
     * FIELD-CENTRIC drive ({@link FieldCentric}): forward = away from the driver, right = the driver's right. Inputs -1..1.
     * Unlike {@link #drive}, forward is POSITIVE for stick up. Rotate + = clockwise. {@code headingRad} in rad, counter-clockwise +.
     */
    public void driveFieldCentric(double right, double forward, double rotate, double headingRad) {
        FieldCentric.Push push = FieldCentric.toRobotFrame(right, forward, headingRad);
        // drive() wants the RAW forward value (negative = forward), so the sign is flipped back.
        drive(-push.forward, push.right, rotate);
    }

    /**
     * Field-centric drive from the RAW stick values (left_stick_y NEGATIVE = up). {@code scale} multiplies every request: 1 = full speed.
     * {@code headingRad} in rad, counter-clockwise +.
     */
    public void driveFieldCentricFromSticks(double rawLeftX, double rawLeftY, double rawRightX, double scale, double headingRad) {
        driveFieldCentric(rawLeftX * scale, -rawLeftY * scale, rawRightX * scale, headingRad);
    }

    /** Robot-centric drive from the RAW stick values, like {@link #drive}, with a speed scale for slow mode. */
    public void driveRobotCentricFromSticks(double rawLeftX, double rawLeftY, double rawRightX, double scale) {
        drive(rawLeftY * scale, rawLeftX * scale, rawRightX * scale);
    }

    /**
     * IMU {heading, pitch, roll} in rad: heading counter-clockwise positive, pitch + = front tips up, roll + = left side tips up.
     * Pitch and roll near zero on level ground; if not, check Hardware.HUB_LOGO_FACING and HUB_USB_FACING.
     */
    public double[] orientationRad() {
        if (imu == null) {
            return new double[]{0.0, 0.0, 0.0};
        }
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        return new double[]{a.getYaw(AngleUnit.RADIANS), a.getPitch(AngleUnit.RADIANS), a.getRoll(AngleUnit.RADIANS)};
    }

    /** The IMU heading in rad, counter-clockwise positive. Zero after {@link #resetHeading}, not after INIT. 0 if there is no IMU. */
    public double headingRad() {
        if (imu == null) {
            return 0.0;
        }
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /** Makes the way the robot faces now the new "forward" for field-centric driving (heading becomes zero). */
    public void resetHeading() {
        if (imu != null) {
            imu.resetYaw();
        }
    }
}
