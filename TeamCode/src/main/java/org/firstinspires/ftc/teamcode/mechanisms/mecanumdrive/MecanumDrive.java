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
 * The LEGACY mecanum drive: it turns three numbers (forward, strafe, rotate) straight into power for the four wheel
 * motors. It has no odometry and no path following.
 *
 * <p>The normal drive is Pedro Pathing through {@code PedroDrive}. This class is only the fallback that
 * {@code BioBuzzRobot} uses if Pedro or the Pinpoint fails to start (automatic shooting is then off), and the
 * drive that the {@code MecanumDriveTest} diagnostic tests.
 *
 * <p><b>Words used here.</b> A <b>mecanum</b> wheel has angled rollers, so a robot with four of them can move in any
 * direction without turning. Moving straight sideways is called <b>strafing</b>. Each wheel's power is a mix of the
 * forward, strafe and rotate requests (see {@link #drive}). The <b>IMU</b> (inertial measurement unit) is the
 * Control Hub's built-in gyroscope and accelerometer.
 *
 * <p>The four motor names come from {@code BioBuzzConstants.Hardware} and must match the robot configuration on the
 * Driver Station.
 */
public class MecanumDrive {
    // The four wheel motors, named by where they are on the robot (front/back, left/right).
    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;

    // The Control Hub's built-in IMU (gyroscope). drive() does not use it (the sticks mean "forward / left / right relative to
    // the robot"); driveFieldCentric() uses its heading so the sticks mean directions on the field.
    private IMU imu;
    // False if the IMU could not be started (missing, or its firmware is not running). Then the heading would read 0 forever, so field-centric
    // drive would silently act like robot-centric drive: the OpMode checks this and says so.
    private boolean imuOk = true;

    /** Finds the four motors and the IMU in the robot configuration and sets them up. Call once, from init(). */
    public void init (HardwareMap hardwareMap) {
        configureMotors(hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.FRONT_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.BACK_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.FRONT_RIGHT_MOTOR),
                hardwareMap.get(DcMotor.class, BioBuzzConstants.Hardware.BACK_RIGHT_MOTOR));

        // The IMU gives the robot's heading for field-centric driving (see driveFieldCentric). The driver zeroes it with the heading reset button.
        imu = hardwareMap.get(IMU.class, BioBuzzConstants.Hardware.IMU);

        // Tells the IMU how the Control Hub is mounted (which way its logo and its USB port face) so it can work
        // out which way the robot is turning. The two directions are settings: Hardware.HUB_LOGO_FACING and HUB_USB_FACING.
        RevHubOrientationOnRobot revOrientation = new RevHubOrientationOnRobot(
                logoDirection(BioBuzzConstants.Hardware.HUB_LOGO_FACING),
                usbDirection(BioBuzzConstants.Hardware.HUB_USB_FACING));

        // initialize() returns false (it does not throw) when the IMU is missing or its firmware is not running.
        imuOk = imu.initialize(new IMU.Parameters(revOrientation));
    }

    /** True if the IMU started. If false, {@link #headingRad} would read 0 forever and field-centric drive cannot work. */
    public boolean imuOk() {
        return imuOk;
    }

    /** The SDK's name for a logo direction. (The names are the same as {@link HubFacing}'s, so this never needs a table.) */
    static RevHubOrientationOnRobot.LogoFacingDirection logoDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.LogoFacingDirection.valueOf(facing.name());
    }

    /** The SDK's name for a USB direction. */
    static RevHubOrientationOnRobot.UsbFacingDirection usbDirection(HubFacing facing) {
        return RevHubOrientationOnRobot.UsbFacingDirection.valueOf(facing.name());
    }

    /**
     * Sets up the four wheel motors: directions, speed-regulated mode and braking. Public so a unit test can pass pretend motors
     * (init() calls it with the real ones).
     */
    public void configureMotors(DcMotor frontLeft, DcMotor backLeft, DcMotor frontRight, DcMotor backRight) {
        frontLeftMotor = frontLeft;
        backLeftMotor = backLeft;
        frontRightMotor = frontRight;
        backRightMotor = backRight;

        // GoBilda: the left side is FORWARD and the right side REVERSE (the two sides are mirror images, so they
        // need opposite directions). With these settings a NEGATIVE power drives the robot forward (see drive()
        // below).
        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        // RUN_USING_ENCODER: the motor controller uses each wheel's encoder to regulate its speed (power is a
        // fraction of top speed).
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // BRAKE: when the power is zero the motors resist turning, so the robot stops quickly instead of coasting.
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Drives the mecanum base. Inputs are the raw gamepad stick values (-1..1).
     *
     * <p>Sign convention: {@code forward} is {@code gamepad.left_stick_y}, which is NEGATIVE when
     * the stick is pushed forward. The left motors are set to FORWARD and the right motors to
     * REVERSE in {@link #init}, which together with the un-negated stick value below makes
     * "stick forward" drive the robot forward, "stick right" strafe right and "right stick right"
     * rotate clockwise. (The Pedro Pathing drivetrain config uses the opposite motor directions
     * with conventional signs; both are consistent for this robot.)
     *
     * <p>In short, for this method: a NEGATIVE {@code forward} drives forward, a POSITIVE {@code strafe} moves the
     * robot to its RIGHT and a POSITIVE {@code rotate} turns it clockwise. (Pedro's convention is different:
     * forward positive, strafe positive = LEFT, turn positive = counter-clockwise.)
     *
     * @param forward the forward request, -1..1 (negative = forward, the raw stick value)
     * @param strafe the sideways request, -1..1 (positive = right)
     * @param rotate the turn request, -1..1 (positive = clockwise)
     */
    public void drive(double forward, double strafe, double rotate) {
        // Calculate power for each wheel. This determines whether the drive goes forward,
        // strafes or rotates.
        double frontLeftPower = forward - strafe - rotate;
        double backLeftPower = forward + strafe - rotate;
        double frontRightPower = forward + strafe + rotate;
        double backRightPower = forward - strafe + rotate;

        // Normalize power: if mixing the three requests pushes any wheel past 1.0, divide all four wheels by the
        // largest one, so the wheels keep the same proportions (the robot still goes the intended direction,
        // only slower). maxPower starts at 1.0 so wheel powers below 1.0 are left as they are.
        double maxPower = 1.0;
        // Overall speed limit, 0..1. 1.0 = full speed; a smaller value would scale every wheel down.
        double maxSpeed = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        // Set power to motors
        frontLeftMotor.setPower(maxSpeed * frontLeftPower / maxPower);
        backLeftMotor.setPower(maxSpeed * backLeftPower / maxPower);
        frontRightMotor.setPower(maxSpeed * frontRightPower / maxPower);
        backRightMotor.setPower(maxSpeed * backRightPower / maxPower);

    }

    /**
     * FIELD-CENTRIC drive: the sticks mean directions on the FIELD (really: relative to the driver), not directions of the robot. Pushing
     * forward always drives the robot away from the driver, however the robot is turned, and pushing right always drives it to the driver's
     * right. Turning is the same as in {@link #drive}. See {@link FieldCentric} for the maths.
     *
     * <p>Unlike {@link #drive}, the inputs here use the plain stick directions (up is positive), not the raw gamepad values.
     *
     * @param right how far the driver pushes to the right, -1..1 (the left stick's x)
     * @param forward how far the driver pushes forward, -1..1 (MINUS the left stick's y, because the SDK gives negative for up)
     * @param rotate the turn request, -1..1 (positive = clockwise, the right stick's x)
     * @param headingRad the robot's heading in radians, counter-clockwise positive (see {@link #headingRad})
     */
    public void driveFieldCentric(double right, double forward, double rotate, double headingRad) {
        FieldCentric.Push push = FieldCentric.toRobotFrame(right, forward, headingRad);
        // drive() wants the RAW forward value (negative = forward), so the sign of "forward" is turned back here.
        drive(-push.forward, push.right, rotate);
    }

    /**
     * Field-centric drive from the RAW gamepad stick values, so the sign handling (the SDK gives NEGATIVE for stick up) is in one tested place.
     *
     * @param rawLeftX {@code gamepad.left_stick_x} (positive = right)
     * @param rawLeftY {@code gamepad.left_stick_y} (NEGATIVE = up / forward)
     * @param rawRightX {@code gamepad.right_stick_x} (positive = turn clockwise)
     * @param scale every request is multiplied by this (1 = full speed; less for slow mode)
     * @param headingRad the robot's heading, radians, counter-clockwise positive
     */
    public void driveFieldCentricFromSticks(double rawLeftX, double rawLeftY, double rawRightX, double scale, double headingRad) {
        driveFieldCentric(rawLeftX * scale, -rawLeftY * scale, rawRightX * scale, headingRad);
    }

    /** Robot-centric drive from the RAW gamepad stick values (the same as {@link #drive}, with a speed scale for slow mode). */
    public void driveRobotCentricFromSticks(double rawLeftX, double rawLeftY, double rawRightX, double scale) {
        drive(rawLeftY * scale, rawLeftX * scale, rawRightX * scale);
    }

    /**
     * The robot's heading, pitch and roll from the Control Hub's IMU, in radians: {heading (counter-clockwise positive), pitch (positive when
     * the front tips up), roll (positive when the left side tips up)}. One hub read for all three. Pitch and roll must stay near zero while the robot
     * is level: if they do not, the hub mounting settings (Hardware.HUB_LOGO_FACING and HUB_USB_FACING) are wrong.
     */
    public double[] orientationRad() {
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        return new double[]{a.getYaw(AngleUnit.RADIANS), a.getPitch(AngleUnit.RADIANS), a.getRoll(AngleUnit.RADIANS)};
    }

    /**
     * The robot's heading from the Control Hub's IMU, in radians, counter-clockwise positive (turning left makes it bigger). It is zero
     * right after {@link #resetHeading}. (After INIT it is whatever the hub's gyro starts at, so the driver sets it with the reset button.) It needs {@link #init} to have run.
     */
    public double headingRad() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /** Makes the way the robot faces right now the new "forward" for field-centric driving (the heading becomes zero). */
    public void resetHeading() {
        imu.resetYaw();
    }
}
