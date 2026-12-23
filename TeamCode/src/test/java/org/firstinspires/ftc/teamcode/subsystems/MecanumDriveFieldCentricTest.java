package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;


import com.qualcomm.robotcore.hardware.DcMotor;

import org.junit.Before;
import org.junit.Test;

/**
 * Tests the WHEEL powers of the field-centric and raw-stick drives, using pretend motors that remember their last power.
 * Signs of {@code drive()}: a NEGATIVE forward value drives forward, a positive strafe goes right.
 */
public class MecanumDriveFieldCentricTest {
    private static final double TOL = 1e-9;
    private final double[] power = new double[4];     // front-left, back-left, front-right, back-right
    private MecanumDrive drive;

    @Before
    public void setUp() {
        drive = new MecanumDrive();
        drive.configureMotors(pretendMotor(0), pretendMotor(1), pretendMotor(2), pretendMotor(3));
    }

    @Test
    public void atHeadingZeroItIsTheSameAsRobotCentric() {
        drive.driveFieldCentric(0.0, 1.0, 0.0, 0.0);
        double[] fieldCentric = power.clone();
        drive.drive(-1.0, 0.0, 0.0);
        assertPowers(fieldCentric, power);
        for (double p : power) {
            assertEquals(-1.0, p, TOL);
        }
    }

    @Test
    public void turnedLeftTheForwardStickStrafesRight() {
        drive.driveFieldCentric(0.0, 1.0, 0.0, Math.PI / 2.0);
        double[] fieldCentric = power.clone();
        drive.drive(0.0, 1.0, 0.0);
        assertPowers(fieldCentric, power);
    }

    @Test
    public void turningDoesNotDependOnTheHeading() {
        drive.driveFieldCentric(0.0, 0.0, 0.5, 1.234);
        double[] fieldCentric = power.clone();
        drive.drive(0.0, 0.0, 0.5);
        assertPowers(fieldCentric, power);
    }

    @Test
    public void theRawStickUpDrivesForwardWhenNotTurned() {
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, 0.0);
        for (double p : power) {
            assertEquals(-1.0, p, TOL);
        }
    }

    @Test
    public void theRawStickUpFollowsTheHeading() {
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, Math.PI / 2.0);
        assertWheels(-1.0, 1.0, 1.0, -1.0);
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, -Math.PI / 2.0);
        assertWheels(1.0, -1.0, -1.0, 1.0);
    }

    @Test
    public void theOtherStickAxesKeepTheirMeaning() {
        drive.driveFieldCentricFromSticks(1.0, 0.0, 0.0, 1.0, 0.0);
        assertWheels(-1.0, 1.0, 1.0, -1.0);
        drive.driveFieldCentricFromSticks(0.0, 0.0, 1.0, 1.0, 1.234);
        assertWheels(-1.0, -1.0, 1.0, 1.0);
    }

    @Test
    public void theRobotCentricRawStickDriveIsTheOldDrive() {
        drive.driveRobotCentricFromSticks(0.0, -1.0, 0.0, 1.0);
        assertWheels(-1.0, -1.0, -1.0, -1.0);
        drive.driveRobotCentricFromSticks(0.0, -1.0, 0.0, 0.40);
        assertWheels(-0.40, -0.40, -0.40, -0.40);
        drive.driveRobotCentricFromSticks(0.5, -0.5, 0.25, 1.0);
        double[] viaHelper = power.clone();
        drive.drive(-0.5, 0.5, 0.25);
        assertPowers(viaHelper, power);
    }

    private void assertWheels(double frontLeft, double backLeft, double frontRight, double backRight) {
        assertPowers(new double[]{frontLeft, backLeft, frontRight, backRight}, power);
    }

    private static void assertPowers(double[] expected, double[] actual) {
        for (int i = 0; i < expected.length; i++) {
            assertEquals("wheel " + i, expected[i], actual[i], TOL);
        }
    }

    private DcMotor pretendMotor(int index) {
        return Pretend.device(DcMotor.class, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                power[index] = (Double) args[0];
            }
            return null;
        });
    }
}
