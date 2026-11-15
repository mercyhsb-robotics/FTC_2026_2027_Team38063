package org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive;

import static org.junit.Assert.assertEquals;

import java.lang.reflect.Proxy;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.junit.Before;
import org.junit.Test;

/**
 * Tests the WHEEL powers of {@code MecanumDrive.driveFieldCentric}, using pretend motors that remember their last power.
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

    /**
     * Situation: heading 0, stick pushed forward.
     * Expected: same powers as robot-centric forward ({@code drive(-1, 0, 0)}: all four wheels -1).
     */
    @Test
    public void atHeadingZeroItIsTheSameAsRobotCentric() {
        drive.driveFieldCentric(0.0, 1.0, 0.0, 0.0);
        double[] fieldCentric = power.clone();
        drive.drive(-1.0, 0.0, 0.0);
        assertSame(fieldCentric, power);
        for (double p : power) {
            assertEquals(-1.0, p, TOL);
        }
    }

    /**
     * Situation: robot turned 90 degrees counter-clockwise, stick forward.
     * Expected: same powers as robot-centric "strafe right" ({@code drive(0, 1, 0)}): field-forward is now the robot's right.
     */
    @Test
    public void turnedLeftTheForwardStickStrafesRight() {
        drive.driveFieldCentric(0.0, 1.0, 0.0, Math.PI / 2.0);
        double[] fieldCentric = power.clone();
        drive.drive(0.0, 1.0, 0.0);
        assertSame(fieldCentric, power);
    }

    /**
     * Situation: the right stick turns the robot at an odd heading.
     * Expected: same powers as robot-centric turning (heading does not change a turn).
     */
    @Test
    public void turningDoesNotDependOnTheHeading() {
        drive.driveFieldCentric(0.0, 0.0, 0.5, 1.234);
        double[] fieldCentric = power.clone();
        drive.drive(0.0, 0.0, 0.5);
        assertSame(fieldCentric, power);
    }

    /**
     * Situation: RAW left stick all the way up (the SDK gives -1), robot not turned.
     * Expected: all four wheels -1 (a dropped minus sign would drive backward).
     */
    @Test
    public void theRawStickUpDrivesForwardWhenNotTurned() {
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, 0.0);
        for (double p : power) {
            assertEquals(-1.0, p, TOL);
        }
    }

    /**
     * Situation: raw stick up, robot turned 90 degrees counter-clockwise (+90), then clockwise (-90).
     * Expected: +90 gives the "strafe right" pattern (front-left -1, back-left +1, front-right +1, back-right -1); -90 gives its mirror.
     */
    @Test
    public void theRawStickUpFollowsTheHeading() {
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, Math.PI / 2.0);
        assertWheels(-1.0, 1.0, 1.0, -1.0);
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, -Math.PI / 2.0);
        assertWheels(1.0, -1.0, -1.0, 1.0);
    }

    /**
     * Situation: raw stick right, then the turn stick right.
     * Expected: strafe right, then a clockwise turn (left wheels -1, right +1); heading does not matter.
     */
    @Test
    public void theOtherStickAxesKeepTheirMeaning() {
        drive.driveFieldCentricFromSticks(1.0, 0.0, 0.0, 1.0, 0.0);
        assertWheels(-1.0, 1.0, 1.0, -1.0);
        drive.driveFieldCentricFromSticks(0.0, 0.0, 1.0, 1.0, 1.234);
        assertWheels(-1.0, -1.0, 1.0, 1.0);
    }

    /**
     * Situation: robot-centric raw-stick drive, with and without slow mode.
     * Expected: stick up = all wheels -1 (-0.35 in slow mode), same as {@code drive(rawY, rawX, rawTurn)}.
     */
    @Test
    public void theRobotCentricRawStickDriveIsTheOldDrive() {
        drive.driveRobotCentricFromSticks(0.0, -1.0, 0.0, 1.0);
        assertWheels(-1.0, -1.0, -1.0, -1.0);
        drive.driveRobotCentricFromSticks(0.0, -1.0, 0.0, 0.35);
        assertWheels(-0.35, -0.35, -0.35, -0.35);
        drive.driveRobotCentricFromSticks(0.5, -0.5, 0.25, 1.0);
        double[] viaHelper = power.clone();
        drive.drive(-0.5, 0.5, 0.25);
        assertSame(viaHelper, power);
    }

    private void assertWheels(double frontLeft, double backLeft, double frontRight, double backRight) {
        assertSame(new double[]{frontLeft, backLeft, frontRight, backRight}, power);
    }

    private static void assertSame(double[] expected, double[] actual) {
        for (int i = 0; i < expected.length; i++) {
            assertEquals("wheel " + i, expected[i], actual[i], TOL);
        }
    }

    private DcMotor pretendMotor(int index) {
        return (DcMotor) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                power[index] = (Double) args[0];
            }
            Class<?> type = method.getReturnType();
            if (type == double.class) {
                return 0.0;
            } else if (type == boolean.class) {
                return false;
            } else if (type == int.class) {
                return 0;
            }
            return null;
        });
    }
}
