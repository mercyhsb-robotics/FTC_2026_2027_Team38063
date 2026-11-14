package org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive;

import static org.junit.Assert.assertEquals;

import java.lang.reflect.Proxy;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.junit.Before;
import org.junit.Test;

/**
 * Checks that {@code MecanumDrive.driveFieldCentric} ends in the right WHEEL powers, using pretend motors that only remember the last
 * power they were given. Run with {@code ./gradlew :TeamCode:testDebugUnitTest}.
 *
 * <p>{@code FieldCentricTest} checks the maths of turning a push; this checks the wiring to the wheels: that the sign handling of
 * {@code drive()} (a NEGATIVE forward value drives forward; a positive strafe goes right) is respected. The reference pattern is the
 * robot-centric drive, which is what the robot already drives well with.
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
     * Situation: the robot has not turned (heading 0) and the driver pushes the stick forward.
     * Expected: the wheel powers equal the robot-centric "forward" request ({@code drive(-1, 0, 0)}: all four wheels -1).
     * Why: at heading 0 field-centric must feel exactly like the drive the robot already has.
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
     * Situation: the robot has turned 90 degrees counter-clockwise (it faces the field's left) and the driver pushes the stick forward.
     * Expected: the wheel powers equal the robot-centric "strafe right" request ({@code drive(0, 1, 0)}).
     * Why: field-forward is to the robot's right, so the wheels must strafe right.
     */
    @Test
    public void turnedLeftTheForwardStickStrafesRight() {
        drive.driveFieldCentric(0.0, 1.0, 0.0, Math.PI / 2.0);
        double[] fieldCentric = power.clone();
        drive.drive(0.0, 1.0, 0.0);
        assertSame(fieldCentric, power);
    }

    /**
     * Situation: the driver turns the right stick while the robot is at an odd heading.
     * Expected: the turn is the same as in robot-centric drive: the heading does not change a turn request.
     * Why: only the translation is turned into the robot's frame; spinning is the same in every frame.
     */
    @Test
    public void turningDoesNotDependOnTheHeading() {
        drive.driveFieldCentric(0.0, 0.0, 0.5, 1.234);
        double[] fieldCentric = power.clone();
        drive.drive(0.0, 0.0, 0.5);
        assertSame(fieldCentric, power);
    }

    /**
     * Situation: the RAW gamepad values for "left stick pushed all the way up" (the SDK gives -1 for up), robot not turned.
     * Expected: all four wheels get -1, the same as the robot-centric forward request.
     * Why: this is the line of the OpMode that turns stick values into a field-centric request; dropping its minus sign would drive the robot backward.
     */
    @Test
    public void theRawStickUpDrivesForwardWhenNotTurned() {
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, 0.0);
        for (double p : power) {
            assertEquals(-1.0, p, TOL);
        }
    }

    /**
     * Situation: the raw stick pushed up while the robot has turned 90 degrees counter-clockwise (+90) or clockwise (-90).
     * Expected: +90 gives the "strafe right" wheel pattern (front-left -1, back-left +1, front-right +1, back-right -1); -90 gives its mirror.
     * Why: it pins the sign of the heading (negating it would swap the two) and the order of right and forward.
     */
    @Test
    public void theRawStickUpFollowsTheHeading() {
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, Math.PI / 2.0);
        assertWheels(-1.0, 1.0, 1.0, -1.0);
        drive.driveFieldCentricFromSticks(0.0, -1.0, 0.0, 1.0, -Math.PI / 2.0);
        assertWheels(1.0, -1.0, -1.0, 1.0);
    }

    /**
     * Situation: the raw stick pushed to the right, robot not turned; then the right stick turned clockwise.
     * Expected: stick right gives the strafe-right pattern; stick right on the turn stick gives the clockwise-turn pattern (left wheels -1,
     * right wheels +1), and neither depends on the heading.
     * Why: the other two stick axes must keep their meaning.
     */
    @Test
    public void theOtherStickAxesKeepTheirMeaning() {
        drive.driveFieldCentricFromSticks(1.0, 0.0, 0.0, 1.0, 0.0);
        assertWheels(-1.0, 1.0, 1.0, -1.0);
        drive.driveFieldCentricFromSticks(0.0, 0.0, 1.0, 1.0, 1.234);
        assertWheels(-1.0, -1.0, 1.0, 1.0);
    }

    /**
     * Situation: the robot-centric raw-stick drive (the mode the driver can switch to), with and without the slow-mode scale.
     * Expected: stick up = all wheels -1, scaled to -0.35 in slow mode; it equals the old {@code drive(rawY, rawX, rawTurn)}.
     * Why: robot-centric mode must be exactly the drive the robot already had.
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
