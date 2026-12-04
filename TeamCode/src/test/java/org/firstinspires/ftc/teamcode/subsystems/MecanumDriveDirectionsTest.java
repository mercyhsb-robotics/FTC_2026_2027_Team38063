package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import java.lang.reflect.Proxy;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.Test;

/**
 * The wheel directions live in two places: pedro/Constants.java (Pedro, positive power = forward) and
 * MecanumDrive.configureMotors() (Manual TeleOp, negative power = forward). Each MecanumDrive wheel must be the OPPOSITE of Pedro's.
 */
public class MecanumDriveDirectionsTest {
    private final DcMotorSimple.Direction[] direction = new DcMotorSimple.Direction[4];   // front-left, back-left, front-right, back-right

    /**
     * Situation: someone flips one wheel in pedro/Constants.java but not in MecanumDrive (or the other way).
     * Expected: this test fails, so Manual TeleOp never drives with a wheel the wrong way.
     */
    @Test
    public void eachWheelIsTheOppositeOfThePedroSetting() {
        new MecanumDrive().configureMotors(pretendMotor(0), pretendMotor(1), pretendMotor(2), pretendMotor(3));
        assertOpposite("front-left", Constants.drivetrainConfig.frontLeftDirection.get(), direction[0]);
        assertOpposite("back-left", Constants.drivetrainConfig.backLeftDirection.get(), direction[1]);
        assertOpposite("front-right", Constants.drivetrainConfig.frontRightDirection.get(), direction[2]);
        assertOpposite("back-right", Constants.drivetrainConfig.backRightDirection.get(), direction[3]);
    }

    private static void assertOpposite(String wheel, DcMotorSimple.Direction pedro, DcMotorSimple.Direction manual) {
        DcMotorSimple.Direction expected = pedro == DcMotorSimple.Direction.FORWARD
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        assertEquals(wheel + ": MecanumDrive.configureMotors() must be the opposite of pedro/Constants.java", expected, manual);
    }

    private DcMotor pretendMotor(int index) {
        return (DcMotor) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
            if (method.getName().equals("setDirection")) {
                direction[index] = (DcMotorSimple.Direction) args[0];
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
