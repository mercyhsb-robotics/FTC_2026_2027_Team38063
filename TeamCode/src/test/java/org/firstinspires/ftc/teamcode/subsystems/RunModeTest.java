package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.junit.Test;

/**
 * The drive wheels and the intake roller keep speed control (RUN_USING_ENCODER): the feel the drivers practised with.
 * The wheels also brake at zero power.
 */
public class RunModeTest {

    /** Situation: the four drive motors are set up. Expected: each uses speed control with BRAKE, never plain power. */
    @Test
    public void driveWheelsUseSpeedControlAndBrake() {
        List<List<String>> logs = new ArrayList<>();
        DcMotor[] m = new DcMotor[4];
        for (int i = 0; i < 4; i++) {
            List<String> log = new ArrayList<>();
            logs.add(log);
            m[i] = pretendMotor(log);
        }
        new MecanumDrive().configureMotors(m[0], m[1], m[2], m[3]);
        for (List<String> log : logs) {
            assertTrue(log.toString(), log.contains("setMode RUN_USING_ENCODER"));
            assertTrue(log.toString(), log.contains("setZeroPowerBehavior BRAKE"));
            assertFalse(log.toString(), log.contains("setMode RUN_WITHOUT_ENCODER"));
        }
    }

    /** Situation: the intake roller is set up. Expected: speed control, as before. */
    @Test
    public void intakeRollerUsesSpeedControl() {
        List<String> log = new ArrayList<>();
        new Intake().configure(pretendMotor(log));
        assertEquals("[setMode RUN_USING_ENCODER]", log.toString());
    }

    private DcMotor pretendMotor(List<String> log) {
        return (DcMotor) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
            if (method.getName().equals("setMode") || method.getName().equals("setZeroPowerBehavior")) {
                log.add(method.getName() + " " + args[0]);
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
