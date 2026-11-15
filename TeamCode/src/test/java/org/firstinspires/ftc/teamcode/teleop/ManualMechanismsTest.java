package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.ManualRules;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;

/**
 * Tests what {@link ManualMechanisms} sends to the motors and servos for each manual decision; pretend devices record the commands.
 * Checks: nothing held = braked flywheel and stopped feeder, the feeder waits for flywheel speed, each reverse button turns the right way.
 */
public class ManualMechanismsTest {
    private final List<String> flywheelLog = new ArrayList<String>();
    private final List<String> feederLog = new ArrayList<String>();
    private final List<String> rollerLog = new ArrayList<String>();
    private final List<String> leftLog = new ArrayList<String>();
    private final List<String> rightLog = new ArrayList<String>();
    private double pretendFlywheelSpeed;
    private ManualMechanisms mechanisms;

    @Before
    public void setUp() {
        Launcher launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendServo(feederLog));
        Intake intake = new Intake();
        intake.configure(pretendRoller());
        mechanisms = new ManualMechanisms(launcher, intake, pretendServo(leftLog), pretendServo(rightLog));
        clearLogs();
    }

    /**
     * Situation: the driver was shooting, then lets go of everything.
     * Expected: the flywheel brakes; feeder, roller and corner servos get zero power.
     */
    @Test
    public void releasingTheShootTriggerBrakesTheFlywheelAndStopsTheFeeder() {
        pretendFlywheelSpeed = 1500.0;
        mechanisms.apply(decide(true, false, false, false, false, false), 1200.0);
        clearLogs();

        mechanisms.apply(decide(false, false, false, false, false, false), 1200.0);

        assertEquals(Arrays.asList("power 0.0", "mode RUN_WITHOUT_ENCODER", "power 0.0"), flywheelLog);
        assertEquals("power 0.0", last(feederLog));
        assertEquals("power 0.0", last(rollerLog));
        assertEquals("power 0.0", last(leftLog));
        assertEquals("power 0.0", last(rightLog));
        assertFalse(mechanisms.shooting());
    }

    /**
     * Situation: the shoot trigger is held while the flywheel is slow, then fast, at the normal speed and at a trimmed speed.
     * Expected: the feeder stays off until the flywheel passes the feed gate (minimum speed): 950 at 1200, higher at 1600 ticks per second.
     */
    @Test
    public void theFeederWaitsForTheFlywheelToBeFastEnough() {
        double feed = BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER;

        pretendFlywheelSpeed = 500.0;
        mechanisms.apply(decide(true, false, false, false, false, false), 1200.0);
        assertFalse("too slow to feed", mechanisms.feeding());
        assertFalse(feederLog.contains("power " + feed));
        assertEquals("velocity 1200.0", last(flywheelLog));

        pretendFlywheelSpeed = 1000.0;
        mechanisms.apply(decide(true, false, false, false, false, false), 1200.0);
        assertTrue("1000 is above the gate of 950", mechanisms.feeding());
        assertEquals("power " + feed, last(feederLog));

        clearLogs();
        pretendFlywheelSpeed = 1000.0;
        mechanisms.apply(decide(true, false, false, false, false, false), 1600.0);
        assertFalse("1000 is far too slow for a shot at 1600", mechanisms.feeding());
        assertEquals("power 0.0", last(feederLog));

        pretendFlywheelSpeed = 1400.0;
        mechanisms.apply(decide(true, false, false, false, false, false), 1600.0);
        assertTrue("1400 is above the gate for 1600", mechanisms.feeding());
    }

    /**
     * Situation: shoot and the shooter jam button (B) are held; then the feeder jam button (right bumper) is held.
     * Expected: the flywheel runs backward at the unjam power, then the feeder at the reverse power; a jam button beats shooting.
     */
    @Test
    public void theJamButtonsReverseTheFlywheelAndTheFeeder() {
        mechanisms.apply(decide(true, false, false, true, false, false), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER), last(flywheelLog));
        assertEquals("power 0.0", last(feederLog));
        assertTrue(mechanisms.unjammingShooter());
        assertFalse("a jam button beats shooting", mechanisms.shooting());

        clearLogs();
        mechanisms.apply(decide(false, false, true, false, false, false), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER), last(feederLog));
        assertTrue(mechanisms.unjammingIndexer());
    }

    /**
     * Situation: the intake trigger, then each intake reverse button.
     * Expected: pull-in = roller +1, corner servos left -1, right +1; reverse = negative roller power, corner servos the OPPOSITE sign.
     */
    @Test
    public void theIntakeAndItsReverseTurnTheRightWay() {
        mechanisms.apply(decide(false, true, false, false, false, false), 1200.0);
        assertEquals("power 1.0", last(rollerLog));
        assertEquals("power " + BioBuzzConstants.Run.INTAKE_LEFT_SERVO_POWER, last(leftLog));
        assertEquals("power " + BioBuzzConstants.Run.INTAKE_RIGHT_SERVO_POWER, last(rightLog));
        assertTrue(mechanisms.intaking());

        clearLogs();
        mechanisms.apply(decide(false, false, false, false, true, true), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.Controls.INTAKE_REVERSE_POWER), last(rollerLog));
        double leftExpected = -BioBuzzConstants.Controls.FEELER_REVERSE_POWER * BioBuzzConstants.Run.INTAKE_LEFT_SERVO_POWER;
        double rightExpected = -BioBuzzConstants.Controls.FEELER_REVERSE_POWER * BioBuzzConstants.Run.INTAKE_RIGHT_SERVO_POWER;
        assertEquals("power " + leftExpected, last(leftLog));
        assertEquals("power " + rightExpected, last(rightLog));
        assertTrue("the left servo reverses opposite to its pull-in sign", leftExpected * BioBuzzConstants.Run.INTAKE_LEFT_SERVO_POWER < 0.0);
        assertTrue("the right servo reverses opposite to its pull-in sign", rightExpected * BioBuzzConstants.Run.INTAKE_RIGHT_SERVO_POWER < 0.0);
        assertTrue(mechanisms.reversingRoller());
        assertTrue(mechanisms.reversingFeelers());
        assertFalse(mechanisms.intaking());
    }

    /**
     * Situation: {@code clearStatus()} after a loop that was reversing.
     * Expected: the screen flags are cleared and no device gets a command.
     */
    @Test
    public void clearStatusTouchesNoHardware() {
        mechanisms.apply(decide(false, false, false, false, true, true), 1200.0);
        clearLogs();

        mechanisms.clearStatus();

        assertFalse(mechanisms.reversingRoller());
        assertFalse(mechanisms.reversingFeelers());
        assertTrue(flywheelLog.isEmpty() && feederLog.isEmpty() && rollerLog.isEmpty() && leftLog.isEmpty() && rightLog.isEmpty());
    }

    private static ManualRules.Decision decide(boolean shoot, boolean intake, boolean indexerJam, boolean shooterJam,
                                               boolean rollerReverse, boolean feelerReverse) {
        return ManualRules.decide(shoot, intake, indexerJam, shooterJam, rollerReverse, feelerReverse);
    }

    private void clearLogs() {
        flywheelLog.clear();
        feederLog.clear();
        rollerLog.clear();
        leftLog.clear();
        rightLog.clear();
    }

    private static String last(List<String> log) {
        return log.isEmpty() ? "(nothing)" : log.get(log.size() - 1);
    }

    // ---- pretend devices: they write down the commands that matter ----

    private DcMotorEx pretendFlywheel() {
        return (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
            String name = method.getName();
            if (name.equals("setMode")) {
                flywheelLog.add("mode " + args[0]);
            } else if (name.equals("setPower")) {
                flywheelLog.add("power " + args[0]);
            } else if (name.equals("setVelocity") && args.length == 1) {
                flywheelLog.add("velocity " + args[0]);
            } else if (name.equals("getVelocity") && (args == null || args.length == 0)) {
                return pretendFlywheelSpeed;
            }
            return defaultFor(method.getReturnType());
        });
    }

    private DcMotor pretendRoller() {
        return (DcMotor) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                rollerLog.add("power " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
    }

    private CRServo pretendServo(List<String> log) {
        return (CRServo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{CRServo.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                log.add("power " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
    }

    private static Object defaultFor(Class<?> type) {
        if (type == boolean.class) {
            return false;
        } else if (type == double.class) {
            return 0.0;
        } else if (type == int.class) {
            return 0;
        } else if (type == long.class) {
            return 0L;
        } else if (type == float.class) {
            return 0.0f;
        }
        return null;
    }
}
