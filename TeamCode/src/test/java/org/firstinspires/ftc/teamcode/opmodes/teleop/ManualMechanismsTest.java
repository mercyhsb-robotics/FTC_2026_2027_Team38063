package org.firstinspires.ftc.teamcode.opmodes.teleop;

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
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Tests what {@link ManualMechanisms} sends to the motors and servos for each manual decision; pretend devices record the commands.
 * Checks: nothing held = braked flywheel and stopped feeder, the feeder waits for flywheel speed, each reverse button turns the right way.
 */
public class ManualMechanismsTest {
    private final List<String> flywheelLog = new ArrayList<>();
    private final List<String> feederLog = new ArrayList<>();
    private final List<String> rollerLog = new ArrayList<>();
    private final List<String> leftLog = new ArrayList<>();
    private final List<String> rightLog = new ArrayList<>();
    private double pretendFlywheelSpeed;
    // Pretend clock (s) for the gate.
    private double clock;
    private ManualMechanisms mechanisms;

    @Before
    public void setUp() {
        Launcher launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendServo(feederLog));
        Intake intake = new Intake();
        intake.configure(pretendRoller());
        // Gate that opens at once, so these tests see the feeder rules alone (the gate wait has its own test).
        mechanisms = new ManualMechanisms(launcher, intake, pretendServo(leftLog), pretendServo(rightLog), new BallGate(0.0), () -> clock);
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
     * Expected: the feeder stays off until the flywheel passes the feed gate: about 877 at 1200, higher at 1600 (ticks/s).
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
        assertTrue("1000 is above the gate of about 877", mechanisms.feeding());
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
     * Situation: shoot and the shooter jam button (B) are held; then the indexer jam button (Y) is held.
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
     * Situation: the intake button, then each intake reverse button.
     * Expected: pull-in = roller +1, corner servos left -1, right +1; reverse = negative roller power, corner servos the OPPOSITE sign.
     */
    @Test
    public void theIntakeAndItsReverseTurnTheRightWay() {
        mechanisms.apply(decide(false, true, false, false, false, false), 1200.0);
        assertEquals("power 1.0", last(rollerLog));
        assertEquals("power " + BioBuzzConstants.IntakePower.LEFT_SERVO_POWER, last(leftLog));
        assertEquals("power " + BioBuzzConstants.IntakePower.RIGHT_SERVO_POWER, last(rightLog));
        assertTrue(mechanisms.intaking());

        clearLogs();
        mechanisms.apply(decide(false, false, false, false, true, true), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER), last(rollerLog));
        double leftExpected = -BioBuzzConstants.IntakePower.FEELER_REVERSE_POWER * BioBuzzConstants.IntakePower.LEFT_SERVO_POWER;
        double rightExpected = -BioBuzzConstants.IntakePower.FEELER_REVERSE_POWER * BioBuzzConstants.IntakePower.RIGHT_SERVO_POWER;
        assertEquals("power " + leftExpected, last(leftLog));
        assertEquals("power " + rightExpected, last(rightLog));
        assertTrue("the left servo reverses opposite to its pull-in sign", leftExpected * BioBuzzConstants.IntakePower.LEFT_SERVO_POWER < 0.0);
        assertTrue("the right servo reverses opposite to its pull-in sign", rightExpected * BioBuzzConstants.IntakePower.RIGHT_SERVO_POWER < 0.0);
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

    /**
     * Situation: hand shooting with a real gate (0.25 s to open) on the robot; the flywheel is first too slow, then fast enough.
     * Expected: the gate stays closed while too slow; it opens once fast enough, but the feeder waits 0.25 s for it; letting go closes it.
     */
    @Test
    public void theGateOpensAtSpeedAndTheFeederWaitsUntilItIsFullyOpen() {
        List<String> gateLog = new ArrayList<>();
        Launcher launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendServo(feederLog));
        launcher.configureGate(pretendGate(gateLog));
        Intake intake = new Intake();
        intake.configure(pretendRoller());
        ManualMechanisms m = new ManualMechanisms(launcher, intake, pretendServo(leftLog), pretendServo(rightLog),
                new BallGate(0.25), () -> clock);
        String closed = "position " + BioBuzzConstants.Gate.closedPosition();
        String open = "position " + BioBuzzConstants.Gate.openPosition();
        assertEquals("closed at INIT", closed, last(gateLog));

        clock = 0.0;
        pretendFlywheelSpeed = 500.0;
        m.apply(decide(true, false, false, false, false, false), 1200.0);
        assertEquals("too slow: gate stays closed", closed, last(gateLog));
        assertFalse(m.feeding());

        clock = 0.1;
        pretendFlywheelSpeed = 1200.0;
        m.apply(decide(true, false, false, false, false, false), 1200.0);
        assertEquals("fast enough: gate opens", open, last(gateLog));
        assertFalse("the gate is still swinging open", m.feeding());

        clock = 0.3;
        m.apply(decide(true, false, false, false, false, false), 1200.0);
        assertFalse("0.2 s is not long enough", m.feeding());

        clock = 0.36;
        m.apply(decide(true, false, false, false, false, false), 1200.0);
        assertTrue("fully open after 0.25 s: feed", m.feeding());
        assertEquals("power " + BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER, last(feederLog));

        clock = 0.4;
        m.apply(decide(false, false, false, false, false, false), 1200.0);
        assertEquals("let go: gate closes", closed, last(gateLog));
        assertEquals("power 0.0", last(feederLog));
    }

    private Servo pretendGate(List<String> log) {
        return (Servo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{Servo.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPosition")) {
                log.add("position " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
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
