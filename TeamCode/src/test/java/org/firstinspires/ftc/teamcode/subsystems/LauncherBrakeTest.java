package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Tests that the flywheel BRAKES on stop (a coasting flywheel can throw out a loose POLLEN): power 0 in plain power mode with BRAKE.
 * Pretend motors record the commands, so it runs on a PC.
 */
public class LauncherBrakeTest {
    private final List<String> flywheelLog = new ArrayList<>();
    private final List<String> feederLog = new ArrayList<>();
    private Launcher launcher;

    @Before
    public void setUp() {
        launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendFeeder());
    }

    /**
     * Situation: someone saves FLOAT for the flywheel on Kinetic ("Save to robot" applies at every start, even at a match).
     * Expected: impossible: the setting is final, so Kinetic shows it read-only and Manual TeleOp always brakes.
     */
    @Test
    public void theBrakeSettingCannotBeChangedOnKinetic() throws Exception {
        Field f = BioBuzzConstants.Shooter.class.getField("FLYWHEEL_BRAKE_ON_STOP");
        assertTrue("Shooter.FLYWHEEL_BRAKE_ON_STOP must be final (team rule: the flywheel must BRAKE)", Modifier.isFinal(f.getModifiers()));
        assertTrue(f.getBoolean(null));
    }

    /** Situation: the launcher was just set up. Expected: the flywheel is set to BRAKE and the feeder stands still. */
    @Test
    public void theShippedSettingBrakesTheFlywheel() {
        assertTrue("Shooter.FLYWHEEL_BRAKE_ON_STOP must be true: a coasting flywheel threw out a POLLEN that was not meant to be shot",
                BioBuzzConstants.Shooter.FLYWHEEL_BRAKE_ON_STOP);
        assertTrue("the flywheel must be set to BRAKE: " + flywheelLog, flywheelLog.contains("zeroPower BRAKE"));
        assertEquals(Collections.singletonList("power 0.0"), feederLog);
    }

    /**
     * Situation: shooting at 1200 ticks per second, then the speed is set to zero.
     * Expected: exactly "power 0, plain power mode, power 0", no speed command.
     */
    @Test
    public void letGoOfShootBrakesInPlainPowerMode() {
        launcher.setTargetVelocity(1200.0);
        assertEquals(Collections.singletonList("velocity 1200.0"), flywheelLogSinceSetUp());
        flywheelLog.clear();

        launcher.setTargetVelocity(0.0);

        assertEquals(Arrays.asList("power 0.0", "mode RUN_WITHOUT_ENCODER", "power 0.0"), flywheelLog);
    }

    /**
     * Situation: the flywheel was braked, then the driver shoots again.
     * Expected: speed control is switched on BEFORE the speed command (in plain power mode the speed would do nothing).
     */
    @Test
    public void shootingAgainSwitchesSpeedControlBackOn() {
        launcher.setTargetVelocity(1200.0);
        launcher.setTargetVelocity(0.0);
        flywheelLog.clear();

        launcher.setTargetVelocity(1250.0);

        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1250.0"), flywheelLog);
    }

    /** Situation: the stop command repeats every loop. Expected: only the first one reaches the motor (no flood of commands to the hub). */
    @Test
    public void repeatedStopsAreNotResent() {
        launcher.setTargetVelocity(1200.0);
        launcher.setTargetVelocity(0.0);
        flywheelLog.clear();

        launcher.setTargetVelocity(0.0);
        launcher.setTargetVelocity(0.0);

        assertTrue(flywheelLog.toString(), flywheelLog.isEmpty());
    }

    /**
     * Situation: the jam button is held (flywheel runs slowly backward), then released.
     * Expected: reverse power while held; zero power (brake) on release; speed control returns with the next forward speed.
     */
    @Test
    public void clearingAJamEndsWithABrake() {
        launcher.setTargetVelocity(1200.0);
        flywheelLog.clear();

        launcher.reverseFlywheel(true);
        assertEquals("power " + (-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER), flywheelLog.get(flywheelLog.size() - 1));
        assertTrue(launcher.flywheelReversing());

        flywheelLog.clear();
        launcher.reverseFlywheel(false);
        assertEquals(Collections.singletonList("power 0.0"), flywheelLog);
        assertFalse(launcher.flywheelReversing());

        flywheelLog.clear();
        launcher.setTargetVelocity(1200.0);
        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1200.0"), flywheelLog);
    }

    /**
     * Situation: the flywheel runs backward, then a forward speed is asked for.
     * Expected: the reverse ends; speed control is switched on, then the speed is sent.
     */
    @Test
    public void aForwardSpeedEndsASlowReverse() {
        launcher.reverseFlywheel(true);
        flywheelLog.clear();

        launcher.setTargetVelocity(1200.0);

        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1200.0"), flywheelLog);
        assertFalse(launcher.flywheelReversing());

        flywheelLog.clear();
        launcher.reverseFlywheel(false);
        assertTrue("nothing more to undo: " + flywheelLog, flywheelLog.isEmpty());
    }

    /** Situation: {@code stop()} while shooting. Expected: the flywheel brakes and the feeder power is zero. */
    @Test
    public void stopBrakesTheFlywheelAndStopsTheFeeder() {
        launcher.setTargetVelocity(1200.0);
        launcher.setFeederOn(true);
        flywheelLog.clear();
        feederLog.clear();

        launcher.stop();

        assertEquals(Arrays.asList("power 0.0", "mode RUN_WITHOUT_ENCODER", "power 0.0"), flywheelLog);
        assertEquals(Collections.singletonList("power 0.0"), feederLog);
        assertEquals(0.0, launcher.targetVelocity(), 0.0);
    }

    // The flywheel commands since set-up (the set-up commands are removed).
    private List<String> flywheelLogSinceSetUp() {
        List<String> afterSetUp = new ArrayList<>(flywheelLog);
        afterSetUp.removeAll(Arrays.asList("mode RUN_USING_ENCODER", "zeroPower BRAKE", "zeroPower FLOAT", "power 0.0"));
        return afterSetUp;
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
            } else if (name.equals("setZeroPowerBehavior")) {
                flywheelLog.add("zeroPower " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
    }

    private CRServo pretendFeeder() {
        return (CRServo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{CRServo.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                feederLog.add("power " + args[0]);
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
