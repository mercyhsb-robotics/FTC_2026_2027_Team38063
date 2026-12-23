package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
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

    @Test
    public void theBrakeSettingCannotBeChangedOnKinetic() throws Exception {
        Field f = BioBuzzConstants.Shooter.class.getField("FLYWHEEL_BRAKE_ON_STOP");
        assertTrue("Shooter.FLYWHEEL_BRAKE_ON_STOP must be final (team rule: the flywheel must BRAKE)", Modifier.isFinal(f.getModifiers()));
        assertTrue(f.getBoolean(null));
    }

    @Test
    public void theShippedSettingBrakesTheFlywheel() {
        assertTrue("Shooter.FLYWHEEL_BRAKE_ON_STOP must be true: a coasting flywheel threw out a POLLEN that was not meant to be shot",
                BioBuzzConstants.Shooter.FLYWHEEL_BRAKE_ON_STOP);
        assertTrue("the flywheel must be set to BRAKE: " + flywheelLog, flywheelLog.contains("zeroPower BRAKE"));
        assertEquals(Collections.singletonList("power 0.0"), feederLog);
    }

    @Test
    public void letGoOfShootBrakesInPlainPowerMode() {
        launcher.setTargetVelocity(1200.0);
        assertEquals(Collections.singletonList("velocity 1200.0"), flywheelLogSinceSetUp());
        flywheelLog.clear();

        launcher.setTargetVelocity(0.0);

        assertEquals(Arrays.asList("power 0.0", "mode RUN_WITHOUT_ENCODER", "power 0.0"), flywheelLog);
    }

    @Test
    public void shootingAgainSwitchesSpeedControlBackOn() {
        launcher.setTargetVelocity(1200.0);
        launcher.setTargetVelocity(0.0);
        flywheelLog.clear();

        launcher.setTargetVelocity(1250.0);

        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1250.0"), flywheelLog);
    }

    @Test
    public void repeatedStopsAreNotResent() {
        launcher.setTargetVelocity(1200.0);
        launcher.setTargetVelocity(0.0);
        flywheelLog.clear();

        launcher.setTargetVelocity(0.0);
        launcher.setTargetVelocity(0.0);

        assertTrue(flywheelLog.toString(), flywheelLog.isEmpty());
    }

    @Test
    public void clearingAJamEndsWithABrake() {
        launcher.setTargetVelocity(1200.0);
        flywheelLog.clear();

        launcher.reverseFlywheel(true);
        assertEquals("power " + (-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER), flywheelLog.get(flywheelLog.size() - 1));

        flywheelLog.clear();
        launcher.reverseFlywheel(false);
        assertEquals(Collections.singletonList("power 0.0"), flywheelLog);

        flywheelLog.clear();
        launcher.setTargetVelocity(1200.0);
        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1200.0"), flywheelLog);
    }

    @Test
    public void aForwardSpeedEndsASlowReverse() {
        launcher.reverseFlywheel(true);
        flywheelLog.clear();

        launcher.setTargetVelocity(1200.0);

        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1200.0"), flywheelLog);

        flywheelLog.clear();
        launcher.reverseFlywheel(false);
        assertTrue("nothing more to undo: " + flywheelLog, flywheelLog.isEmpty());
    }

    @Test
    public void stopBrakesTheFlywheelAndStopsTheFeeder() {
        launcher.setTargetVelocity(1200.0);
        launcher.setFeederOn(true);
        flywheelLog.clear();
        feederLog.clear();

        launcher.stop();

        assertEquals(Arrays.asList("power 0.0", "mode RUN_WITHOUT_ENCODER", "power 0.0"), flywheelLog);
        assertEquals(Collections.singletonList("power 0.0"), feederLog);

        flywheelLog.clear();
        launcher.setTargetVelocity(1200.0);      // the stop forgot the old target, so it is sent again
        assertEquals(Arrays.asList("mode RUN_USING_ENCODER", "velocity 1200.0"), flywheelLog);
    }

    // The flywheel commands since set-up (the set-up commands are removed).
    private List<String> flywheelLogSinceSetUp() {
        List<String> afterSetUp = new ArrayList<>(flywheelLog);
        afterSetUp.removeAll(Arrays.asList("mode RUN_USING_ENCODER", "zeroPower BRAKE", "zeroPower FLOAT", "power 0.0"));
        return afterSetUp;
    }

    private DcMotorEx pretendFlywheel() {
        return Pretend.device(DcMotorEx.class, (proxy, method, args) -> {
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
            return null;
        });
    }

    private CRServo pretendFeeder() {
        return Pretend.device(CRServo.class, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                feederLog.add("power " + args[0]);
            }
            return null;
        });
    }
}
