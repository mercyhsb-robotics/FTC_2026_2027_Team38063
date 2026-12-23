package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Tests that the flywheel PIDF gains can be tuned live: Launcher sends them to the hub at INIT, and again only when one of the
 * 4 gains changed (so a match, where nothing changes, has no extra hub writes). Pretend motors record the commands.
 */
public class LauncherGainsTest {
    // Every setPIDFCoefficients call, as "MODE p i d f".
    private final List<String> pidfLog = new ArrayList<>();
    private Launcher launcher;

    // The shipped values, put back after each test.
    private boolean savedApply;
    private double savedP;
    private double savedI;
    private double savedD;
    private double savedF;

    @Before
    public void setUp() {
        savedApply = BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF;
        savedP = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P;
        savedI = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_I;
        savedD = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_D;
        savedF = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F;
        launcher = new Launcher();
    }

    @After
    public void restoreConstants() {
        BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF = savedApply;
        BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P = savedP;
        BioBuzzConstants.Shooter.FLYWHEEL_PIDF_I = savedI;
        BioBuzzConstants.Shooter.FLYWHEEL_PIDF_D = savedD;
        BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F = savedF;
    }

    @Test
    public void setUpSendsTheGainsOnce() {
        BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF = true;
        launcher.configure(pretendFlywheel(), pretendFeeder());

        assertEquals(1, pidfLog.size());
        assertEquals(entry(savedP, savedI, savedD, savedF), pidfLog.get(0));
    }

    @Test
    public void unchangedGainsAreNotResent() {
        BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF = true;
        launcher.configure(pretendFlywheel(), pretendFeeder());

        for (int loop = 0; loop < 10; loop++) {
            launcher.velocity();
        }

        assertEquals(pidfLog.toString(), 1, pidfLog.size());
    }

    @Test
    public void aChangedGainIsSentOnTheNextLoop() {
        BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF = true;
        launcher.configure(pretendFlywheel(), pretendFeeder());

        BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P = savedP + 5.0;
        launcher.velocity();
        launcher.velocity();

        assertEquals(pidfLog.toString(), 2, pidfLog.size());
        assertEquals(entry(savedP + 5.0, savedI, savedD, savedF), pidfLog.get(1));
    }

    @Test
    public void applyOffSendsNothing() {
        BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF = false;
        launcher.configure(pretendFlywheel(), pretendFeeder());

        BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F = savedF + 1.0;
        launcher.velocity();

        assertTrue(pidfLog.toString(), pidfLog.isEmpty());
    }

    // One log line, as the pretend motor writes it.
    private static String entry(double p, double i, double d, double f) {
        return DcMotor.RunMode.RUN_USING_ENCODER + " " + p + " " + i + " " + d + " " + f;
    }

    private DcMotorEx pretendFlywheel() {
        return Pretend.device(DcMotorEx.class, (proxy, method, args) -> {
            if (method.getName().equals("setPIDFCoefficients")) {
                PIDFCoefficients c = (PIDFCoefficients) args[1];
                pidfLog.add(args[0] + " " + c.p + " " + c.i + " " + c.d + " " + c.f);
            }
            return null;
        });
    }

    private CRServo pretendFeeder() {
        return Pretend.device(CRServo.class, (proxy, method, args) -> null);
    }
}
