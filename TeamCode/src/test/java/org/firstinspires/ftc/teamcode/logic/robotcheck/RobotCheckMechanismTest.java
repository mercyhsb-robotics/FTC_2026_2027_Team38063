package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.regex.Pattern;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.DriveKind;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.StepId;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;

/** Robot Check: intake, flywheel, feeder, gate, shovel and motor encoders. */
public class RobotCheckMechanismTest extends RobotCheckHarness {
    // ---- 5. intake

    @Test
    public void theIntakeRollerRunsAlone() {
        Run r = new Run();
        r.toStep(StepId.INTAKE);
        assertEquals("Step 5 of 12: Intake", r.last.title);
        assertShows(r, "front roller motor");
        assertNotShows(r, "corner");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));

        r.yes();
        assertEquals(r.cfg.intakeMotorPower, r.last.commands.intakeMotorPower, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        assertFalse("the shovel stays stowed", r.last.commands.shovelExtended);
        r.wait(r.cfg.intakeSec + 0.1);
        assertFalse(anyOn(r.last.commands));
        assertShows(r, "Did the front roller motor");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.INTAKE));
        assertShows(r, "The front roller pulled inward.");
    }

    @Test
    public void theIntakeRollerAnsweredNoGivesItsAdvice() {
        Run r = new Run();
        r.toStep(StepId.INTAKE);
        trial(r, r.cfg.intakeSec, false);
        assertEquals(Verdict.FAIL, r.verdict(StepId.INTAKE));
        assertContains("advice", r.check.advice(StepId.INTAKE), "Intake.java");
        assertContains("advice", r.check.advice(StepId.INTAKE), "intakeMotor");
        assertContains("advice", r.check.advice(StepId.INTAKE), "did not pull inward");
        assertContains("advice", r.check.advice(StepId.INTAKE), "intakeMotor.setDirection(DcMotor.Direction.REVERSE)");
        // configure(): the method this check runs too, so the fix is what the check tests.
        assertContains("advice", r.check.advice(StepId.INTAKE), "at the end of configure()");
    }

    @Test
    public void aMissingIntakeMotorIsReportedNotRun() {
        Run all = new Run();
        all.in.present.remove(RobotCheckDevice.INTAKE_MOTOR);
        all.toStep(StepId.INTAKE);
        assertEquals(Verdict.FAIL, all.verdict(StepId.INTAKE));
        assertShows(all, "not tested: 'intakeMotor' is missing");
        all.wait(1.0);
        assertFalse(anyOn(all.last.commands));
    }

    @Test
    public void intakeCanBeSkipped() {
        Run r = new Run();
        r.toStep(StepId.INTAKE);
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.INTAKE));
        assertFalse(anyOn(r.last.commands));
    }

    // ---- 6. flywheel

    @Test
    public void flywheelPassesWhenItReachesTheWindowAndThenStops() {
        Run r = new Run();
        r.toStep(StepId.FLYWHEEL);
        assertEquals("Step 6 of 12: Flywheel", r.last.title);
        double target = r.cfg.flywheelTargetTps;   // the shoot speed (changes with the flywheel), ticks/s
        assertShows(r, String.format(java.util.Locale.ROOT, "Spins up to %.0f ticks/s", target));
        java.util.regex.Matcher w = Pattern.compile("([0-9]+)-([0-9]+) ticks/s").matcher(r.text());
        assertTrue("the pass window is shown: " + r.text(), w.find());
        assertTrue("the window is around the target", Double.parseDouble(w.group(1)) < target - 10.0 && Double.parseDouble(w.group(2)) > target);
        r.wait(1.0);
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);
        r.yes();
        assertEquals(target, r.last.commands.flywheelTps, 1e-9);
        r.in.flywheelTps = 600.0;
        r.wait(0.3);
        assertShows(r, "Flywheel 600 ticks/s");
        assertEquals(target, r.last.commands.flywheelTps, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        r.in.flywheelTps = target - 10.0;
        r.wait(0.3);
        assertEquals(Verdict.PASS, r.verdict(StepId.FLYWHEEL));
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);
        assertShows(r, String.format(java.util.Locale.ROOT, "The flywheel reached %.0f ticks per second", target - 10.0));
    }

    @Test
    public void flywheelSpeedOnlyPassingThroughTheWindowDoesNotPass() {
        Run r = new Run();
        r.toStep(StepId.FLYWHEEL);
        r.yes();
        r.in.flywheelTps = 1150.0;
        r.tick();
        r.in.flywheelTps = 500.0;
        r.wait(0.5);
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.FLYWHEEL));
    }

    @Test
    public void flywheelFailuresGiveTheRightAdviceAndAlwaysStop() {
        Run slow = new Run();
        slow.toStep(StepId.FLYWHEEL);
        slow.yes();
        slow.in.flywheelTps = 800.0;
        slow.wait(slow.cfg.flywheelTimeoutSec + 0.2);
        assertEquals(Verdict.FAIL, slow.verdict(StepId.FLYWHEEL));
        assertShows(slow, "too slow");
        assertContains("advice", slow.check.advice(StepId.FLYWHEEL), "FLYWHEEL_PIDF_P");
        assertContains("advice", slow.check.advice(StepId.FLYWHEEL), "battery");
        assertEquals(0.0, slow.last.commands.flywheelTps, 1e-9);

        Run still = new Run();
        still.toStep(StepId.FLYWHEEL);
        still.yes();
        still.in.flywheelTps = 0.0;
        still.wait(still.cfg.flywheelTimeoutSec + 0.2);
        assertEquals(Verdict.FAIL, still.verdict(StepId.FLYWHEEL));
        assertShows(still, "did not turn");
        assertContains("advice", still.check.advice(StepId.FLYWHEEL), "motor's cable");
        assertContains("advice", still.check.advice(StepId.FLYWHEEL), "'flywheel'");
        // A loose encoder cable reads 0 while the wheel spins fast: the advice names that cable too.
        assertContains("advice", still.check.advice(StepId.FLYWHEEL), "4-pin encoder cable");
        assertEquals(0.0, still.last.commands.flywheelTps, 1e-9);

        Run back = new Run();
        back.toStep(StepId.FLYWHEEL);
        back.yes();
        back.in.flywheelTps = -900.0;
        back.wait(back.cfg.flywheelTimeoutSec + 0.2);
        assertEquals(Verdict.FAIL, back.verdict(StepId.FLYWHEEL));
        assertShows(back, "WRONG WAY");
        assertContains("advice", back.check.advice(StepId.FLYWHEEL), "Launcher.java");
        assertContains("advice", back.check.advice(StepId.FLYWHEEL), "setDirection");
        assertEquals(0.0, back.last.commands.flywheelTps, 1e-9);
    }

    @Test
    public void flywheelCanBeStoppedEarly() {
        Run r = new Run();
        r.toStep(StepId.FLYWHEEL);
        r.yes();
        r.in.flywheelTps = 400.0;
        r.wait(0.5);
        r.press(r.cfg.no);
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);
        assertEquals(Verdict.FAIL, r.verdict(StepId.FLYWHEEL));
        assertShows(r, "You stopped the flywheel before it reached speed");
    }

    @Test
    public void flywheelStepNeedsBothShooterNamesAndCanBeSkipped() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.toStep(StepId.FLYWHEEL);
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.FLYWHEEL));
        assertShows(r, "'feeder'");
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);

        Run s = new Run();
        s.toStep(StepId.FLYWHEEL);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.FLYWHEEL));
    }

    // ---- 7. feeder

    @Test
    public void feederRunsForwardThenBackwardThenStops() {
        Run r = new Run();
        r.toStep(StepId.FEEDER);
        assertEquals("Step 7 of 12: Feeder", r.last.title);
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));
        r.yes();
        r.wait(0.5);
        assertEquals(r.cfg.feederPower, r.last.commands.feederPower, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        assertShows(r, "Feeder FORWARD");
        r.wait(r.cfg.feederForwardSec - 0.4);
        assertEquals(-r.cfg.feederPower, r.last.commands.feederPower, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        assertShows(r, "Feeder BACK");
        r.wait(r.cfg.feederReverseSec + 0.1);
        assertFalse(anyOn(r.last.commands));
        assertShows(r, "Did the feeder turn forward");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.FEEDER));
    }

    @Test
    public void feederNoSaysWhichConstantToFlip() {
        for (boolean inverted : new boolean[]{false, true}) {
            RobotCheckConfig c = RobotCheckConfig.fromConstants();
            c.feederInverted = inverted;
            Run r = new Run(c);
            r.toStep(StepId.FEEDER);
            trial(r, c.feederForwardSec + c.feederReverseSec, false);
            assertEquals(Verdict.FAIL, r.verdict(StepId.FEEDER));
            assertContains("advice", r.check.advice(StepId.FEEDER), "FEEDER_INVERTED from " + inverted + " to " + !inverted);
            assertContains("advice", r.check.advice(StepId.FEEDER), "continuous-rotation servo");
        }
    }

    @Test
    public void feederMissingFailsAndFeederCanBeSkipped() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.toStep(StepId.FEEDER);
        assertEquals(Verdict.FAIL, r.verdict(StepId.FEEDER));
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));

        Run s = new Run();
        s.toStep(StepId.FEEDER);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.FEEDER));
    }

    // ---- 8. gate arm

    @Test
    public void gateOpensThenClosesThenAsks() {
        Run r = new Run();
        r.toStep(StepId.GATE);
        assertEquals("Step 8 of 12: Gate arm", r.last.title);
        assertShows(r, "Gate opens (60 deg)");
        assertShows(r, "closes (20 deg)");
        assertShows(r, "Gate opens");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));
        r.yes();
        assertTrue(r.last.commands.gateOpen);
        assertShows(r, "Gate opening");
        r.wait(r.cfg.gateOpenSec);
        assertTrue(r.last.commands.gateOpen);
        assertShows(r, "Gate OPEN");
        r.wait(r.cfg.gateHoldSec);
        assertFalse(r.last.commands.gateOpen);
        assertShows(r, "Gate CLOSED");
        r.wait(r.cfg.gateClosedSec);
        assertFalse(anyOn(r.last.commands));
        assertShows(r, "Did the gate open and close?");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.GATE));
        assertEquals(0.0, r.maxPower, 1e-9);
    }

    @Test
    public void noClosesTheGateAtOnce() {
        Run r = new Run();
        r.toStep(StepId.GATE);
        r.yes();
        r.wait(0.1);
        assertTrue(r.last.commands.gateOpen);
        r.press(r.cfg.no);
        assertFalse(r.last.commands.gateOpen);
        assertShows(r, "Did the gate open");
    }

    @Test
    public void gateNoGivesSetupAdvice() {
        Run r = new Run();
        r.toStep(StepId.GATE);
        trial(r, r.cfg.gateOpenSec + r.cfg.gateHoldSec + r.cfg.gateClosedSec, false);
        assertEquals(Verdict.FAIL, r.verdict(StepId.GATE));
        String advice = r.check.advice(StepId.GATE);
        assertContains("advice", advice, "servo port 4");
        assertContains("advice", advice, "'gate' is a Servo");
        assertContains("advice", advice, "Gate Servo Setup");
        assertContains("advice", advice, "LEFT_IS_LOWER_POSITION");
    }

    @Test
    public void gateMissingWarnsAndGateCanBeSkipped() {
        Run n = new Run();
        n.in.present.remove(RobotCheckDevice.GATE);
        n.toStep(StepId.HARDWARE_NAMES);
        n.yes();
        assertEquals(Verdict.WARN, n.verdict(StepId.HARDWARE_NAMES));
        assertShows(n, "no device called 'gate'");
        assertShows(n, "servo (a normal Servo, not continuous rotation)");

        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.GATE);
        r.toStep(StepId.GATE);
        assertEquals(Verdict.WARN, r.verdict(StepId.GATE));
        assertContains("advice", r.check.advice(StepId.GATE), "servo port 4");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));

        Run s = new Run();
        s.toStep(StepId.GATE);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.GATE));
        assertEquals(StepId.SHOVEL, s.step());
    }

    // ---- 9. shovel

    @Test
    public void shovelSwingsOutHoldsThenStowsThenAsks() {
        Run r = new Run();
        r.toStep(StepId.SHOVEL);
        assertEquals("Step 9 of 12: Shovel", r.last.title);
        assertShows(r, "Shovel swings out");
        assertShows(r, "must not flop");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));
        r.yes();
        assertTrue(r.last.commands.shovelExtended);
        assertShows(r, "swinging out");
        r.wait(r.cfg.shovelExtendSec);
        assertTrue(r.last.commands.shovelExtended);
        assertShows(r, "OUT, holding");
        r.wait(r.cfg.shovelHoldSec);
        assertFalse(r.last.commands.shovelExtended);
        assertShows(r, "Shovel STOWED");
        r.wait(r.cfg.shovelStowedSec);
        assertFalse(anyOn(r.last.commands));
        assertShows(r, "Did the shovel swing out, hold firm and stow?");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.SHOVEL));
        assertEquals(0.0, r.maxPower, 1e-9);
    }

    @Test
    public void noStowsTheShovelAtOnce() {
        Run r = new Run();
        r.toStep(StepId.SHOVEL);
        r.yes();
        r.wait(0.1);
        assertTrue(r.last.commands.shovelExtended);
        r.press(r.cfg.no);
        assertFalse(r.last.commands.shovelExtended);
        assertShows(r, "Did the shovel swing out");
    }

    @Test
    public void shovelNoGivesSetupAdvice() {
        Run r = new Run();
        r.toStep(StepId.SHOVEL);
        trial(r, r.cfg.shovelExtendSec + r.cfg.shovelHoldSec + r.cfg.shovelStowedSec, false);
        assertEquals(Verdict.FAIL, r.verdict(StepId.SHOVEL));
        String advice = r.check.advice(StepId.SHOVEL);
        assertContains("advice", advice, "servo port 3");
        assertContains("advice", advice, "'shovel' is a Servo");
        assertContains("advice", advice, "\"S\" (servo mode)");
        assertContains("advice", advice, "Shovel Servo Setup");
        assertContains("advice", advice, "FORWARD_IS_HIGHER_POSITION");
        assertContains("advice", advice, "EXTENDED_DEG");
    }

    @Test
    public void shovelMissingWarnsAndShovelCanBeSkipped() {
        Run n = new Run();
        n.in.present.remove(RobotCheckDevice.SHOVEL);
        n.toStep(StepId.HARDWARE_NAMES);
        n.yes();
        assertEquals(Verdict.WARN, n.verdict(StepId.HARDWARE_NAMES));
        assertShows(n, "no device called 'shovel'");

        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.SHOVEL);
        r.toStep(StepId.SHOVEL);
        assertEquals(Verdict.WARN, r.verdict(StepId.SHOVEL));
        assertContains("advice", r.check.advice(StepId.SHOVEL), "servo port 3");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));

        Run s = new Run();
        s.toStep(StepId.SHOVEL);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.SHOVEL));
        assertEquals(StepId.LIMELIGHT, s.step());
    }

    // ---- wheel and roller encoders

    @Test
    public void anEncoderIsSilentOnlyBelowTheLimit() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        RobotCheckJudge j = new RobotCheckJudge(c);
        assertTrue(j.encoderSilent(0.0));
        assertTrue(j.encoderSilent(c.encoderSilentTps - 0.1));
        assertFalse(j.encoderSilent(c.encoderSilentTps));
        assertFalse(j.encoderSilent(500.0));
        assertFalse(j.encoderSilent(Double.NaN));
    }

    @Test
    public void aSilentEncoderTurnsTheStepIntoAFail() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        String name = RobotCheckDevice.FRONT_RIGHT_MOTOR.configName;
        RobotCheckJudge.Judgement pass = j.wheels(new boolean[]{true, true, true, true}, DriveKind.PEDRO);
        RobotCheckJudge.Judgement out = j.withSilentEncoders(pass, Arrays.asList(RobotCheckDevice.FRONT_RIGHT_MOTOR));
        assertEquals(Verdict.FAIL, out.verdict);
        assertContains("advice", out.advice, "Encoder cable of '" + name + "' not reporting; it will run away in Manual TeleOp");
        assertContains("detail", out.detail, "'" + name + "'");
        assertNotEquals(pass.detail, out.detail);

        RobotCheckJudge.Judgement bad = j.wheels(new boolean[]{false, true, true, true}, DriveKind.PEDRO);
        RobotCheckJudge.Judgement both = j.withSilentEncoders(bad, Arrays.asList(RobotCheckDevice.FRONT_RIGHT_MOTOR));
        assertEquals(Verdict.FAIL, both.verdict);
        assertContains("advice", both.advice, "not reporting");
        assertContains("advice", both.advice, "c.frontLeftDirection");
        assertContains("detail", both.detail, "front-left");

        assertTrue(pass == j.withSilentEncoders(pass, new ArrayList<RobotCheckDevice>()));
    }

    @Test
    public void theWheelTestFailsAWheelWhoseEncoderStaysAtZero() {
        Run r = new Run();
        Arrays.fill(r.in.wheelTps, 500.0);
        r.in.wheelTps[2] = 0.0;
        r.toStep(StepId.DRIVE_WHEELS);
        passWheels(r);
        assertEquals(Verdict.FAIL, r.verdict(StepId.DRIVE_WHEELS));
        assertContains("advice", r.check.advice(StepId.DRIVE_WHEELS),
                "Encoder cable of '" + RobotCheckDevice.FRONT_RIGHT_MOTOR.configName + "' not reporting");
        assertFalse(r.check.advice(StepId.DRIVE_WHEELS).contains(RobotCheckDevice.FRONT_LEFT_MOTOR.configName + "'"));

        Run good = new Run();
        Arrays.fill(good.in.wheelTps, -500.0);
        good.toStep(StepId.DRIVE_WHEELS);
        passWheels(good);
        assertEquals(Verdict.PASS, good.verdict(StepId.DRIVE_WHEELS));
    }

    @Test
    public void aWheelThatDidNotRunIsNotJudgedOnItsEncoder() {
        Run r = new Run();
        Arrays.fill(r.in.wheelTps, 0.0);
        r.toStep(StepId.DRIVE_WHEELS);
        trial(r, r.cfg.driveSec, false);
        for (int i = 0; i < 3; i++) {
            // Stopped at once with the no button: the encoder was never read.
            r.yes();
            r.press(r.cfg.no);
            r.yes();
        }
        assertEquals(Verdict.FAIL, r.verdict(StepId.DRIVE_WHEELS));
        assertFalse(r.check.advice(StepId.DRIVE_WHEELS), r.check.advice(StepId.DRIVE_WHEELS).contains("not reporting"));
    }

    @Test
    public void theIntakeTestFailsARollerWhoseEncoderStaysAtZero() {
        Run r = new Run();
        r.in.intakeMotorTps = 0.0;
        r.toStep(StepId.INTAKE);
        passIntake(r);
        assertEquals(Verdict.FAIL, r.verdict(StepId.INTAKE));
        String advice = r.check.advice(StepId.INTAKE);
        assertContains("advice", advice, "Encoder cable of '" + RobotCheckDevice.INTAKE_MOTOR.configName + "' not reporting");
        assertContains("advice", advice, "run away in Manual TeleOp");

        Run good = new Run();
        good.in.intakeMotorTps = 300.0;
        good.toStep(StepId.INTAKE);
        passIntake(good);
        assertEquals(Verdict.PASS, good.verdict(StepId.INTAKE));
    }
}
