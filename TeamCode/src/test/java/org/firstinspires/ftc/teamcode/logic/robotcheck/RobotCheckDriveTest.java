package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.DriveKind;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.StepId;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;

/** Robot Check: buttons, battery, names, wheels and Pinpoint. */
public class RobotCheckDriveTest extends RobotCheckHarness {
    // ---- the safety screen and buttons

    @Test
    public void startsOnTheSafetyScreenWithEverythingOff() {
        Run r = new Run();
        assertEquals(StepId.SAFETY, r.step());
        assertEquals("Step 0 of 12: Safety first", r.last.title);
        assertShows(r, "Robot on blocks");
        assertShows(r, "POLLEN");
        assertShows(r, "STOP");
        assertShows(r, "A start");
        assertFalse(anyOn(r.last.commands));
    }

    @Test
    public void theSafetyStepCannotBeSkippedAndNoJustWaits() {
        Run r = new Run();
        r.skip();
        assertEquals(StepId.SAFETY, r.step());
        assertShows(r, "The safety step cannot be skipped.");
        r.no();
        assertEquals(StepId.SAFETY, r.step());
        assertShows(r, "take your time");
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.SAFETY));
        r.yes();
        assertEquals(StepId.BATTERY, r.step());
        assertEquals(Verdict.PASS, r.verdict(StepId.SAFETY));
    }

    @Test
    public void aHeldButtonActsOnlyOnce() {
        Run r = new Run();
        r.wait(r.cfg.lockoutSec + 0.05);
        r.in.buttons.add(r.cfg.yes);
        r.wait(1.0);
        assertEquals(StepId.BATTERY, r.step());
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.BATTERY));
    }

    @Test
    public void aPressRightAfterAScreenChangeIsIgnored() {
        Run r = new Run();
        r.yes();
        r.press(r.cfg.yes);
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.BATTERY));
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.BATTERY));
    }

    // ---- 1. battery

    @Test
    public void batteryPassWarnAndFail() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        RobotCheckJudge j = new RobotCheckJudge(c);
        assertEquals(Verdict.PASS, j.battery(13.0).verdict);
        assertEquals(Verdict.PASS, j.battery(c.batteryPassVolts).verdict);
        assertEquals(Verdict.WARN, j.battery(c.batteryPassVolts - 0.01).verdict);
        assertEquals(Verdict.WARN, j.battery(c.batteryFailVolts).verdict);
        assertEquals(Verdict.FAIL, j.battery(c.batteryFailVolts - 0.01).verdict);
        assertContains("pass text", j.battery(13.0).detail, "13.0 volts");
        assertEquals("", j.battery(13.0).advice);
        assertContains("warn advice", j.battery(12.0).advice, "fully charged battery");
        assertContains("fail advice", j.battery(10.5).advice, "fully charged battery now");
    }

    @Test
    public void aBatteryThatCannotBeReadIsAWarning() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        RobotCheckJudge.Judgement nan = j.battery(Double.NaN);
        assertEquals(Verdict.WARN, nan.verdict);
        assertContains("detail", nan.detail, "did not report a battery voltage");
        assertContains("advice", nan.advice, "plugged in and charged");
        assertEquals(Verdict.WARN, j.battery(0.0).verdict);
    }

    @Test
    public void theBatteryStepFlowsFromReadyToResultAndCanBeRepeated() {
        Run r = new Run();
        r.yes();
        assertEquals("Step 1 of 12: Battery", r.last.title);
        assertShows(r, "Nothing moves.");
        assertShows(r, "A read, Y skip");
        r.yes();
        assertShows(r, "PASS");
        assertShows(r, "12.8 volts");
        assertShows(r, "A next, X again");
        r.in.batteryVolts = 10.0;
        r.repeat();
        assertShows(r, "A read");
        r.yes();
        assertShows(r, "FAIL");
        assertShows(r, "Fix: Put in a fully charged battery now");
        assertEquals(Verdict.FAIL, r.verdict(StepId.BATTERY));
    }

    @Test
    public void skippingTheBatteryStepRecordsSkipped() {
        Run r = new Run();
        r.yes();
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.BATTERY));
        assertContains("advice", r.check.advice(StepId.BATTERY), "Run this check again");
        assertEquals(StepId.HARDWARE_NAMES, r.step());
    }

    // ---- 2. hardware names

    @Test
    public void allNamesFoundIsAPass() {
        Run r = new Run();
        r.toStep(StepId.HARDWARE_NAMES);
        r.yes();
        assertShows(r, "PASS");
        assertShows(r, "All 12 names from HardwareNames");
    }

    @Test
    public void aMissingFeederIsAFailWithPlainAdvice() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.toStep(StepId.HARDWARE_NAMES);
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.HARDWARE_NAMES));
        assertShows(r, "The robot configuration has no device called 'feeder'");
        assertShows(r, "the feeder servo");
        assertShows(r, "continuous-rotation servo");
        assertShows(r, "Driver Station > Configure Robot");
        assertContains("advice", r.check.advice(StepId.HARDWARE_NAMES), "'feeder'");
        assertContains("advice", r.check.advice(StepId.HARDWARE_NAMES), "same spelling and capital letters");
    }

    @Test
    public void missingOptionalDevicesWarnAndMissingRequiredOnesFail() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        RobotCheckJudge.Judgement noImu = j.names(12, Arrays.asList(RobotCheckDevice.IMU));
        assertEquals(Verdict.WARN, noImu.verdict);
        assertContains("detail", noImu.detail, "Manual TeleOp field-centric drive");
        assertContains("advice", noImu.advice, "Manual TeleOp drives robot-centric only");
        assertContains("advice", noImu.advice, "README, \"Robot configuration\"");   // the README section that says how to add it
        assertEquals(Verdict.WARN, j.names(12, Arrays.asList(RobotCheckDevice.LIMELIGHT)).verdict);
        assertEquals(Verdict.WARN, j.names(12, Arrays.asList(RobotCheckDevice.SHOVEL)).verdict);
        RobotCheckJudge.Judgement two = j.names(12, Arrays.asList(RobotCheckDevice.FLYWHEEL, RobotCheckDevice.LIMELIGHT));
        assertEquals(Verdict.FAIL, two.verdict);
        assertContains("detail", two.detail, "'flywheel'");
        assertContains("detail", two.detail, "'limelight'");
        assertContains("advice", two.advice, "'flywheel', 'limelight'");
        assertFalse("only a missing imu adds the robot-centric note", two.advice.contains("robot-centric"));
    }

    // ---- 3. wheels

    @Test
    public void eachWheelSpinsAloneInOrderAndStopsByItself() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        assertEquals("Step 3 of 12: Drive wheels", r.last.title);
        assertShows(r, "Drive: Pedro");
        assertShows(r, "Next: front-left (the wheel at the FRONT on the robot's LEFT side)");
        r.wait(2.0);
        assertFalse("no motor before a press", anyOn(r.last.commands));
        int[] order = {0, 1, 2, 3};
        for (int wheel : order) {
            assertShows(r, "Next: " + RobotCheckText.wheel(wheel));
            r.wait(r.cfg.lockoutSec + 0.05);
            r.press(r.cfg.yes);
            assertEquals(wheel, r.last.commands.wheel);
            assertEquals(r.cfg.drivePower, r.last.commands.wheelPower, 1e-9);
            assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
            assertShows(r, RobotCheckText.wheel(wheel) + ": top toward FRONT?");
            r.wait(r.cfg.driveSec + 0.1);
            assertEquals(RobotCheck.NO_WHEEL, r.last.commands.wheel);
            assertFalse(anyOn(r.last.commands));
            assertShows(r, "Did the " + RobotCheckText.wheel(wheel) + " wheel turn FORWARD");
            r.yes();
        }
        assertShows(r, "PASS");
        assertShows(r, "All 4 wheels turned forward.");
        assertFalse(anyOn(r.last.commands));
    }

    @Test
    public void theBackupDriveIsTestedWithNegativePower() {
        Run r = new Run();
        r.in.driveKind = DriveKind.LEGACY;
        r.in.driveNote = "no Pinpoint";
        r.toStep(StepId.DRIVE_WHEELS);
        assertShows(r, "Drive: BACKUP (Pedro did not start: no Pinpoint)");
        r.yes();
        assertEquals(0, r.last.commands.wheel);
        assertEquals(-r.cfg.drivePower, r.last.commands.wheelPower, 1e-9);
    }

    @Test
    public void theBackupDriveNoteWorksWithoutAReason() {
        Run r = new Run();
        r.in.driveKind = DriveKind.LEGACY;
        r.toStep(StepId.DRIVE_WHEELS);
        assertShows(r, "Drive: BACKUP (Pedro did not start)");
    }

    @Test
    public void aWheelAnsweredNoTellsWhichDirectionToFlipAndWhere() {
        Run pedro = new Run();
        pedro.toStep(StepId.DRIVE_WHEELS);
        trial(pedro, pedro.cfg.driveSec, false);
        for (int i = 0; i < 3; i++) {
            trial(pedro, pedro.cfg.driveSec, true);
        }
        assertEquals(Verdict.FAIL, pedro.verdict(StepId.DRIVE_WHEELS));
        assertShows(pedro, "These wheels did not turn forward: front-left.");
        String advice = pedro.check.advice(StepId.DRIVE_WHEELS);
        assertContains("advice", advice, "pedro/Constants.java");
        assertContains("advice", advice, "drivetrainConfig");
        assertContains("advice", advice, "c.frontLeftDirection");
        assertContains("advice", advice, "FORWARD becomes REVERSE");
        assertContains("advice", advice, "DIFFERENT wheel");
        // Manual TeleOp has its own copy of the directions: the advice must name it too.
        assertContains("advice", advice, "configureMotors()");
        assertContains("advice", advice, "frontLeftMotor.setDirection");

        Run legacy = new Run();
        legacy.in.driveKind = DriveKind.LEGACY;
        legacy.toStep(StepId.DRIVE_WHEELS);
        for (int i = 0; i < 3; i++) {
            trial(legacy, legacy.cfg.driveSec, true);
        }
        trial(legacy, legacy.cfg.driveSec, false);
        String legacyAdvice = legacy.check.advice(StepId.DRIVE_WHEELS);
        assertContains("advice", legacyAdvice, "subsystems/MecanumDrive.java");
        assertContains("advice", legacyAdvice, "backRightMotor.setDirection");
        assertContains("advice", legacyAdvice, "configureMotors()");
        // The two copies must stay opposite: the backup-drive advice names Pedro's copy too.
        assertContains("advice", legacyAdvice, "pedro/Constants.java");
        assertContains("advice", legacyAdvice, "c.backRightDirection");

        Run two = new Run();
        two.toStep(StepId.DRIVE_WHEELS);
        trial(two, two.cfg.driveSec, false);
        trial(two, two.cfg.driveSec, true);
        trial(two, two.cfg.driveSec, true);
        trial(two, two.cfg.driveSec, false);
        assertShows(two, "front-left, back-right");
        assertContains("advice", two.check.advice(StepId.DRIVE_WHEELS), "c.frontLeftDirection");
        assertContains("advice", two.check.advice(StepId.DRIVE_WHEELS), "c.backRightDirection");
    }

    @Test
    public void aWheelCanBeSpunAgain() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.yes();
        r.wait(r.cfg.driveSec + 0.1);
        r.repeat();
        assertShows(r, "Next: front-left");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));
        r.yes();
        assertEquals(0, r.last.commands.wheel);
    }

    @Test
    public void noStopsARunningWheelAtOnce() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.yes();
        r.wait(0.1);
        assertTrue(anyOn(r.last.commands));
        r.press(r.cfg.no);
        assertFalse(anyOn(r.last.commands));
        assertShows(r, "Did the front-left wheel turn FORWARD");
    }

    @Test
    public void theWheelStepCanBeSkipped() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.DRIVE_WHEELS));
        assertEquals(StepId.PINPOINT, r.step());

        Run q = new Run();
        q.toStep(StepId.DRIVE_WHEELS);
        q.yes();
        q.wait(q.cfg.driveSec + 0.1);
        q.skip();
        assertEquals(Verdict.SKIPPED, q.verdict(StepId.DRIVE_WHEELS));
        assertFalse(anyOn(q.last.commands));
    }

    @Test
    public void aMissingWheelMotorFailsTheWheelStepWithoutRunningAnything() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FRONT_RIGHT_MOTOR);
        r.toStep(StepId.DRIVE_WHEELS);
        assertEquals(Verdict.FAIL, r.verdict(StepId.DRIVE_WHEELS));
        assertShows(r, "'frontRight'");
        assertShows(r, "Configure Robot");
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));
    }

    @Test
    public void commandsAreClampedToThePowerLimit() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        c.drivePower = 5.0;
        Run r = new Run(c);
        r.toStep(StepId.DRIVE_WHEELS);
        r.yes();
        assertEquals(c.powerLimit, r.last.commands.wheelPower, 1e-9);
        assertTrue(r.maxPower <= c.powerLimit + 1e-9);
    }

    // ---- 4. Pinpoint

    private static Run pinpointRun() {
        Run r = new Run();
        r.toStep(StepId.PINPOINT);
        return r;
    }

    @Test
    public void pinpointPassesAForwardPushAndAQuarterTurn() {
        Run r = pinpointRun();
        assertShows(r, "Robot on the floor");
        r.in.poseXIn = 5.0;
        r.in.poseYIn = 1.0;
        r.yes();
        r.in.poseXIn = 11.0;
        r.in.poseYIn = 1.0;
        r.tick();
        assertShows(r, "1/2");
        assertShows(r, "So far: fwd 6.0, left 0.0 in");
        r.in.poseXIn = 17.0;
        r.yes();
        assertShows(r, "2/2");
        r.in.poseHeadingRad = Math.toRadians(40.0);
        r.tick();
        assertShows(r, "So far: 40 deg");
        r.in.poseHeadingRad = Math.toRadians(88.0);
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.PINPOINT));
        assertShows(r, "Push: the Pinpoint says the robot moved 12.0 inches forward");
        assertShows(r, "Turn: the heading changed by 88 degrees");
        assertFalse(anyOn(r.last.commands));
        assertEquals(0.0, r.maxPower, 1e-9);
    }

    @Test
    public void pinpointDoesNotCareWhichAxisIsForwardOrWhereTheHeadingWraps() {
        Run r = pinpointRun();
        r.in.poseHeadingRad = Math.toRadians(90.0);
        r.yes();
        r.in.poseYIn = 12.0;
        r.yes();
        r.in.poseHeadingRad = Math.toRadians(180.0);
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.PINPOINT));

        Run w = pinpointRun();
        w.in.poseHeadingRad = Math.toRadians(170.0);
        w.yes();
        w.in.poseXIn = 12.0 * Math.cos(Math.toRadians(170.0));
        w.in.poseYIn = 12.0 * Math.sin(Math.toRadians(170.0));
        w.yes();
        w.in.poseHeadingRad = Math.toRadians(-100.0);
        w.yes();
        assertEquals(Verdict.PASS, w.verdict(StepId.PINPOINT));
    }

    @Test
    public void pinpointPushOutcomesAndAdvice() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        assertEquals(Verdict.PASS, j.pinpointPush(9.0, 0.0).verdict);
        assertEquals(Verdict.PASS, j.pinpointPush(15.0, 1.0).verdict);
        assertEquals(Verdict.FAIL, j.pinpointPush(8.9, 0.0).verdict);
        RobotCheckJudge.Judgement back = j.pinpointPush(-12.0, 0.5);
        assertEquals(Verdict.FAIL, back.verdict);
        assertContains("advice", back.advice, "c.xPodDirection");
        assertContains("advice", back.advice, "pedro/Constants.java");
        assertContains("advice", back.advice, "localizerConfig");
        RobotCheckJudge.Judgement side = j.pinpointPush(0.5, 12.0);
        assertEquals(Verdict.FAIL, side.verdict);
        assertContains("advice", side.advice, "X port");
        assertContains("advice", side.advice, "Y port");
        RobotCheckJudge.Judgement right = j.pinpointPush(0.5, -12.0);
        assertContains("advice", right.advice, "SIDEWAYS");
        RobotCheckJudge.Judgement far = j.pinpointPush(24.0, 0.0);
        assertEquals(Verdict.FAIL, far.verdict);
        assertContains("advice", far.advice, "podType");
        assertContains("advice", far.advice, "ruler");
        RobotCheckJudge.Judgement still = j.pinpointPush(0.2, 0.2);
        assertEquals(Verdict.FAIL, still.verdict);
        assertContains("advice", still.advice, "Nothing changed");
        assertContains("advice", still.advice, "OFF the blocks");
        RobotCheckJudge.Judgement crooked = j.pinpointPush(12.0, 5.0);
        assertEquals(Verdict.WARN, crooked.verdict);
        assertContains("advice", crooked.advice, "strafe (Y) pod");
        assertContains("detail", crooked.detail, "12.0 inches forward");
    }

    @Test
    public void pinpointTurnOutcomesAndAdvice() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        assertEquals(Verdict.PASS, j.pinpointTurn(90.0, 0.0).verdict);
        assertEquals(Verdict.PASS, j.pinpointTurn(75.0, 0.0).verdict);
        assertEquals(Verdict.PASS, j.pinpointTurn(105.0, 0.0).verdict);
        assertEquals(Verdict.FAIL, j.pinpointTurn(74.0, 0.0).verdict);
        RobotCheckJudge.Judgement wrong = j.pinpointTurn(-90.0, 0.0);
        assertEquals(Verdict.FAIL, wrong.verdict);
        assertContains("advice", wrong.advice, "wrong way");
        assertContains("advice", wrong.advice, "counter-clockwise");
        RobotCheckJudge.Judgement none = j.pinpointTurn(2.0, 0.0);
        assertEquals(Verdict.FAIL, none.verdict);
        assertContains("advice", none.advice, "did not change");
        RobotCheckJudge.Judgement amount = j.pinpointTurn(45.0, 0.0);
        assertEquals(Verdict.FAIL, amount.verdict);
        assertContains("advice", amount.advice, "quarter turn");
        RobotCheckJudge.Judgement drift = j.pinpointTurn(90.0, 5.0);
        assertEquals(Verdict.WARN, drift.verdict);
        assertContains("advice", drift.advice, "xPodOffset");
        assertContains("advice", drift.advice, "yPodOffset");
    }

    @Test
    public void pinpointWorstPartWins() {
        Run r = pinpointRun();
        r.yes();
        r.in.poseXIn = -12.0;
        r.yes();
        r.in.poseHeadingRad = Math.toRadians(90.0);
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertContains("advice", r.check.advice(StepId.PINPOINT), "c.xPodDirection");
        assertShows(r, "Turn: the heading changed by 90 degrees");
    }

    @Test
    public void reportingAProblemFailsThePinpointStep() {
        Run r = pinpointRun();
        r.yes();
        r.no();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertShows(r, "You reported that the pose did not follow the push.");

        Run s = pinpointRun();
        s.yes();
        s.in.poseXIn = 12.0;
        s.yes();
        s.no();
        assertEquals(Verdict.FAIL, s.verdict(StepId.PINPOINT));
        assertShows(s, "Push: the Pinpoint says the robot moved 12.0 inches forward");
        assertShows(s, "You reported that the heading did not follow the turn.");
    }

    @Test
    public void pinpointFaultsFailImmediatelyWithTheRightAdvice() {
        String[][] cases = {
                {"FAULT_X_POD_NOT_DETECTED", "X port"},
                {"FAULT_Y_POD_NOT_DETECTED", "Y port"},
                {"FAULT_NO_PODS_DETECTED", "both odometry pod cables"},
                {"FAULT_IMU_RUNAWAY", "keep it still"},
                {"FAULT_BAD_READ", "Pinpoint's cable"}};
        for (String[] c : cases) {
            Run r = pinpointRun();
            r.in.pinpointStatus = c[0];
            r.yes();
            assertEquals(c[0], Verdict.FAIL, r.verdict(StepId.PINPOINT));
            assertShows(r, "it says " + c[0]);
            assertContains(c[0], r.check.advice(StepId.PINPOINT), c[1]);
        }
        Run ok = pinpointRun();
        ok.in.pinpointStatus = "READY";
        ok.yes();
        assertNotShows(ok, "Result:");
        assertShows(ok, "Pinpoint: READY");
    }

    @Test
    public void pinpointThatCannotStartOrIsMissingFails() {
        Run r = pinpointRun();
        r.in.poseAvailable = false;
        r.in.poseProblem = "no device";
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertShows(r, "Pedro could not start the Pinpoint (no device)");
        assertContains("advice", r.check.advice(StepId.PINPOINT), "named 'pinpoint'");

        Run m = new Run();
        m.in.present.remove(RobotCheckDevice.PINPOINT);
        m.toStep(StepId.PINPOINT);
        m.yes();
        assertEquals(Verdict.FAIL, m.verdict(StepId.PINPOINT));
        assertShows(m, "'pinpoint'");
    }

    @Test
    public void aPoseThatDisappearsMidStepFails() {
        Run r = pinpointRun();
        r.yes();
        r.in.poseAvailable = false;
        r.in.poseProblem = "";
        r.tick();
        assertShows(r, "No pose: Pinpoint did not start");
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertShows(r, "Pedro could not start the Pinpoint, so the robot does not know where it is.");
    }

    @Test
    public void pinpointCanBeSkipped() {
        Run r = pinpointRun();
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.PINPOINT));
        Run s = pinpointRun();
        s.yes();
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.PINPOINT));
    }
}
