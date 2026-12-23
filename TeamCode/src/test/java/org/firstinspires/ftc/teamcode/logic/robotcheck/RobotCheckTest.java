package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Pattern;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.StepId;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/** Robot Check: camera, gamepad, summary, screen text, safety and settings. */
public class RobotCheckTest extends RobotCheckHarness {
    // ---- 10. Limelight

    private static Run limelightRun() {
        Run r = new Run();
        r.toStep(StepId.LIMELIGHT);
        r.autoFrames = true;
        r.in.frame = frame(VisionFrame.Status.OK, r.t);
        return r;
    }

    @Test
    public void limelightPassesWhenAHiveTagIsSeen() {
        Run r = limelightRun();
        assertEquals("Step 10 of 12: Limelight camera", r.last.title);
        r.yes();
        assertShows(r, "Checking camera");
        r.wait(r.cfg.limelightCheckSec + 0.2);
        assertShows(r, "Hold a HIVE tag (30-45)");
        assertShows(r, "No tag yet");
        r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(34));
        r.tick();
        assertEquals(Verdict.PASS, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "Saw HIVE tag number 34");
        assertShows(r, "tx = 5.0 degrees");
        assertShows(r, "ty = -2.0 degrees");
        assertFalse(anyOn(r.last.commands));
    }

    @Test
    public void onlyHiveTagIdsCount() {
        for (int id : new int[]{30, 45}) {
            Run r = limelightRun();
            r.yes();
            r.wait(r.cfg.limelightCheckSec + 0.2);
            r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(id));
            r.tick();
            assertEquals("id " + id, Verdict.PASS, r.verdict(StepId.LIMELIGHT));
        }
        for (int id : new int[]{29, 46}) {
            Run r = limelightRun();
            r.yes();
            r.wait(r.cfg.limelightCheckSec + 0.2);
            r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(id));
            r.wait(r.cfg.limelightTagTimeoutSec + 0.5);
            assertEquals("id " + id, Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
            assertShows(r, "tag number " + id + ", which is not a HIVE tag (HIVE tags are 30 to 45)");
            assertContains("advice", r.check.advice(StepId.LIMELIGHT), "ID filter");
        }
    }

    @Test
    public void aTagWithoutDistanceIsAWarning() {
        Run r = limelightRun();
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        r.in.frame = frame(VisionFrame.Status.OK, r.t, TagObservation.bearingOnly(34, 1.0, 2.0, 1.0, 0.0));
        r.tick();
        assertEquals(Verdict.WARN, r.verdict(StepId.LIMELIGHT));
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "Full 3D");
    }

    @Test
    public void noTagFailsWithCameraAdvice() {
        Run r = limelightRun();
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        r.wait(r.cfg.limelightTagTimeoutSec + 0.5);
        assertEquals(Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "did not see any tag in 20 seconds.");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "marker size 82.55 millimeters");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "exposure");

        Run g = limelightRun();
        g.yes();
        g.wait(g.cfg.limelightCheckSec + 0.2);
        g.no();
        assertEquals(Verdict.FAIL, g.verdict(StepId.LIMELIGHT));
        assertShows(g, "you pressed the problem button");
    }

    @Test
    public void aMissingLimelightIsAWarningNotACrash() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.LIMELIGHT);
        r.in.visionConnected = false;
        r.toStep(StepId.LIMELIGHT);
        r.yes();
        assertEquals(Verdict.WARN, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "The robot configuration has no Limelight called 'limelight'");
        assertShows(r, "still drives and shoots without it");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "Configure Robot");
        r.yes();
        assertEquals(StepId.GAMEPAD, r.step());

        Run c = new Run();
        c.in.visionConnected = false;
        c.toStep(StepId.LIMELIGHT);
        c.yes();
        c.wait(c.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.WARN, c.verdict(StepId.LIMELIGHT));
        assertShows(c, "Control Hub cannot reach it");
        assertContains("advice", c.check.advice(StepId.LIMELIGHT), "USB-C cable");
    }

    @Test
    public void aCameraWithNoNewPicturesFails() {
        Run r = new Run();
        r.toStep(StepId.LIMELIGHT);
        r.in.frame = frame(VisionFrame.Status.OK, r.t);
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "only 0 new pictures arrived in 1.0 seconds (at least 3 are needed)");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "USB cable");

        Run n = new Run();
        n.toStep(StepId.LIMELIGHT);
        n.in.frame = frame(VisionFrame.Status.NO_RESULT, n.t);
        n.yes();
        n.wait(n.cfg.limelightCheckSec + 0.2);
        assertContains("advice", n.check.advice(StepId.LIMELIGHT), "20 seconds");
    }

    @Test
    public void aWrongPipelineOrStalePicturesFail() {
        Run r = limelightRun();
        r.in.frame = frame(VisionFrame.Status.WRONG_PIPELINE, r.t);
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "not running pipeline 0");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "http://limelight.local:5801");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "still starting");

        Run s = limelightRun();
        s.in.frame = frame(VisionFrame.Status.STALE, s.t);
        s.yes();
        s.wait(s.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.FAIL, s.verdict(StepId.LIMELIGHT));
        assertShows(s, "too old or frozen (status STALE)");

        Run f = limelightRun();
        f.in.frame = frame(VisionFrame.Status.STALLED, f.t);
        f.yes();
        f.wait(f.cfg.limelightCheckSec + 0.2);
        assertShows(f, "too old or frozen (status STALLED)");
    }

    @Test
    public void limelightCanBeSkipped() {
        Run r = limelightRun();
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.LIMELIGHT));
        Run s = limelightRun();
        s.yes();
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.LIMELIGHT));
    }

    // ---- 11. gamepad

    @Test
    public void gamepadPassesWhenEveryControlWasSeen() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        assertEquals("Step 11 of 12: Gamepad", r.last.title);
        r.in.gamepadType = "SONY_PS4";
        r.yes();
        assertShows(r, "SEEN 0/14.");
        r.in.buttons.add(Button.X);
        r.in.leftTrigger = true;
        r.tick();
        assertShows(r, "Pressing: X, left trigger (LT)");
        assertShows(r, "SEEN 2/14.");
        assertShows(r, "SEEN ");
        r.in.buttons.clear();
        r.in.leftTrigger = false;
        r.tick();
        passGamepadRest(r);
        assertEquals(Verdict.PASS, r.verdict(StepId.GAMEPAD));
        assertShows(r, "All 14 controls");
    }

    /** Presses everything except X and the left trigger (already seen). */
    private static void passGamepadRest(Run r) {
        for (Button b : r.cfg.gamepadButtons) {
            if (b != Button.X) {
                r.wait(0.1);
                r.press(b);
            }
        }
        r.wait(0.1);
        r.in.rightTrigger = true;
        r.tick();
        r.in.rightTrigger = false;
        r.tick();
    }

    @Test
    public void inTheGamepadStepTheAnswerButtonsOnlyGetTested() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.yes();
        r.go(r.cfg.skip);
        r.go(r.cfg.no);
        r.go(r.cfg.repeat);
        assertEquals(StepId.GAMEPAD, r.step());
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.GAMEPAD));
        assertShows(r, "SEEN 3/14.");
    }

    @Test
    public void finishingEarlyListsTheControlsThatWereNotSeen() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.wait(r.cfg.lockoutSec + 0.05);
        r.in.buttons.add(r.cfg.yes);
        r.wait(0.5);
        r.in.buttons.remove(r.cfg.yes);
        r.tick();
        r.press(Button.DPAD_UP);
        r.go(r.cfg.gamepadFinish);
        assertEquals(Verdict.FAIL, r.verdict(StepId.GAMEPAD));
        String detail = r.check.detail(StepId.GAMEPAD);
        assertContains("detail", detail, "These controls were not seen:");
        assertContains("detail", detail, "B");
        assertContains("detail", detail, "left bumper (LB)");
        assertContains("detail", detail, "right trigger (RT)");
        assertContains("detail", detail, "A");
        assertFalse(detail.contains("D-pad up"));
        assertContains("advice", r.check.advice(StepId.GAMEPAD), "Menu (Start) and A");
    }

    @Test
    public void theGamepadStepEndsByItselfAfterItsTime() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.yes();
        r.wait(r.cfg.gamepadTimeoutSec + 0.5);
        assertEquals(Verdict.FAIL, r.verdict(StepId.GAMEPAD));
    }

    @Test
    public void gamepadCanBeSkipped() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.GAMEPAD));
        assertEquals(StepId.SUMMARY, r.step());
    }

    // ---- 12. summary

    @Test
    public void aCleanRunEndsWithAllClear() {
        Run r = passingRun();
        assertEquals(StepId.SUMMARY, r.step());
        assertEquals("Step 12 of 12: Summary", r.last.title);
        assertShows(r, "12 PASS, 0 WARN, 0 FAIL, 0 SKIPPED");
        assertShows(r, "PASS  Safety first");
        assertShows(r, "PASS  Gamepad");
        assertShows(r, "All clear");
        assertNotShows(r, "Fix:");
        assertEquals(Verdict.PASS, r.verdict(StepId.GAMEPAD));
        assertFalse(anyOn(r.last.commands));
    }

    @Test
    public void aFailureMeansNoAllClearAndShowsWhatToFix() {
        Run r = new Run();
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        trial(r, r.cfg.driveSec, false);
        for (int i = 0; i < 3; i++) {
            trial(r, r.cfg.driveSec, true);
        }
        r.yes();
        while (r.step() != StepId.SUMMARY) {
            r.skip();
        }
        assertShows(r, "1 FAIL");
        assertShows(r, "FAIL  Drive wheels");
        assertShows(r, "Fix: The front-left wheel did not turn forward");
        assertShows(r, "NOT READY: fix the FAILs");
        assertNotShows(r, "All clear");
    }

    @Test
    public void aWarningDoesNotStopAllClearButIsShown() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.LIMELIGHT);
        r.in.visionConnected = false;
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        passWheels(r);
        r.yes();
        passPinpoint(r);
        r.yes();
        passIntake(r);
        r.yes();
        passFlywheel(r);
        r.yes();
        trial(r, r.cfg.feederForwardSec + r.cfg.feederReverseSec, true);
        r.yes();
        passGate(r);
        r.yes();
        passShovel(r);
        r.yes();
        r.yes();
        r.yes();
        passGamepad(r);
        r.yes();
        assertEquals(StepId.SUMMARY, r.step());
        assertShows(r, "10 PASS, 2 WARN, 0 FAIL, 0 SKIPPED");
        assertShows(r, "WARN  Hardware names");
        assertShows(r, "WARN  Limelight camera");
        assertShows(r, "Fix: To use the camera");
        assertShows(r, "All clear");
    }

    @Test
    public void skippedStepsAreNotAllClear() {
        Run r = new Run();
        r.toStep(StepId.SUMMARY);
        assertShows(r, "11 SKIPPED");
        assertShows(r, "NOT FULLY CHECKED");
        assertNotShows(r, "All clear");
    }

    @Test
    public void theSummaryStaysUntilStop() {
        Run r = passingRun();
        List<String> before = new ArrayList<String>(r.last.lines);
        for (Button b : Button.values()) {
            if (b != r.cfg.scrollUp && b != r.cfg.scrollDown) {
                r.go(b);
            }
        }
        r.wait(30.0);
        assertEquals(StepId.SUMMARY, r.step());
        assertEquals(before, r.last.lines);
        assertFalse(anyOn(r.last.commands));
    }

    @Test
    public void aLongSummaryCanBeScrolled() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.in.present.remove(RobotCheckDevice.FLYWHEEL);
        r.in.present.remove(RobotCheckDevice.INTAKE_MOTOR);
        r.in.present.remove(RobotCheckDevice.PINPOINT);
        r.in.present.remove(RobotCheckDevice.FRONT_LEFT_MOTOR);
        r.toStep(StepId.SUMMARY);
        int perPage = r.cfg.summaryLinesPerPage;
        assertEquals(perPage, r.last.lines.size());
        assertTrue(r.last.lines.get(perPage - 1).startsWith("1-" + (perPage - 1) + " of "));
        String firstBefore = r.last.lines.get(0);
        r.go(r.cfg.scrollDown);
        assertNotEquals(firstBefore, r.last.lines.get(0));
        for (int i = 0; i < 40; i++) {
            r.go(r.cfg.scrollDown);
        }
        assertShows(r, "Run this check again and do this step before a match.");
        assertNotShows(r, "RESULT:");
        for (int i = 0; i < 60; i++) {
            r.go(r.cfg.scrollUp);
        }
        assertEquals(firstBefore, r.last.lines.get(0));
    }

    // ---- text and safety

    @Test
    public void screensNeverUseTheBareAbbreviationTps() {
        Pattern jargon = Pattern.compile("\\b(tps|rpm)\\b", Pattern.CASE_INSENSITIVE);
        List<Run> runs = new ArrayList<Run>();
        runs.add(passingRun());
        Run bad = new Run();
        bad.in.present.remove(RobotCheckDevice.LIMELIGHT);
        bad.in.visionConnected = false;
        bad.toStep(StepId.FLYWHEEL);
        bad.yes();
        bad.in.flywheelTps = 300.0;
        bad.wait(bad.cfg.flywheelTimeoutSec + 0.5);
        bad.yes();
        trial(bad, bad.cfg.feederForwardSec + bad.cfg.feederReverseSec, false);
        runs.add(bad);
        for (Run r : runs) {
            assertTrue(r.everyLine.size() > 100);
            for (String line : r.everyLine) {
                assertFalse("jargon in: " + line, jargon.matcher(line).find());
                assertEquals("untrimmed line: '" + line + "'", line.trim(), line);
                assertFalse(line.isEmpty());
            }
        }
    }

    @Test
    public void aWholeRunNeverMovesAMotorWithoutAPressOrAboveTheLimit() {
        Run r = passingRun();
        double top = Math.max(Math.max(r.cfg.drivePower, r.cfg.intakeMotorPower), r.cfg.feederPower);
        assertEquals(top, r.maxPower, 1e-9);
        assertTrue(r.maxPower <= r.cfg.powerLimit);
    }

    @Test
    public void motorsAreOnlyCommandedWhileARunIsInProgress() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.wait(1.0);
        assertFalse(anyOn(r.last.commands));
        r.yes();
        assertTrue(anyOn(r.last.commands));
        r.wait(r.cfg.driveSec + 0.1);
        assertFalse(anyOn(r.last.commands));
        r.wait(5.0);
        assertFalse(anyOn(r.last.commands));
    }

    // ---- the constants

    @Test
    public void theShippedConstantsAreValid() {
        assertEquals(new ArrayList<String>(), RobotCheckConfig.fromConstants().problems());
    }

    @Test
    public void badConstantsAreReported() {
        assertReported(c -> c.no = c.yes, "four different buttons");
        assertReported(c -> c.gamepadFinish = Button.A, "GAMEPAD_FINISH_BUTTON");
        assertReported(c -> c.gamepadButtons = new Button[]{Button.A, Button.RIGHT_STICK_BUTTON}, "also in GAMEPAD_BUTTONS_TO_CHECK");
        assertReported(c -> c.drivePower = c.powerLimit + 0.1, "POWER_LIMIT");
        assertReported(c -> c.batteryFailVolts = c.batteryPassVolts + 1.0, "BATTERY_FAIL_VOLTS");
        assertReported(c -> c.pushToleranceIn = c.pushDistanceIn + 1.0, "PINPOINT_PUSH_");
        assertReported(c -> c.turnToleranceDeg = c.turnDeg, "PINPOINT_TURN_");
        assertReported(c -> c.shovelHoldSec = 0.0, "every time (seconds)");
        assertReported(c -> c.tagIdMin = 50, "HIVE_TAG_ID_MIN");
        assertReported(c -> c.summaryLinesPerPage = 1, "SUMMARY_LINES_PER_PAGE");
        assertReported(c -> c.scrollUp = null, "a button is missing");
        assertReported(c -> c.scrollDown = c.scrollUp, "SCROLL_UP_BUTTON and SCROLL_DOWN_BUTTON");
        assertReported(c -> c.gamepadButtons = new Button[0], "GAMEPAD_BUTTONS_TO_CHECK is empty");
        assertReported(c -> c.lockoutSec = -1.0, "BUTTON_LOCKOUT_SEC");
        assertReported(c -> c.powerLimit = 0.0, "POWER_LIMIT must be above 0");
        assertReported(c -> c.driveSec = 0.0, "every time (seconds)");
        assertReported(c -> c.flywheelTargetTps = c.flywheelNotTurningTps, "flywheel target");
        assertReported(c -> c.limelightMinNewFrames = 0, "LIMELIGHT_MIN_NEW_FRAMES");
        assertReported(c -> c.encoderSilentTps = 0.0, "ENCODER_SILENT_TPS");
        assertReported(c -> c.encoderCheckAfterSec = c.driveSec, "ENCODER_CHECK_AFTER_SEC");
    }

    private static void assertReported(java.util.function.Consumer<RobotCheckConfig> breakIt, String fragment) {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        breakIt.accept(c);
        assertContains("problems", c.problems().toString(), fragment);
    }

    @Test
    public void theButtonAndTagConventionsAreTheDocumentedOnes() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        assertEquals(Button.A, c.yes);
        assertEquals(Button.B, c.no);
        assertEquals(Button.Y, c.skip);
        assertEquals(30, c.tagIdMin);
        assertEquals(45, c.tagIdMax);
        Set<Button> checked = EnumSet.noneOf(Button.class);
        checked.addAll(Arrays.asList(c.gamepadButtons));
        assertTrue(checked.containsAll(EnumSet.of(Button.A, Button.B, Button.X, Button.Y, Button.DPAD_UP,
                Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT, Button.BACK, Button.START, Button.LEFT_BUMPER,
                Button.RIGHT_BUMPER)));
    }
}
