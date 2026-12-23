package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.StepId;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/** A pretend operator ({@link Run}) and step helpers for the Robot Check tests. Tick = 20 ms. */
abstract class RobotCheckHarness {
    /** One tick of the pretend clock, in seconds. */
    private static final double DT = 0.02;

    // ---- the pretend operator

    /** Presses buttons, moves time, sets readings and records what the check showed and commanded. */
    static final class Run {
        final RobotCheckConfig cfg;
        final RobotCheck check;
        final RobotCheck.Inputs in = new RobotCheck.Inputs();
        double t;
        RobotCheck.Outputs last;
        /** Every line ever shown (checked for jargon). */
        final List<String> everyLine = new ArrayList<String>();
        /** Time (s) of the last yes press; a motor may only run soon after it. */
        double lastYesPress = -1000.0;
        /** If true, the camera frame counter grows by one every tick. */
        boolean autoFrames;
        /** Largest motor power ever commanded. */
        double maxPower;

        Run() {
            this(RobotCheckConfig.fromConstants());
        }

        Run(RobotCheckConfig cfg) {
            this.cfg = cfg;
            this.check = new RobotCheck(cfg);
            this.in.poseAvailable = true;
            this.in.batteryVolts = 12.8;
            this.in.visionConnected = true;
            tick();
        }

        RobotCheck.Outputs tick() {
            t += DT;
            in.nowSec = t;
            if (autoFrames) {
                in.visionFrames++;
            }
            last = check.update(in);
            everyLine.addAll(last.lines);
            RobotCheck.Commands c = last.commands;
            double biggest = Math.max(Math.max(Math.abs(c.wheelPower), Math.abs(c.intakeMotorPower)), Math.abs(c.feederPower));
            maxPower = Math.max(maxPower, biggest);
            assertTrue("a power above the limit: " + biggest, biggest <= cfg.powerLimit + 1e-9);
            if (anyOn(c)) {
                // Fail safe: a motor may only run shortly after a yes press.
                assertTrue("a motor ran without a press, at t=" + t, t - lastYesPress < 6.0);
            }
            return last;
        }

        void wait(double seconds) {
            int n = (int) Math.ceil(seconds / DT) + 1;
            for (int i = 0; i < n; i++) {
                tick();
            }
        }

        /** Holds a button for two ticks, then releases it (one edge). */
        void press(Button b) {
            if (b == cfg.yes) {
                lastYesPress = t + DT;
            }
            in.buttons.add(b);
            tick();
            tick();
            in.buttons.remove(b);
            tick();
        }

        /** Waits out the lockout, then presses. */
        void go(Button b) {
            wait(cfg.lockoutSec + 0.05);
            press(b);
        }

        void yes() {
            go(cfg.yes);
        }

        void no() {
            go(cfg.no);
        }

        void skip() {
            go(cfg.skip);
        }

        void repeat() {
            go(cfg.repeat);
        }

        StepId step() {
            return last.step;
        }

        /** Confirms safety, then skips steps until the target step shows. */
        void toStep(StepId target) {
            yes();
            int guard = 0;
            while (step() != target && guard++ < 20) {
                if (shows(" next, ")) {
                    yes();          // already finished (e.g. missing device): go on
                } else {
                    skip();
                }
            }
            assertEquals(target, step());
        }

        String text() {
            StringBuilder sb = new StringBuilder();
            for (String s : last.lines) {
                sb.append(s).append("\n");
            }
            return sb.toString();
        }

        boolean shows(String fragment) {
            return text().contains(fragment);
        }

        Verdict verdict(StepId id) {
            return check.verdict(id);
        }
    }

    static void assertShows(Run r, String fragment) {
        assertTrue("expected the screen to show '" + fragment + "' but it shows:\n" + r.text(), r.shows(fragment));
    }

    static void assertNotShows(Run r, String fragment) {
        assertFalse("the screen must not show '" + fragment + "' but it shows:\n" + r.text(), r.shows(fragment));
    }

    static void assertContains(String what, String text, String fragment) {
        assertTrue(what + " should contain '" + fragment + "' but is: " + text, text.contains(fragment));
    }

    // ---- helpers for steps

    static boolean anyOn(RobotCheck.Commands c) {
        return c.wheel != RobotCheck.NO_WHEEL || c.intakeMotorPower != 0.0 || c.flywheelTps != 0.0 || c.feederPower != 0.0
                || c.gateOpen || c.shovelExtended;
    }

    static TagObservation tag(int id) {
        return TagObservation.withPosition(id, 5.0, -2.0, 1.0, 0.0, 30.0, 0.0, 50.0);
    }

    static VisionFrame frame(VisionFrame.Status status, double now, TagObservation... tags) {
        return new VisionFrame(status, true, 0.02, now, Arrays.asList(tags));
    }

    /** Starts one trial, waits {@code seconds}, then answers yes or no. */
    static void trial(Run r, double seconds, boolean answerYes) {
        r.yes();
        r.wait(seconds);
        if (answerYes) {
            r.yes();
        } else {
            r.no();
        }
    }

    static void passWheels(Run r) {
        for (int i = 0; i < 4; i++) {
            trial(r, r.cfg.driveSec, true);
        }
    }

    static void passIntake(Run r) {
        trial(r, r.cfg.intakeSec, true);
    }

    /** Opens and closes the gate arm and answers yes. */
    static void passGate(Run r) {
        trial(r, r.cfg.gateOpenSec + r.cfg.gateHoldSec + r.cfg.gateClosedSec, true);
    }

    /** Swings the shovel out, holds it, stows it and answers yes. */
    static void passShovel(Run r) {
        trial(r, r.cfg.shovelExtendSec + r.cfg.shovelHoldSec + r.cfg.shovelStowedSec, true);
    }

    static void passFlywheel(Run r) {
        r.yes();
        r.in.flywheelTps = r.cfg.flywheelTargetTps;
        r.wait(0.5);
    }

    static void passLimelight(Run r) {
        r.autoFrames = true;
        r.in.frame = frame(VisionFrame.Status.OK, r.t);
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(34));
        r.tick();
    }

    static void passGamepad(Run r) {
        r.yes();
        for (Button b : r.cfg.gamepadButtons) {
            r.wait(0.1);
            r.press(b);
        }
        r.wait(0.1);
        r.in.leftTrigger = true;
        r.tick();
        r.in.leftTrigger = false;
        r.tick();
        r.in.rightTrigger = true;
        r.tick();
        r.in.rightTrigger = false;
        r.tick();
    }

    /** Pushes the robot, turns it and answers: a clean Pinpoint pass. */
    static void passPinpoint(Run r) {
        r.in.poseXIn = 0.0;
        r.in.poseYIn = 0.0;
        r.in.poseHeadingRad = 0.0;
        r.yes();
        r.in.poseXIn = r.cfg.pushDistanceIn;
        r.yes();
        r.in.poseHeadingRad = Math.toRadians(r.cfg.turnDeg);
        r.yes();
    }

    /** A clean run of every step; ends at the summary. */
    static Run passingRun() {
        Run r = new Run();
        r.yes();                                  // safety -> battery
        r.yes();                                  // read the battery
        r.yes();                                  // next
        r.yes();                                  // check the names
        r.yes();                                  // next -> wheels
        passWheels(r);
        r.yes();                                  // next -> Pinpoint
        passPinpoint(r);
        r.yes();                                  // next -> intake
        passIntake(r);
        r.yes();                                  // next -> flywheel
        passFlywheel(r);
        r.yes();                                  // next -> feeder
        trial(r, r.cfg.feederForwardSec + r.cfg.feederReverseSec, true);
        r.yes();                                  // next -> gate arm
        passGate(r);
        r.yes();                                  // next -> shovel
        passShovel(r);
        r.yes();                                  // next -> Limelight
        passLimelight(r);
        r.yes();                                  // next -> gamepad
        passGamepad(r);
        r.yes();                                  // next -> summary
        return r;
    }
}
