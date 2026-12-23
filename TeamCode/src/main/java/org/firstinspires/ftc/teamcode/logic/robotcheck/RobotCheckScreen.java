package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText.f0;
import static org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText.f1;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.StepId;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckJudge.Judgement;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;

/** The words {@link RobotCheck} shows for its current step and phase. */
final class RobotCheckScreen {
    /** For "which wheel is next" (seen from behind the robot, looking forward). */
    private static final String[] WHEEL_PLACE = {
            "the wheel at the FRONT on the robot's LEFT side", "the wheel at the BACK on the robot's LEFT side",
            "the wheel at the FRONT on the robot's RIGHT side", "the wheel at the BACK on the robot's RIGHT side"};

    private final RobotCheck check;
    private final RobotCheckConfig cfg;
    private final RobotCheckJudge judge;

    RobotCheckScreen(RobotCheck check, RobotCheckConfig cfg, RobotCheckJudge judge) {
        this.check = check;
        this.cfg = cfg;
        this.judge = judge;
    }

    List<String> lines(RobotCheck.Inputs in, double now) {
        List<String> l = new ArrayList<String>();
        if (!check.notice.isEmpty()) {
            l.add(check.notice);
        }
        if (check.step == StepId.SUMMARY) {
            summary(l);
            return l;
        }
        switch (check.phase) {
            case READY:
                ready(l);
                break;
            case RUNNING:
                running(l, now);
                break;
            case ASKING:
                asking(l);
                break;
            case WAITING:
                waiting(l, in, now);
                break;
            default:
                result(l);
                break;
        }
        return l;
    }

    private static String b(Button button) {
        return button.label();
    }

    private String startOrSkip(String what) {
        return b(cfg.yes) + " " + what + ", " + b(cfg.skip) + " skip";
    }

    private String driveInUse() {
        if (check.driveKind == RobotCheck.DriveKind.PEDRO) {
            return "Drive: Pedro";
        }
        return "Drive: BACKUP (Pedro did not start" + (check.driveNote.isEmpty() ? ")" : ": " + check.driveNote + ")");
    }

    private void ready(List<String> l) {
        switch (check.step) {
            case SAFETY:
                l.add("Robot on blocks, no POLLEN, hands clear, someone on STOP.");
                l.add(b(cfg.yes) + " start");
                break;
            case BATTERY:
                l.add("Reads the battery (V). Nothing moves.");
                l.add(startOrSkip("read"));
                break;
            case HARDWARE_NAMES:
                l.add("Checks the device names in the robot config. Nothing moves.");
                l.add(startOrSkip("check"));
                break;
            case DRIVE_WHEELS:
                if (check.trial == 0) {
                    l.add(driveInUse());
                    l.add("Each wheel spins " + f1(cfg.driveSec) + " s. Top of wheel should move toward the FRONT (intake).");
                }
                l.add("Next: " + RobotCheckText.wheel(check.trial) + " (" + WHEEL_PLACE[check.trial] + ")");
                l.add(startOrSkip("spin"));
                break;
            case INTAKE:
                if (check.trial == 0) {
                    l.add("Spins " + f1(cfg.intakeSec) + " s. Should pull INWARD.");
                }
                l.add("Next: " + RobotCheckJudge.ROLLER);
                l.add(startOrSkip("spin"));
                break;
            case FLYWHEEL:
                l.add("Spins up to " + f0(cfg.flywheelTargetTps) + " ticks/s, " + f1(cfg.flywheelTimeoutSec) + " s max. Pass "
                        + f0(judge.flywheelLowerTps()) + "-" + f0(judge.flywheelUpperTps()) + " ticks/s.");
                l.add(startOrSkip("spin"));
                break;
            case FEEDER:
                l.add("Feeder turns toward the flywheel " + f1(cfg.feederForwardSec) + " s, then back " + f1(cfg.feederReverseSec) + " s.");
                l.add(startOrSkip("run"));
                break;
            case GATE:
                l.add("Gate opens (" + f0(cfg.gateOpenAboveLeftDeg) + " deg), holds " + f1(cfg.gateHoldSec) + " s, closes ("
                        + f0(cfg.gateClosedAboveLeftDeg) + " deg).");
                l.add(startOrSkip("move"));
                break;
            case SHOVEL:
                l.add("Shovel swings out " + f0(cfg.shovelExtendedDeg) + " deg, holds " + f1(cfg.shovelHoldSec) + " s (push it: must not flop), stows.");
                l.add(startOrSkip("move"));
                break;
            case PINPOINT:
                l.add("Robot on the floor. Push it forward " + f0(cfg.pushDistanceIn) + " in, then turn it " + f0(cfg.turnDeg)
                        + " deg counter-clockwise.");
                l.add(startOrSkip("start"));
                break;
            case LIMELIGHT:
                l.add("Checks the camera " + f1(cfg.limelightCheckSec) + " s, then hold a HIVE tag (" + cfg.tagIdMin + "-" + cfg.tagIdMax
                        + ") at arm's length behind the robot.");
                l.add(startOrSkip("start"));
                break;
            case GAMEPAD:
                l.add("Press every button and both triggers once. " + b(cfg.gamepadFinish) + " finishes early.");
                l.add(startOrSkip("start"));
                break;
            default:
                break;
        }
    }

    private void running(List<String> l, double now) {
        double elapsed = now - check.runStart;
        String stop = b(cfg.no) + " stop";
        switch (check.step) {
            case DRIVE_WHEELS:
                l.add(RobotCheckText.wheel(check.trial) + ": top toward FRONT?  " + f1(elapsed) + " / " + f1(cfg.driveSec) + " s");
                l.add(stop);
                break;
            case INTAKE:
                l.add(RobotCheckJudge.ROLLER + ": pulling inward?  " + f1(elapsed) + " / " + f1(cfg.intakeSec) + " s");
                l.add(stop);
                break;
            case FEEDER:
                l.add(elapsed < cfg.feederForwardSec ? "Feeder FORWARD" : "Feeder BACK");
                l.add(stop);
                break;
            case GATE:
                if (!check.gateArm.commandedOpen()) {
                    l.add("Gate CLOSED");
                } else if (check.gateArm.fullyOpen()) {
                    l.add("Gate OPEN");
                } else {
                    l.add("Gate opening");
                }
                l.add(stop);
                break;
            case SHOVEL:
                if (elapsed >= check.shovelOutPhaseSec()) {
                    l.add("Shovel STOWED");
                } else if (elapsed >= cfg.shovelExtendSec) {
                    l.add("Shovel OUT, holding " + f1(elapsed - cfg.shovelExtendSec) + " / " + f1(cfg.shovelHoldSec) + " s");
                } else {
                    l.add("Shovel swinging out");
                }
                l.add(stop);
                break;
            case FLYWHEEL:
                l.add("Flywheel " + f0(check.flyLast) + " ticks/s (pass " + f0(judge.flywheelLowerTps()) + "-" + f0(judge.flywheelUpperTps())
                        + ")  " + f1(elapsed) + " / " + f1(cfg.flywheelTimeoutSec) + " s");
                l.add(stop);
                break;
            default:
                break;
        }
    }

    private void asking(List<String> l) {
        switch (check.step) {
            case DRIVE_WHEELS:
                l.add("Did the " + RobotCheckText.wheel(check.trial) + " wheel turn FORWARD?");
                break;
            case INTAKE:
                l.add("Did the " + RobotCheckJudge.ROLLER + " pull INWARD?");
                break;
            case GATE:
                l.add("Did the gate open and close?");
                break;
            case SHOVEL:
                l.add("Did the shovel swing out, hold firm and stow?");
                break;
            default:
                l.add("Did the feeder turn forward, then back?");
                break;
        }
        l.add(b(cfg.yes) + " yes, " + b(cfg.no) + " no, " + b(cfg.repeat) + " again, " + b(cfg.skip) + " skip");
    }

    private void waiting(List<String> l, RobotCheck.Inputs in, double now) {
        switch (check.step) {
            case PINPOINT:
                waitingPinpoint(l, in);
                break;
            case LIMELIGHT:
                waitingLimelight(l, in, now);
                break;
            default:
                waitingGamepad(l, in, now);
                break;
        }
    }

    private void waitingPinpoint(List<String> l, RobotCheck.Inputs in) {
        if (!in.poseAvailable) {
            l.add("No pose: Pinpoint did not start" + (in.poseProblem == null || in.poseProblem.isEmpty() ? "" : " (" + in.poseProblem + ")"));
        }
        if (in.pinpointStatus != null && !in.pinpointStatus.isEmpty()) {
            l.add("Pinpoint: " + in.pinpointStatus);
        }
        if (check.part == 0) {
            l.add("1/2: push forward " + f0(cfg.pushDistanceIn) + " in. So far: fwd " + f1(check.forwardSince(in)) + ", left "
                    + f1(check.leftSince(in)) + " in");
        } else {
            l.add("2/2: turn " + f0(cfg.turnDeg) + " deg counter-clockwise. So far: " + f0(check.turnedDegSince(in)) + " deg, moved "
                    + f1(check.movedSince(in)) + " in");
        }
        l.add("Let go, then " + b(cfg.yes) + ".  " + b(cfg.no) + " problem, " + b(cfg.skip) + " skip");
    }

    private void waitingLimelight(List<String> l, RobotCheck.Inputs in, double now) {
        if (check.part == 0) {
            l.add("Checking camera... connected " + (in.visionConnected ? "yes" : "NO") + ", frames " + (in.visionFrames - check.framesAtStart));
            l.add(b(cfg.skip) + " skip");
            return;
        }
        l.add("Camera OK. Hold a HIVE tag (" + cfg.tagIdMin + "-" + cfg.tagIdMax + ") in front of it.");
        if (in.frame != null && !in.frame.tags.isEmpty()) {
            TagObservation t = in.frame.tags.get(0);
            l.add("Sees tag " + t.id + " (tx " + f1(t.txDeg) + ", ty " + f1(t.tyDeg) + " deg)");
        } else {
            l.add("No tag yet");
        }
        l.add(f0(Math.max(0.0, cfg.limelightTagTimeoutSec - (now - check.runStart))) + " s left.  " + b(cfg.no) + " can't, "
                + b(cfg.skip) + " skip");
    }

    private void waitingGamepad(List<String> l, RobotCheck.Inputs in, double now) {
        List<String> holding = new ArrayList<String>();
        for (Button x : in.buttons) {
            holding.add(b(x));
        }
        if (in.leftTrigger) {
            holding.add("left trigger (LT)");
        }
        if (in.rightTrigger) {
            holding.add("right trigger (RT)");
        }
        l.add("Pressing: " + (holding.isEmpty() ? "nothing" : RobotCheckText.join(holding, ", ")));
        List<String> notSeen = check.gamepadNotSeen();
        l.add("SEEN " + (check.gamepadTotal() - notSeen.size()) + "/" + check.gamepadTotal() + ". NOT YET: "
                + (notSeen.isEmpty() ? "none" : RobotCheckText.join(notSeen, ", ")));
        l.add(b(cfg.gamepadFinish) + " finish, " + f0(Math.max(0.0, cfg.gamepadTimeoutSec - (now - check.runStart))) + " s left");
    }

    private void result(List<String> l) {
        Judgement j = check.results[check.step.ordinal()];
        l.add(j.verdict.name());
        l.addAll(RobotCheckText.lines(j.detail));
        if (!j.advice.isEmpty()) {
            l.add("Fix: " + j.advice);
        }
        l.add(b(cfg.yes) + " next, " + b(cfg.repeat) + " again");
    }

    private static String firstLine(String text) {
        List<String> lines = RobotCheckText.lines(text);
        return lines.isEmpty() ? "" : lines.get(0);
    }

    /** Counts, the verdict, the problems with their fixes, then the passes. */
    private List<String> summaryAll() {
        List<String> all = new ArrayList<String>();
        all.add(check.count(Verdict.PASS) + " PASS, " + check.count(Verdict.WARN) + " WARN, " + check.count(Verdict.FAIL) + " FAIL, "
                + check.count(Verdict.SKIPPED) + " SKIPPED");
        if (check.count(Verdict.FAIL) > 0) {
            all.add("NOT READY: fix the FAILs, run again");
        } else if (check.count(Verdict.SKIPPED) > 0 || check.count(Verdict.NOT_RUN) > 0) {
            all.add("NOT FULLY CHECKED: run again without skipping");
        } else {
            all.add("All clear");
        }
        Verdict[] order = {Verdict.FAIL, Verdict.WARN, Verdict.SKIPPED, Verdict.NOT_RUN, Verdict.PASS};
        for (Verdict wanted : order) {
            for (StepId id : StepId.values()) {
                if (id == StepId.SUMMARY || check.verdict(id) != wanted) {
                    continue;
                }
                all.add((wanted == Verdict.NOT_RUN ? "NOT RUN" : wanted.name()) + "  " + id.title + " - " + firstLine(check.detail(id)));
                if (wanted != Verdict.PASS && !check.advice(id).isEmpty()) {
                    all.add("  Fix: " + check.advice(id));
                }
            }
        }
        return all;
    }

    private void summary(List<String> l) {
        List<String> all = summaryAll();
        int perPage = cfg.summaryLinesPerPage;
        if (all.size() <= perPage) {
            check.scroll = 0;
            l.addAll(all);
            return;
        }
        // a window, with one line left for the "more" hint
        int window = perPage - 1;
        check.scroll = Math.max(0, Math.min(check.scroll, all.size() - window));
        l.addAll(all.subList(check.scroll, check.scroll + window));
        l.add((check.scroll + 1) + "-" + (check.scroll + window) + " of " + all.size() + "  " + b(cfg.scrollDown) + " more, "
                + b(cfg.scrollUp) + " back");
    }
}
