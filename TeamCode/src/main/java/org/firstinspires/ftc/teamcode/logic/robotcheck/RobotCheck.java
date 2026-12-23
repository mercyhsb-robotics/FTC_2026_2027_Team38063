package org.firstinspires.ftc.teamcode.logic.robotcheck;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckJudge.Judgement;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The guided robot check (steps 0 safety to the summary). The OpMode passes readings to {@link #update} and applies the commands.
 * Fail safe: motors run only while a step runs (NO stops it); power is clamped to POWER_LIMIT. Screen text: RobotCheckScreen.
 */
public final class RobotCheck {

    /** WARN = works, look at it; FAIL = fix it. */
    public enum Verdict {
        NOT_RUN, PASS, WARN, FAIL, SKIPPED
    }

    /** LEGACY = MecanumDrive, used if Pedro failed. */
    public enum DriveKind {
        PEDRO, LEGACY
    }

    /** In the order shown. */
    public enum StepId {
        SAFETY("Safety first"),
        BATTERY("Battery"),
        HARDWARE_NAMES("Hardware names"),
        DRIVE_WHEELS("Drive wheels"),
        PINPOINT("Pinpoint odometry"),
        INTAKE("Intake"),
        FLYWHEEL("Flywheel"),
        FEEDER("Feeder"),
        GATE("Gate arm"),
        SHOVEL("Shovel"),
        LIMELIGHT("Limelight camera"),
        GAMEPAD("Gamepad"),
        SUMMARY("Summary");

        public final String title;

        StepId(String title) {
            this.title = title;
        }
    }

    public static final int NO_WHEEL = -1;

    /** Everything the OpMode measures, refreshed every loop. */
    public static final class Inputs {
        public double nowSec;
        public final Set<Button> buttons = EnumSet.noneOf(Button.class);
        /** Pulled past the threshold. */
        public boolean leftTrigger;
        public boolean rightTrigger;
        /** Display only, e.g. SONY_PS4. */
        public String gamepadType = "";

        /** Devices found in the robot configuration. */
        public final Set<RobotCheckDevice> present = EnumSet.allOf(RobotCheckDevice.class);
        public DriveKind driveKind = DriveKind.PEDRO;
        public String driveNote = "";

        /** V; NaN = unreadable. */
        public double batteryVolts = Double.NaN;

        /** False if Pedro / the Pinpoint could not start ({@link #poseProblem} says why). */
        public boolean poseAvailable;
        public String poseProblem = "";
        /** in, in, rad (counter-clockwise +). */
        public double poseXIn;
        public double poseYIn;
        public double poseHeadingRad;
        /** e.g. READY or FAULT_X_POD_NOT_DETECTED; "" = unknown. */
        public String pinpointStatus = "";

        /** ticks/s */
        public double flywheelTps;
        /** Encoder speeds (ticks/s; wheels in test order); NaN = not read. */
        public final double[] wheelTps = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        public double intakeMotorTps = Double.NaN;

        public boolean visionConnected;
        /** Camera frames received in total. */
        public int visionFrames;
        /** Null if there is no camera object. */
        public VisionFrame frame;
    }

    /** What the hardware must do now (all zero when no test runs). The OpMode applies ALL of these every loop. */
    public static final class Commands {
        /** 0 front-left, 1 back-left, 2 front-right, 3 back-right, or {@link #NO_WHEEL}. */
        public int wheel = NO_WHEEL;
        /** -1 to 1, already signed for the drive in use. */
        public double wheelPower;
        public double intakeMotorPower;
        /** ticks/s; 0 = stopped */
        public double flywheelTps;
        /** + = toward the flywheel */
        public double feederPower;
        /** false = CLOSED, the safe place */
        public boolean gateOpen;
        /** false = STOWED, the safe place */
        public boolean shovelExtended;

        private static double clamp(double v, double limit) {
            return Math.max(-limit, Math.min(limit, v));
        }

        void limit(double powerLimit) {
            wheelPower = clamp(wheelPower, powerLimit);
            intakeMotorPower = clamp(intakeMotorPower, powerLimit);
            feederPower = clamp(feederPower, powerLimit);
        }
    }

    /** What to show and what to do after one {@link #update}. */
    public static final class Outputs {
        public final StepId step;
        /** e.g. "Step 3 of 12: Drive wheels" */
        public final String title;
        /** One short sentence per Driver Station line. */
        public final List<String> lines;
        public final Commands commands;

        Outputs(StepId step, String title, List<String> lines, Commands commands) {
            this.step = step;
            this.title = title;
            this.lines = Collections.unmodifiableList(lines);
            this.commands = commands;
        }
    }

    enum Phase {
        READY, RUNNING, ASKING, WAITING, RESULT
    }

    /** This update's new presses, after the lockout. */
    private static final class Edges {
        boolean yes;
        boolean no;
        // NO while a motor runs: no lockout
        boolean stop;
        boolean skip;
        boolean repeat;
        boolean finish;
        boolean up;
        boolean down;
    }

    private static final int WHEEL_COUNT = 4;

    private final RobotCheckConfig cfg;
    private final RobotCheckJudge judge;
    private final FlywheelReady flywheelReady;
    // the shooting logic's own gate (fully open after Gate.OPEN_SEC)
    final BallGate gateArm;
    private final RobotCheckScreen screen;

    // the fields the screen reads are package-private
    StepId step = StepId.SAFETY;
    Phase phase = Phase.READY;
    int trial;          // wheel being tested
    int part;           // part of a step: push / turn, camera check / tag wait
    private boolean started;
    private double screenSince;     // for the lockout
    double runStart;                // start of the current run or wait
    final Judgement[] results = new Judgement[StepId.values().length];
    private final boolean[] answers = new boolean[WHEEL_COUNT];
    // fastest encoder speed (tps) while each motor had power; NaN = not read
    private final double[] encoderPeakTps = new double[WHEEL_COUNT];
    String notice = "";

    private final Set<Button> prevButtons = EnumSet.noneOf(Button.class);
    private boolean prevLeftTrigger;
    private boolean prevRightTrigger;
    DriveKind driveKind = DriveKind.PEDRO;
    String driveNote = "";

    // Pinpoint: pose when the part began, and part 1's verdict
    private double baseX;
    private double baseY;
    private double baseHeading;
    private Judgement pushJudgement;
    double flyLast;
    private double flyPeak;
    private double flyLowest;
    int framesAtStart;
    private int wrongTagId = -1;
    private final Set<Button> seen = EnumSet.noneOf(Button.class);
    private boolean seenLeftTrigger;
    private boolean seenRightTrigger;
    int scroll;       // summary

    public RobotCheck(RobotCheckConfig cfg) {
        this.cfg = cfg;
        this.judge = new RobotCheckJudge(cfg);
        this.flywheelReady = new FlywheelReady(cfg.atSpeedBelowFrac, cfg.atSpeedAboveFrac, cfg.atSpeedFloorTps,
                cfg.atSpeedRiseSec, cfg.atSpeedFallSec);
        this.gateArm = new BallGate(cfg.gateOpenSec);
        this.screen = new RobotCheckScreen(this, cfg, judge);
    }

    public Verdict verdict(StepId id) {
        Judgement j = results[id.ordinal()];
        return j == null ? Verdict.NOT_RUN : j.verdict;
    }

    /** "" until the step has a result. */
    public String detail(StepId id) {
        Judgement j = results[id.ordinal()];
        return j == null ? "" : j.detail;
    }

    /** The one thing to do ("" for a PASS). */
    public String advice(StepId id) {
        Judgement j = results[id.ordinal()];
        return j == null ? "" : j.advice;
    }

    /** Steps (not the summary) with this verdict. */
    public int count(Verdict v) {
        int n = 0;
        for (StepId id : StepId.values()) {
            if (id != StepId.SUMMARY && verdict(id) == v) {
                n++;
            }
        }
        return n;
    }

    /** Call once per loop; show the lines and apply the commands. */
    public Outputs update(Inputs in) {
        double now = in.nowSec;
        if (!started) {
            started = true;
            screenSince = now;
        }
        driveKind = in.driveKind;
        driveNote = in.driveNote == null ? "" : in.driveNote;
        Edges e = readEdges(in, now);
        tick(in, e, now);
        prevButtons.clear();
        prevButtons.addAll(in.buttons);
        prevLeftTrigger = in.leftTrigger;
        prevRightTrigger = in.rightTrigger;

        Commands c = commandsNow(now);
        c.limit(cfg.powerLimit);
        int last = StepId.SUMMARY.ordinal();
        String title = "Step " + step.ordinal() + " of " + last + ": " + step.title;
        return new Outputs(step, title, screen.lines(in, now), c);
    }

    private boolean rising(Inputs in, Button b) {
        return in.buttons.contains(b) && !prevButtons.contains(b);
    }

    private Edges readEdges(Inputs in, double now) {
        Edges e = new Edges();
        e.stop = rising(in, cfg.no);
        // so a double click cannot start a motor
        if (now - screenSince < cfg.lockoutSec) {
            return e;
        }
        e.yes = rising(in, cfg.yes);
        e.no = rising(in, cfg.no);
        e.skip = rising(in, cfg.skip);
        e.repeat = rising(in, cfg.repeat);
        e.finish = rising(in, cfg.gamepadFinish);
        e.up = rising(in, cfg.scrollUp);
        e.down = rising(in, cfg.scrollDown);
        return e;
    }

    private void goTo(Phase p, double now) {
        phase = p;
        screenSince = now;
    }

    private void finish(Judgement j, double now) {
        results[step.ordinal()] = j;
        goTo(Phase.RESULT, now);
    }

    private void tick(Inputs in, Edges e, double now) {
        switch (step) {
            case SAFETY:
                tickSafety(in, e, now);
                break;
            case BATTERY:
            case HARDWARE_NAMES:
                tickInstant(in, e, now);
                break;
            case DRIVE_WHEELS:
            case INTAKE:
            case FEEDER:
            case GATE:
            case SHOVEL:
                tickTrials(in, e, now);
                break;
            case PINPOINT:
                tickPinpoint(in, e, now);
                break;
            case FLYWHEEL:
                tickFlywheel(in, e, now);
                break;
            case LIMELIGHT:
                tickLimelight(in, e, now);
                break;
            case GAMEPAD:
                tickGamepad(in, e, now);
                break;
            default:
                tickSummary(e);
                break;
        }
    }

    private void enterStep(Inputs in, double now, StepId next) {
        step = next;
        phase = Phase.READY;
        screenSince = now;
        trial = 0;
        part = 0;
        notice = "";
        scroll = 0;
        pushJudgement = null;
        results[next.ordinal()] = null;
        Arrays.fill(answers, false);
        Arrays.fill(encoderPeakTps, Double.NaN);
        switch (next) {
            case DRIVE_WHEELS:
            case FEEDER: {
                List<RobotCheckDevice> m = next == StepId.FEEDER
                        ? missing(in, RobotCheckDevice.FEEDER) : missing(in, RobotCheckDevice.WHEELS);
                if (!m.isEmpty()) {
                    finish(judge.deviceMissing(m), now);
                }
                break;
            }
            case INTAKE:
                if (!in.present.contains(RobotCheckDevice.INTAKE_MOTOR)) {
                    finish(judge.intake(false, false), now);
                }
                break;
            case GATE:
                if (!in.present.contains(RobotCheckDevice.GATE)) {
                    finish(judge.gateMissing(), now);
                }
                break;
            case SHOVEL:
                if (!in.present.contains(RobotCheckDevice.SHOVEL)) {
                    finish(judge.shovelMissing(), now);
                }
                break;
            case SUMMARY:
                phase = Phase.RESULT;
                break;
            default:
                break;
        }
    }

    private void nextStep(Inputs in, double now) {
        enterStep(in, now, StepId.values()[step.ordinal() + 1]);
    }

    private void skipStep(Inputs in, double now) {
        results[step.ordinal()] = judge.skipped();
        nextStep(in, now);
    }

    private static List<RobotCheckDevice> missing(Inputs in, RobotCheckDevice... wanted) {
        List<RobotCheckDevice> out = new ArrayList<RobotCheckDevice>();
        for (RobotCheckDevice d : wanted) {
            if (!in.present.contains(d)) {
                out.add(d);
            }
        }
        return out;
    }

    private void tickResult(Inputs in, Edges e, double now) {
        if (e.yes) {
            nextStep(in, now);
        } else if (e.repeat) {
            enterStep(in, now, step);
        }
    }

    private void tickSafety(Inputs in, Edges e, double now) {
        if (e.yes) {
            results[step.ordinal()] = judge.safetyConfirmed();
            nextStep(in, now);
        } else if (e.skip) {
            notice = "The safety step cannot be skipped.";
        } else if (e.no) {
            notice = "OK, take your time. Press " + cfg.yes.label() + " when the robot is on blocks and everyone is clear.";
        }
    }

    /** Battery and hardware names: no motor, instant answer. */
    private void tickInstant(Inputs in, Edges e, double now) {
        if (phase == Phase.RESULT) {
            tickResult(in, e, now);
            return;
        }
        if (e.skip) {
            skipStep(in, now);
        } else if (e.yes) {
            if (step == StepId.BATTERY) {
                finish(judge.battery(in.batteryVolts), now);
            } else {
                List<RobotCheckDevice> m = missing(in, RobotCheckDevice.values());
                finish(judge.names(RobotCheckDevice.values().length, m), now);
            }
        }
    }

    private int trialCount() {
        return step == StepId.DRIVE_WHEELS ? WHEEL_COUNT : 1;
    }

    private double runSeconds() {
        switch (step) {
            case DRIVE_WHEELS:
                return cfg.driveSec;
            case INTAKE:
                return cfg.intakeSec;
            case GATE:
                return gateOpenPhaseSec() + cfg.gateClosedSec;
            case SHOVEL:
                return shovelOutPhaseSec() + cfg.shovelStowedSec;
            default:
                return cfg.feederForwardSec + cfg.feederReverseSec;
        }
    }

    /** s until the arm closes again: opening, then the hold. */
    private double gateOpenPhaseSec() {
        return cfg.gateOpenSec + cfg.gateHoldSec;
    }

    /** s until the shovel stows: swing out, then the hold. */
    double shovelOutPhaseSec() {
        return cfg.shovelExtendSec + cfg.shovelHoldSec;
    }

    /** Wheels, intake, feeder, gate and shovel: ready, run, ask. */
    private void tickTrials(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    runStart = now;
                    encoderPeakTps[trial] = Double.NaN;
                    goTo(Phase.RUNNING, now);
                }
                break;
            case RUNNING:
                // once the motor had time to start
                double tps = encoderTps(in);
                if (now - runStart >= cfg.encoderCheckAfterSec && !Double.isNaN(tps)) {
                    double peak = encoderPeakTps[trial];
                    encoderPeakTps[trial] = Double.isNaN(peak) ? Math.abs(tps) : Math.max(peak, Math.abs(tps));
                }
                if (e.stop || now - runStart >= runSeconds()) {
                    goTo(Phase.ASKING, now);
                }
                break;
            case ASKING:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.repeat) {
                    goTo(Phase.READY, now);
                } else if (e.yes || e.no) {
                    answers[trial] = e.yes;
                    trial++;
                    if (trial >= trialCount()) {
                        finish(trialsVerdict(), now);
                    } else {
                        goTo(Phase.READY, now);
                    }
                }
                break;
            default:
                tickResult(in, e, now);
                break;
        }
    }

    private Judgement trialsVerdict() {
        switch (step) {
            case DRIVE_WHEELS:
                return judge.withSilentEncoders(judge.wheels(Arrays.copyOf(answers, WHEEL_COUNT), driveKind), silentEncoders());
            case INTAKE:
                return judge.withSilentEncoders(judge.intake(answers[0], true), silentEncoders());
            case GATE:
                return judge.gate(answers[0]);
            case SHOVEL:
                return judge.shovel(answers[0]);
            default:
                return judge.feeder(answers[0]);
        }
    }

    /** Of the motor under test (ticks/s); NaN for a servo. */
    private double encoderTps(Inputs in) {
        if (step == StepId.DRIVE_WHEELS) {
            return in.wheelTps[trial];
        }
        return step == StepId.INTAKE ? in.intakeMotorTps : Double.NaN;
    }

    /** Motors the student saw turn but whose encoder stayed near 0. */
    private List<RobotCheckDevice> silentEncoders() {
        List<RobotCheckDevice> out = new ArrayList<RobotCheckDevice>();
        for (int i = 0; i < trialCount(); i++) {
            if (answers[i] && judge.encoderSilent(encoderPeakTps[i])) {
                out.add(step == StepId.INTAKE ? RobotCheckDevice.INTAKE_MOTOR : RobotCheckDevice.WHEELS[i]);
            }
        }
        return out;
    }

    /** in moved since the baseline pose */
    double forwardSince(Inputs in) {
        double dx = in.poseXIn - baseX;
        double dy = in.poseYIn - baseY;
        return dx * Math.cos(baseHeading) + dy * Math.sin(baseHeading);
    }

    double leftSince(Inputs in) {
        double dx = in.poseXIn - baseX;
        double dy = in.poseYIn - baseY;
        return -dx * Math.sin(baseHeading) + dy * Math.cos(baseHeading);
    }

    double movedSince(Inputs in) {
        return Math.hypot(in.poseXIn - baseX, in.poseYIn - baseY);
    }

    double turnedDegSince(Inputs in) {
        return Math.toDegrees(Angles.error(baseHeading, in.poseHeadingRad));
    }

    private void takeBaseline(Inputs in) {
        baseX = in.poseXIn;
        baseY = in.poseYIn;
        baseHeading = in.poseHeadingRad;
    }

    private void tickPinpoint(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    Judgement fault = pinpointBlocked(in);
                    if (fault != null) {
                        finish(fault, now);
                    } else {
                        takeBaseline(in);
                        part = 0;
                        goTo(Phase.WAITING, now);
                    }
                }
                break;
            case WAITING:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.no) {
                    Judgement problem = judge.pinpointProblemReported(part);
                    finish(part == 0 ? problem : judge.pinpointBoth(pushJudgement, problem), now);
                } else if (e.yes) {
                    if (!in.poseAvailable) {
                        finish(judge.pinpointUnavailable(in.poseProblem), now);
                    } else if (part == 0) {
                        pushJudgement = judge.pinpointPush(forwardSince(in), leftSince(in));
                        part = 1;
                        takeBaseline(in);
                        goTo(Phase.WAITING, now);
                    } else {
                        Judgement turn = judge.pinpointTurn(turnedDegSince(in), movedSince(in));
                        finish(judge.pinpointBoth(pushJudgement, turn), now);
                    }
                }
                break;
            default:
                tickResult(in, e, now);
                break;
        }
    }

    /** Why the Pinpoint step cannot start, or null. */
    private Judgement pinpointBlocked(Inputs in) {
        List<RobotCheckDevice> m = missing(in, RobotCheckDevice.PINPOINT);
        if (!m.isEmpty()) {
            return judge.deviceMissing(m);
        }
        if (!in.poseAvailable) {
            return judge.pinpointUnavailable(in.poseProblem);
        }
        return judge.pinpointFault(in.pinpointStatus);
    }

    private void tickFlywheel(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    // Launcher needs both names
                    List<RobotCheckDevice> m = missing(in, RobotCheckDevice.FLYWHEEL, RobotCheckDevice.FEEDER);
                    if (!m.isEmpty()) {
                        finish(judge.deviceMissing(m), now);
                    } else {
                        runStart = now;
                        flyLast = 0.0;
                        flyPeak = 0.0;
                        flyLowest = 0.0;
                        flywheelReady.reset();
                        goTo(Phase.RUNNING, now);
                    }
                }
                break;
            case RUNNING: {
                flyLast = in.flywheelTps;
                flyPeak = Math.max(flyPeak, flyLast);
                flyLowest = Math.min(flyLowest, flyLast);
                // the TeleOp's "at speed" rule
                boolean atSpeed = flywheelReady.update(now, true, cfg.flywheelTargetTps, flyLast);
                if (atSpeed) {
                    finish(judge.flywheel(true, flyLast, flyPeak, flyLowest, false), now);
                } else if (e.stop) {
                    finish(judge.flywheel(false, flyLast, flyPeak, flyLowest, true), now);
                } else if (now - runStart >= cfg.flywheelTimeoutSec) {
                    finish(judge.flywheel(false, flyLast, flyPeak, flyLowest, false), now);
                }
                break;
            }
            default:
                tickResult(in, e, now);
                break;
        }
    }

    private TagObservation hiveTag(Inputs in) {
        if (in.frame == null) {
            return null;
        }
        for (TagObservation t : in.frame.tags) {
            if (t.id >= cfg.tagIdMin && t.id <= cfg.tagIdMax) {
                return t;
            }
        }
        return null;
    }

    private void tickLimelight(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    if (!in.present.contains(RobotCheckDevice.LIMELIGHT)) {
                        finish(judge.limelightMissing(false), now);
                    } else {
                        framesAtStart = in.visionFrames;
                        wrongTagId = -1;
                        part = 0;
                        runStart = now;
                        goTo(Phase.WAITING, now);
                    }
                }
                break;
            case WAITING:
                if (e.skip) {
                    skipStep(in, now);
                } else if (part == 0) {
                    // are pictures arriving on the right pipeline?
                    if (now - runStart >= cfg.limelightCheckSec) {
                        VisionFrame.Status status = in.frame == null ? VisionFrame.Status.NOT_CONNECTED : in.frame.status;
                        Judgement link = judge.limelightLink(in.visionConnected, in.visionFrames - framesAtStart, status);
                        if (link != null) {
                            finish(link, now);
                        } else {
                            part = 1;
                            runStart = now;
                        }
                    }
                } else {
                    // wait for a HIVE tag
                    TagObservation tag = hiveTag(in);
                    if (tag != null) {
                        finish(judge.limelightTag(tag), now);
                    } else {
                        noteOtherTag(in);
                        if (e.no) {
                            finish(judge.limelightNoTag(wrongTagId, true), now);
                        } else if (now - runStart >= cfg.limelightTagTimeoutSec) {
                            finish(judge.limelightNoTag(wrongTagId, false), now);
                        }
                    }
                }
                break;
            default:
                tickResult(in, e, now);
                break;
        }
    }

    /** So the advice can name a non-HIVE tag. */
    private void noteOtherTag(Inputs in) {
        if (in.frame != null && !in.frame.tags.isEmpty()) {
            wrongTagId = in.frame.tags.get(0).id;
        }
    }

    int gamepadTotal() {
        return cfg.gamepadButtons.length + 2;
    }

    List<String> gamepadNotSeen() {
        List<String> out = new ArrayList<String>();
        for (Button b : cfg.gamepadButtons) {
            if (!seen.contains(b)) {
                out.add(b.label());
            }
        }
        if (!seenLeftTrigger) {
            out.add("left trigger (LT)");
        }
        if (!seenRightTrigger) {
            out.add("right trigger (RT)");
        }
        return out;
    }

    private void tickGamepad(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    seen.clear();
                    seenLeftTrigger = false;
                    seenRightTrigger = false;
                    runStart = now;
                    goTo(Phase.WAITING, now);
                }
                break;
            case WAITING: {
                // no lockout: yes / no / skip / repeat are being tested too and must not act
                for (Button b : cfg.gamepadButtons) {
                    if (rising(in, b)) {
                        seen.add(b);
                    }
                }
                seenLeftTrigger |= in.leftTrigger && !prevLeftTrigger;
                seenRightTrigger |= in.rightTrigger && !prevRightTrigger;
                List<String> notSeen = gamepadNotSeen();
                if (notSeen.isEmpty() || e.finish || now - runStart >= cfg.gamepadTimeoutSec) {
                    finish(judge.gamepad(notSeen, gamepadTotal()), now);
                }
                break;
            }
            default:
                tickResult(in, e, now);
                break;
        }
    }

    private void tickSummary(Edges e) {
        if (e.down) {
            scroll++;
        }
        if (e.up) {
            scroll--;
        }
    }

    private Commands commandsNow(double now) {
        Commands c = new Commands();
        if (phase != Phase.RUNNING) {
            gateArm.close();
            return c;
        }
        switch (step) {
            case DRIVE_WHEELS:
                c.wheel = trial;
                // the backup MecanumDrive drives forward with negative power
                c.wheelPower = (driveKind == DriveKind.PEDRO ? 1.0 : -1.0) * cfg.drivePower;
                break;
            case INTAKE:
                c.intakeMotorPower = cfg.intakeMotorPower;
                break;
            case FEEDER:
                c.feederPower = now - runStart < cfg.feederForwardSec ? cfg.feederPower : -cfg.feederPower;
                break;
            case GATE:
                // open as for a shot, hold, then close
                gateArm.update(now, now - runStart < gateOpenPhaseSec(), true);
                c.gateOpen = gateArm.commandedOpen();
                break;
            case SHOVEL:
                c.shovelExtended = now - runStart < shovelOutPhaseSec();
                break;
            case FLYWHEEL:
                c.flywheelTps = cfg.flywheelTargetTps;
                break;
            default:
                break;
        }
        return c;
    }
}
