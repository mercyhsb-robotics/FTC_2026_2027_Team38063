package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;
import org.firstinspires.ftc.teamcode.logic.run.FlowerSeat;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * Hold a button next to a FLOWER: the robot lines up on the NEAREST FLOWER with the CLOSER intake wheel (its left or right side),
 * drives straight in slowly and wiggles that wheel against the bottom POLLEN, again and again, until you let go. The same line-up and
 * wiggle as AUTO ({@link FlowerPress}, {@link FlowerWiggleSequence}, {@link FlowerSlide}). The POLLEN fall on the field: the robot
 * takes none.
 * State machine like {@link ParkAssist}: {@link Inputs} in, {@link Outputs} out, no hardware. No trusted field pose, no FLOWER close
 * by, or a wheel that cannot reach: it refuses and you keep the sticks.
 */
public final class FlowerAssist {

    /**
     * IDLE (the driver drives), LINE_UP (drive to the spot in front of the FLOWER), APPROACH (straight in, slowly), WIGGLE (slide the
     * wheel into the POLLEN and back, over and over), FAULT (refused or gave up; the driver drives until the button is let go).
     */
    public enum State { IDLE, LINE_UP, APPROACH, WIGGLE, FAULT }

    /**
     * Why it stopped: NO_POSE (no trusted field pose), TOO_FAR (no FLOWER within reach), NO_REACH (neither wheel reaches the POLLEN),
     * TIMEOUT (the line-up or the drive in took too long), STUCK (two wiggles in a row could not slide), DRIVER_OVERRIDE (stick pushed hard).
     */
    public enum Fault { NONE, NO_POSE, TOO_FAR, NO_REACH, TIMEOUT, STUCK, DRIVER_OVERRIDE }

    /** Two failed wiggles in a row = the robot is blocked: stop. */
    private static final int MAX_FAILED_WIGGLES = 2;

    /** Every number the assist uses (defaults from the constants files). Units: in, deg, s, in/s. */
    public static final class Config {
        /** The nearest FLOWER's center must be within this distance of the robot's center (in). */
        public double maxRangeIn;
        /** Lined up = within lineUpTolIn (in), lineUpDeg (deg) and arriveSpeedInS (in/s) of the spot in front of the FLOWER. */
        public double lineUpTolIn, lineUpDeg, arriveSpeedInS;
        /** Line-up time allowed = distance / timeoutSpeedInS + timeoutExtraSec (s). The drive in gets its own slow share. */
        public double timeoutSpeedInS, timeoutExtraSec, approachSpeedFraction;
        /** Pushed more than reapproachIn (in) off the wiggle start: line up again. */
        public double reapproachIn;
        /** Stick (0 to 1) held beyond overrideStick for overrideSec (s) cancels the assist. */
        public double overrideStick, overrideSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.maxRangeIn = AutoAimSettings.FlowerAssist.MAX_RANGE_IN;
            c.lineUpTolIn = AutoPlanning.Run.FLOWER_LINEUP_TOL_IN;
            c.lineUpDeg = AutoPlanning.Run.TURN_DONE_DEG;
            c.arriveSpeedInS = AutoPlanning.Run.ARRIVE_SPEED_IN_S;
            c.timeoutSpeedInS = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
            c.timeoutExtraSec = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
            c.approachSpeedFraction = BioBuzzConstants.Auto.FLOWER_APPROACH_SPEED_FRACTION;
            c.reapproachIn = AutoAimSettings.AutoShoot.REAPPROACH_IN;
            c.overrideStick = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK;
            c.overrideSec = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_SEC;
            return c;
        }
    }

    /** Everything measured this loop; build a fresh one every loop. Units: s, in, in/s. */
    public static final class Inputs {
        /** Logic clock (s); only differences between loops matter. */
        public double nowSec;
        /** True while the FLOWER button is held. */
        public boolean held;
        /** True while something with priority runs (shoot, jam-clear, auto-shoot or park); the assist stops and needs a fresh press. */
        public boolean otherFeatureActive;
        /** Field pose (in, rad); null if there is none. */
        public Pose2 pose;
        /** Translation speed (in/s). */
        public double speedInS;
        /** False = the field pose cannot be trusted, so the assist refuses (NO_POSE): the FLOWERS are field places. */
        public boolean poseTrusted;
        /** Magnitude (0 to 1) of the driver's translation stick. */
        public double stickMagnitude;
    }

    /** Everything to command. Defaults are safe: manual drive, intake off, no cue. */
    public static final class Outputs {
        /** MANUAL, FOLLOW (line up), or ROBOT (robot-centric power: the drive in and the wiggle). */
        public AutoShootController.DriveMode driveMode = AutoShootController.DriveMode.MANUAL;
        /** FOLLOW: the points to drive through; the last is the line-up spot. Same list instance for the whole line-up. */
        public List<double[]> waypoints = Collections.emptyList();
        /** FOLLOW: the line-up spot. ROBOT: the pose the power drives toward (for the screen). */
        public Pose2 holdPose;
        /** ROBOT: forward, strafe (+ = left) and turn (+ = counter-clockwise) power, each -1..1. */
        public double cmdForward, cmdStrafe, cmdTurn;
        /** True while the intake roller and corner servos should run (during the wiggle, as in AUTO). */
        public boolean intakeOn;
        /** One-time driver notification: DONE after the first full wiggle (the FLOWER is empty), FAULT when it refused or gave up. */
        public AutoShootController.Cue cue = AutoShootController.Cue.NONE;
        public State state = State.IDLE;
        public Fault fault = Fault.NONE;
        /** The FLOWER being worked (index into FieldGeometry.FLOWER_CENTERS_IN), or -1. */
        public int flower = -1;
        /** The wheel doing the work (LEFT or RIGHT), or null. */
        public IntakeWheel wheel;
        /** Full wiggles done on this press. */
        public int wiggles;
        public String message = "";

        /** The drive command for {@code PedroDrive.apply}. The waypoint list stays the same instance while the line-up is the same. */
        public AutoShootController.Outputs toDriveCommand() {
            AutoShootController.Outputs drive = new AutoShootController.Outputs();
            drive.driveMode = driveMode;
            drive.waypoints = waypoints;
            drive.holdPose = holdPose;
            drive.cmdForward = cmdForward;
            drive.cmdStrafe = cmdStrafe;
            drive.cmdTurn = cmdTurn;
            return drive;
        }
    }

    private final AllianceField field;
    private final Config cfg;

    private State state = State.IDLE;
    private Fault fault = Fault.NONE;
    private final ButtonPress press = new ButtonPress();
    /** Seats the robot on the wiggle start during APPROACH (a new one for each drive in). */
    private FlowerSeat seat = FlowerSeat.seat();
    /** The wiggle's slide control (brakes near each slide's end, holds the wall line firmly). */
    private FlowerSeat slide = FlowerSeat.wiggle();
    /** False until the button was seen released once, so holding it through INIT or a priority feature cannot start the assist. */
    private boolean releasedSeen = false;
    /** True while the button is held but a priority feature has stopped the assist (shown on screen). */
    private boolean blocked;
    private double stateSince;
    private double timeoutSec;
    private double overrideSince = Double.NaN;
    private FlowerPress work;
    private List<double[]> road = Collections.emptyList();
    private FlowerWiggleSequence seq;
    private int wiggles;
    private int failedInARow;
    private AutoShootController.Cue pendingCue = AutoShootController.Cue.NONE;

    /** {@code cfg} is normally {@link Config#fromConstants()}. */
    public FlowerAssist(AllianceField field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
    }

    public State state() {
        return state;
    }

    /** The reason for the last FAULT, or NONE (cleared on release). */
    public Fault fault() {
        return fault;
    }

    /** True while the assist drives the robot (LINE_UP, APPROACH or WIGGLE). */
    public boolean driving() {
        return state == State.LINE_UP || state == State.APPROACH || state == State.WIGGLE;
    }

    /** True during the press itself: the straight drive in and the wiggle. */
    public boolean pressing() {
        return state == State.APPROACH || state == State.WIGGLE;
    }

    /** Priority rule: the FLOWER assist yields to the shoot button, a jam-clear button, a running auto-shoot and a running park. */
    public static boolean otherFeatureActive(boolean shootButtonHeld, boolean unjamHeld, boolean autoShootActive, boolean parkActive) {
        return shootButtonHeld || unjamHeld || autoShootActive || parkActive;
    }

    /** The FLOWER nearest the robot's center, or -1 if none is within {@code Config.maxRangeIn}. */
    public int nearestFlower(Pose2 robot) {
        Point2 at = new Point2(robot.x, robot.y);
        int best = -1;
        double bestIn = cfg.maxRangeIn;
        for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
            double d = field.flowerCenter(i).distanceTo(at);
            if (d <= bestIn) {
                bestIn = d;
                best = i;
            }
        }
        return best;
    }

    /**
     * The wiggle for FLOWER {@code flower} with the wheel on the side the robot is closer to: the line-up spot nearer the robot (a tie:
     * the smaller turn). Null if neither wheel reaches the POLLEN.
     */
    public FlowerPress choose(Pose2 robot, int flower) {
        FlowerPress best = null;
        double bestIn = Double.POSITIVE_INFINITY;
        double bestTurn = Double.POSITIVE_INFINITY;
        for (IntakeWheel w : new IntakeWheel[]{IntakeWheel.LEFT, IntakeWheel.RIGHT}) {
            FlowerPress p = FlowerPress.plan(field, flower, w, GameRules.FLOWER_POLLEN);
            if (!p.reaches()) {
                continue;
            }
            double d = robot.distanceTo(p.lineUp);
            double turn = Angles.distance(robot.heading, p.lineUp.heading);
            if (d < bestIn - 1e-6 || (Math.abs(d - bestIn) <= 1e-6 && turn < bestTurn)) {
                best = p;
                bestIn = d;
                bestTurn = turn;
            }
        }
        return best;
    }

    /**
     * The road to the line-up spot: straight there, or first straight out from the wall when the robot is closer to the wall than the
     * spot (so it never swings across the FLOWER plate).
     */
    List<double[]> roadTo(Pose2 robot, FlowerPress p) {
        List<double[]> pts = new ArrayList<double[]>();
        Point2 here = new Point2(robot.x, robot.y);
        double depth = field.flowerWallDistance(p.flower, here);
        double lineUpDepth = field.flowerWallDistance(p.flower, new Point2(p.lineUp.x, p.lineUp.y));
        if (depth < lineUpDepth - cfg.lineUpTolIn) {
            Point2 n = field.flowerInward(p.flower);
            double out = lineUpDepth - depth;
            pts.add(new double[]{robot.x + n.x * out, robot.y + n.y * out});
        }
        pts.add(new double[]{p.lineUp.x, p.lineUp.y});
        return pts;
    }

    /** Runs one loop and returns what to command. Call once per loop, even when the button is not held (it must see the release). */
    public Outputs update(Inputs in) {
        boolean rising = press.pressed(in.held);
        Outputs out = new Outputs();
        blocked = false;

        // Button let go: hand back control now and forget this press.
        if (!in.held) {
            releasedSeen = true;
            stop(in.nowSec);
            return finish(out);
        }
        // Shoot, jam-clear or park has priority: stop and wait for a fresh press.
        if (in.otherFeatureActive) {
            releasedSeen = false;
            blocked = true;
            stop(in.nowSec);
            return finish(out);
        }
        // Button held while idle: start only on a fresh press after a release.
        if (state == State.IDLE) {
            if (!(rising && releasedSeen)) {
                return finish(out);
            }
            releasedSeen = false;
            wiggles = 0;
            failedInARow = 0;
            if (!plan(in, out)) {
                return finish(out);
            }
        }
        if (state == State.FAULT) {
            return finish(out);
        }
        // Without a trusted field pose the robot cannot find the FLOWER.
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in.nowSec, out);
            return finish(out);
        }
        // Driver override: translation stick pushed hard for a moment = "I want to drive".
        if (in.stickMagnitude > cfg.overrideStick) {
            if (Double.isNaN(overrideSince)) {
                overrideSince = in.nowSec;
            }
            if (in.nowSec - overrideSince >= cfg.overrideSec) {
                fail(Fault.DRIVER_OVERRIDE, in.nowSec, out);
                return finish(out);
            }
        } else {
            overrideSince = Double.NaN;
        }

        switch (state) {
            case LINE_UP:
                lineUp(in, out);
                break;
            case APPROACH:
                approach(in, out);
                break;
            case WIGGLE:
                wiggle(in, out);
                break;
            default:
                break;
        }
        return finish(out);
    }

    /** Picks the FLOWER and the wheel and starts the line-up (or the drive in, if already on the line). False if it refused. */
    private boolean plan(Inputs in, Outputs out) {
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in.nowSec, out);
            return false;
        }
        int flower = nearestFlower(in.pose);
        if (flower < 0) {
            fail(Fault.TOO_FAR, in.nowSec, out);
            return false;
        }
        FlowerPress p = choose(in.pose, flower);
        if (p == null) {
            fail(Fault.NO_REACH, in.nowSec, out);
            return false;
        }
        work = p;
        seq = null;
        if (p.onLine(in.pose, cfg.lineUpTolIn, Math.toRadians(cfg.lineUpDeg))) {
            work = p.startingAt(in.pose);       // already on the straight line in: drive in from here
            startApproach(in.nowSec);
        } else {
            road = roadTo(in.pose, p);
            double travel = 0.0;
            double x = in.pose.x;
            double y = in.pose.y;
            for (double[] pt : road) {
                travel += Math.hypot(pt[0] - x, pt[1] - y);
                x = pt[0];
                y = pt[1];
            }
            timeoutSec = travel / cfg.timeoutSpeedInS + cfg.timeoutExtraSec;
            enter(State.LINE_UP, in.nowSec);
        }
        return true;
    }

    private void startApproach(double now) {
        seat = FlowerSeat.seat();
        slide = FlowerSeat.wiggle();
        double slowInS = Math.max(1e-6, cfg.timeoutSpeedInS * cfg.approachSpeedFraction);
        timeoutSec = work.approachLengthIn / slowInS + cfg.timeoutExtraSec;
        enter(State.APPROACH, now);
    }

    /** LINE_UP: follow the road to the spot in front of the FLOWER; lined up = close, turned and slow. */
    private void lineUp(Inputs in, Outputs out) {
        out.driveMode = AutoShootController.DriveMode.FOLLOW;
        out.waypoints = road;
        out.holdPose = work.lineUp;
        boolean there = in.pose.distanceTo(work.lineUp) <= cfg.lineUpTolIn
                && Math.toDegrees(Angles.distance(in.pose.heading, work.lineUp.heading)) <= cfg.lineUpDeg
                && in.speedInS <= cfg.arriveSpeedInS;
        if (there) {
            startApproach(in.nowSec);
            approach(in, out);
        } else if (in.nowSec - stateSince > timeoutSec) {
            fail(Fault.TIMEOUT, in.nowSec, out);
        }
    }

    /**
     * APPROACH: straight in to the wiggle start with robot power that slows down near it and brakes ({@link FlowerSeat}); the wiggle
     * starts only on the spot and stopped (the old fast arrival rocked back and forth and made the wiggle loop).
     */
    private void approach(Inputs in, Outputs out) {
        Pose2 target = work.start;
        double tol = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
        double[] p = seat.power(in.nowSec, in.pose, target, tol);
        if (seat.seated()) {
            seq = new FlowerWiggleSequence(work, in.nowSec);
            enter(State.WIGGLE, in.nowSec);
            wiggle(in, out);
            return;
        }
        if (in.nowSec - stateSince > timeoutSec) {
            fail(Fault.TIMEOUT, in.nowSec, out);
            return;
        }
        robotPower(out, p, target);
    }

    /** WIGGLE: one wiggle after another until the button is let go; two failed wiggles in a row = stuck. */
    private void wiggle(Inputs in, Outputs out) {
        // Shoved far off the start (a robot hit us): line up again.
        if (in.pose.distanceTo(work.start) > cfg.reapproachIn + Math.abs(work.solution.slideIn)) {
            if (!plan(in, out)) {
                return;
            }
            if (state == State.LINE_UP) {
                lineUp(in, out);
            } else {
                approach(in, out);
            }
            return;
        }
        FlowerWiggleSequence.Command c = seq.update(in.nowSec, in.pose);
        if (seq.finished()) {
            if (seq.failed()) {
                failedInARow++;
            } else {
                failedInARow = 0;
                wiggles++;
                if (wiggles == 1) {
                    pendingCue = AutoShootController.Cue.DONE;     // one rumble: the first full wiggle is done
                }
            }
            if (failedInARow >= MAX_FAILED_WIGGLES) {
                fail(Fault.STUCK, in.nowSec, out);
                return;
            }
            seq = new FlowerWiggleSequence(work, in.nowSec);   // the next wiggle starts from the start pose
            c = seq.update(in.nowSec, in.pose);
        }
        // the same slide control as AUTO: it brakes near each slide's end and holds the wall line firmly
        robotPower(out, slide.power(in.nowSec, in.pose, c.hold, BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN), c.hold);
        out.intakeOn = c.intakeOn;
    }

    /** Robot-centric power {@code p} = {forward, strafe, turn} toward {@code target} (shown on screen). */
    private static void robotPower(Outputs out, double[] p, Pose2 target) {
        out.driveMode = AutoShootController.DriveMode.ROBOT;
        out.cmdForward = p[0];
        out.cmdStrafe = p[1];
        out.cmdTurn = p[2];
        out.holdPose = target;
    }

    /** Back to IDLE (if not already) with no cue and no fault, and forget this press. */
    private void stop(double now) {
        if (state != State.IDLE) {
            enter(State.IDLE, now);
            pendingCue = AutoShootController.Cue.NONE;
            fault = Fault.NONE;
            work = null;
            seq = null;
            road = Collections.emptyList();
        }
    }

    private void enter(State next, double now) {
        state = next;
        stateSince = now;
        overrideSince = Double.NaN;
    }

    /** Gives up: records why, enters FAULT and hands back manual drive until the button is let go. */
    private void fail(Fault why, double now, Outputs out) {
        fault = why;
        enter(State.FAULT, now);
        pendingCue = AutoShootController.Cue.FAULT;
        out.driveMode = AutoShootController.DriveMode.MANUAL;
        out.waypoints = Collections.emptyList();
        out.intakeOn = false;
    }

    private Outputs finish(Outputs out) {
        out.state = state;
        out.fault = fault;
        out.cue = pendingCue;
        pendingCue = AutoShootController.Cue.NONE;
        out.flower = work == null ? -1 : work.flower;
        out.wheel = work == null ? null : work.wheel;
        out.wiggles = wiggles;
        out.message = describe();
        return out;
    }

    private String describe() {
        String button = Controls.FLOWER_BUTTON == null ? "the FLOWER button" : Controls.FLOWER_BUTTON.label();
        switch (state) {
            case IDLE:
                return blocked
                        ? "FLOWER off: shoot, park or a jam-clearing button has priority (let go of " + button + ", then press it again)"
                        : "Ready: drive up to a FLOWER and hold " + button;
            case LINE_UP:
                return "FLOWER: lining up with the " + work.wheel + " wheel";
            case APPROACH:
                return "FLOWER: driving straight in, slowly";
            case WIGGLE:
                return String.format(Locale.ROOT, "FLOWER: wiggling the %s wheel (%d wiggles done), let go to stop", work.wheel, wiggles);
            case FAULT:
            default:
                return faultText();
        }
    }

    private String faultText() {
        switch (fault) {
            case NO_POSE:
                return "FLOWER refused: the robot does not know where it is on the field yet (let the camera see HIVE tags, then press again)";
            case TOO_FAR:
                return String.format(Locale.ROOT, "FLOWER refused: no FLOWER within %.0f in (drive closer, then press again)", cfg.maxRangeIn);
            case NO_REACH:
                return "FLOWER refused: neither intake wheel reaches this FLOWER's POLLEN";
            case TIMEOUT:
                return "FLOWER stopped: lining up took too long (is something blocking it?)";
            case STUCK:
                return "FLOWER stopped: the wheel could not slide twice in a row (is something blocking it?)";
            case DRIVER_OVERRIDE:
                return "FLOWER cancelled: you pushed the stick, so you are driving";
            case NONE:
            default:
                return "FLOWER stopped";
        }
    }
}
