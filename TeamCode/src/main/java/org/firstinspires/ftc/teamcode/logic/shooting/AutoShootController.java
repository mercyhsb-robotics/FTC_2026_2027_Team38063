package org.firstinspires.ftc.teamcode.logic.shooting;

import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shooter;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Hold-a-button "drive to the scoring pose and shoot" state machine (pure Java). Each loop: {@link Inputs} in, {@link Outputs} out.
 * Units: s, in, in/s, radians (names ending in Deg: degrees), tps = ticks/s.
 */
public final class AutoShootController {

    /**
     * Step of the sequence. DONE = volley over, FAULT = gave up; both last until the button is released (IDLE = manual control).
     * If the HIVE tips it goes back to PLAN.
     */
    public enum State { IDLE, PLAN, APPROACH, ALIGN, FEED, DONE, FAULT }

    /** Why the sequence gave up. SPINUP_TIMEOUT: the shot gate never opened (see {@link #lastRefusal}). */
    public enum Fault {
        NONE(""),
        NO_POSE("position unknown"),
        NO_FEASIBLE_POSE("no safe spot, open floor"),
        APPROACH_TIMEOUT("drive took too long"),
        APPROACH_STALLED("robot blocked"),
        ALIGN_TIMEOUT("could not aim in time"),
        SPINUP_TIMEOUT("shot never ready"),
        DRIVER_OVERRIDE("you pushed the left stick"),
        HIVE_NOT_VISIBLE("camera sees no tags");

        /** Plain words for the Driver Hub line (28 characters at most). The name goes to the hub log. */
        public final String words;

        Fault(String words) {
            this.words = words;
        }
    }

    /** First reason the shot gate is closed, most basic first; the feeder runs only when this is NONE. */
    public enum Refusal {
        NONE(""),
        POSE_UNTRUSTED("position unknown"),
        HIVE_UNCONFIRMED("UP cell not confirmed"),
        /** The HIVE may be tipping (G417). */
        TAGS_LOST("HIVE tags lost"),
        OUT_OF_RANGE("too far or too close"),
        ROBOT_MOVING("robot still moving"),
        HEADING_ERROR("not aimed yet"),
        FLYWHEEL_NOT_AT_SPEED("flywheel speeding up"),
        /** G407. */
        VOLLEY_COMPLETE("shot limit reached"),
        /** Everything is ready, the gate arm is still swinging open. */
        GATE_OPENING("gate opening");

        /** Plain words for the Driver Hub line (28 characters at most). The name goes to the hub log. */
        public final String words;

        Refusal(String words) {
            this.words = words;
        }
    }

    /** One-time driver notification (gamepad rumble). ARRIVED = at the scoring pose; STARTED is never sent. */
    public enum Cue { NONE, STARTED, ARRIVED, DONE, FAULT }

    /**
     * Who drives this loop: MANUAL = the sticks; FOLLOW = along {@link Outputs#waypoints}; HOLD = stay at {@link Outputs#holdPose};
     * ROBOT = the camera steers with robot-centric power ({@link Outputs#cmdForward} ...).
     */
    public enum DriveMode { MANUAL, FOLLOW, HOLD, ROBOT }

    /** The settings that differ between TeleOp, AUTO and tests, and the live-tuned ones (read once, at INIT). */
    public static final class Config {
        /** The camera steers (aim, move, turn) while it sees the UP cell; else the Pinpoint holds. */
        public boolean cameraServo;
        /** The servo's gains and dead zones. */
        public CameraServo.Config servo;
        /** True = no field map and no start pose: the camera finds the cell, the Pinpoint carries the aim point through gaps. */
        public boolean cameraOnly;
        /**
         * TeleOp. Field pose trusted: the planner picks the spot and the camera steers whenever it sees the UP cell. Not trusted: works
         * like camera-only.
         */
        public boolean fused;
        /** The Pinpoint may carry the aim point this long (s) after the last camera frame. */
        public double gapMaxSec;
        /** False (AUTO) = the camera only TURNS the robot; the position stays where the route put it. */
        public boolean servoMove = true;
        /** AUTO: shoot from this route pose (already checked). Null = the planner picks. */
        public Pose2 standPose;
        /** With a planned pose the camera may turn / move the robot at most this far from it (deg, in). */
        public double servoLeashTurnDeg, servoLeashMoveIn;
        /** ALIGN: settled = inside this heading error (deg) and the other ALIGN limits for alignSettleSec (s). */
        public double alignHeadingTolDeg, alignSettleSec;
        /** Turned more than this off the hold pose (deg): plan a new route. */
        public double reapproachHeadingDeg;
        /** The camera may nudge the hold pose in ALIGN, in total at most headingTrimMaxDeg (deg). */
        public boolean visionTrim;
        public double headingTrimMaxDeg;
        /** The shooter must point within this of the aim point to feed (deg). */
        public double shotHeadingTolDeg;
        /** AUTO: how long FEED waits for the shot gate (s). */
        public double spinupTimeoutSec;
        /** How many times one press may assume the other cell is up because the tags were never seen. */
        public int maxUnseenFlips;
        /** AUTO's first volley: if a working camera sees no tags at all, trust the match-start belief and shoot. */
        public boolean trustStartBeliefIfBlind;
        /** Ball exit from the rotation center (in): forward (negative = behind it), left. */
        public double launchForwardIn, launchLeftIn;
        /** Shot limit for one press (G407: at most 4). */
        public int maxShots;
        /** TeleOp: FEED never ends by itself (no shot limit, no time limits), only when the button is let go. */
        public boolean feedUntilRelease;
        /** AUTO: longest volley (s), and feeder time with no new shot that means the hopper is empty (s). */
        public double volleyMaxSec, emptyAfterLastShotSec;
        /** After a collect (0 = off): extra time for the first ball (s), and the empty time between balls (s) instead of the one above. */
        public double firstBallMoreSec, emptyBetweenBallsSec;
        /** Flywheel "at speed" window and the dip that counts as a ball (fractions of the target). */
        public double atBelow, atAbove, dipFrac;

        /** The robot's real values. */
        public static Config fromConstants() {
            Config c = new Config();
            c.cameraServo = BioBuzzConstants.CameraServo.ENABLED;
            c.servo = CameraServo.Config.fromConstants();
            c.cameraOnly = BioBuzzConstants.CameraServo.ENABLED && BioBuzzConstants.CameraServo.CAMERA_ONLY;
            c.gapMaxSec = BioBuzzConstants.CameraServo.GAP_MAX_SEC;
            c.servoLeashTurnDeg = BioBuzzConstants.CameraServo.LEASH_TURN_DEG;
            c.servoLeashMoveIn = BioBuzzConstants.CameraServo.LEASH_MOVE_IN;
            c.alignHeadingTolDeg = AutoShoot.ALIGN_HEADING_TOL_DEG;
            c.alignSettleSec = AutoShoot.ALIGN_SETTLE_SEC;
            c.reapproachHeadingDeg = AutoShoot.REAPPROACH_HEADING_DEG;
            c.visionTrim = AutoShoot.VISION_TRIM_ENABLED;
            c.headingTrimMaxDeg = AutoShoot.VISION_HEADING_TRIM_MAX_DEG;
            c.shotHeadingTolDeg = AutoShoot.SHOT_HEADING_TOL_DEG;
            c.spinupTimeoutSec = AutoShoot.SPINUP_TIMEOUT_SEC;
            c.maxUnseenFlips = AutoShoot.MAX_UNSEEN_FLIPS;
            c.launchForwardIn = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
            c.launchLeftIn = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
            c.maxShots = GameRules.POLLEN_CAPACITY;
            c.volleyMaxSec = Shooter.VOLLEY_MAX_SEC;
            c.emptyAfterLastShotSec = Shooter.EMPTY_AFTER_LAST_SHOT_SEC;
            c.atBelow = Shooter.AT_SPEED_BELOW_FRAC;
            c.atAbove = Shooter.AT_SPEED_ABOVE_FRAC;
            c.dipFrac = Shooter.SHOT_DIP_FRAC;
            return c;
        }
    }

    /** Everything measured this loop; build a fresh one every loop. */
    public static final class Inputs {
        public double nowSec;
        /** True while the shoot button is held down. */
        public boolean shootHeld;
        /** The robot's pose; null if there is no odometry. Fused mode: the field pose while trusted, else the plain odometry pose. */
        public Pose2 pose;
        public double speedInS;
        public double omegaRadS;
        /** True once odometry has a trustworthy starting pose (fused mode: while the field pose is known). */
        public boolean poseTrusted;
        /** Measured flywheel speed, ticks/s. */
        public double flywheelTps;
        /** This loop's camera snapshot; the default means no camera. */
        public VisionFrame frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 0.0);
        /** {@link ClusterAnalyzer} output for this frame (own alliance only). */
        public List<ClusterView> views = Collections.emptyList();
        /** Driver translation stick magnitude, 0 to 1. */
        public double stickMagnitude;
        /** Plain odometry heading (rad): the field pose heading can jump when the camera corrects it. NaN = use {@link #pose}'s. */
        public double odomHeadingRad = Double.NaN;
        /** True while the speeds come from working odometry. False: the gate arm opens only once the flywheel is at speed. */
        public boolean motionKnown = true;
    }

    /** Everything to command. Defaults are safe: manual drive, flywheel idle, feeder off. */
    public static final class Outputs {
        public DriveMode driveMode = DriveMode.MANUAL;
        /** FOLLOW: points to drive through (x, y in inches); the last is {@link #holdPose}'s position. */
        public List<double[]> waypoints = Collections.emptyList();
        /** FOLLOW: inches of route driven before turning, and inches before its end where the turn is done; see {@link HeadingProfile}. */
        public double turnHoldIn, turnSettleIn;
        /** FOLLOW: the destination. HOLD: the pose to hold. */
        public Pose2 holdPose;
        /** HOLD: true = "stay here": a pose correction never moves this spot. */
        public boolean holdInPlace;
        /** ROBOT: robot-centric power (0-1, Pedro signs): forward +, strafe + = left, turn + = counter-clockwise. */
        public double cmdForward, cmdStrafe, cmdTurn;
        public double flywheelTargetTps;
        /** Only ever true in FEED, and only once the gate is fully open. */
        public boolean feederOn;
        /** True to open the gate arm; only in ALIGN or FEED. */
        public boolean gateOpen;
        public Cue cue = Cue.NONE;
        // For telemetry.
        public State state = State.IDLE;
        public Fault fault = Fault.NONE;
        public Refusal refusal = Refusal.NONE;
        /** True if the flywheel speed is inside the "at speed" window (in FEED: the debounced answer). */
        public boolean flywheelAtSpeed;
        /** Shots fired since the button was pressed. */
        public int shotsFired;
        /** The cell side being aimed at (null before the first PLAN). */
        public Side targetSide;
        /** Range from the ball exit to the aim point, inches (NaN until a cell is chosen). */
        public double rangeIn = Double.NaN;
        /** Turn still needed to aim, degrees, counter-clockwise positive (NaN: none). */
        public double aimErrorDeg = Double.NaN;
        /** Short status line for the Driver Station. */
        public String message = "";
    }

    /** ALIGN time-out: the shot is still allowed with a range error of this many dead zones. */
    private static final double TIMEOUT_RANGE_DEADBANDS = 3.0;
    /** The first servo step has no previous loop to measure: assume a typical one (s). */
    private static final double FIRST_SERVO_STEP_SEC = 0.02;
    /** Turn-only: extra time (s) after the ALIGN time-out to get the aim inside the shot tolerance. */
    private static final double TURN_ONLY_TIMEOUT_GRACE_SEC = 1.0;
    /** Turn-only: pushed more than this many ALIGN position tolerances off the route pose = the pose hold takes over. */
    private static final double TURN_ONLY_DROP_FACTOR = 2.5;
    /** TeleOp FEED: aim off this long (s) goes back to ALIGN. */
    private static final double REAIM_SEC = 0.3;

    private final Alliance alliance;
    private final FieldModel field;
    private final ScoringPlanner planner;
    private final ShotTable table;
    private final HiveTracker tracker;
    private final Config cfg;
    private final FlywheelReady ready;
    private final VolleyCount volley;
    private final TagWatch tags;
    private final CameraServo servo;
    private final CarriedAim carried;
    private final HeadingHistory headings = new HeadingHistory();
    private final ButtonPress shootPress = new ButtonPress();
    private BallGate gate = new BallGate();

    private State state = State.IDLE;
    private double stateSince;
    private Fault fault = Fault.NONE;
    private Cue pendingCue = Cue.NONE;
    // False until the button was seen up once, so holding it through INIT starts nothing.
    private boolean releasedSeen;
    private double lastNow = Double.NaN;
    private double dt;
    private Pose2 lastPose;
    // Timers (s); NaN = that condition is not true now.
    private double overrideSince = Double.NaN;
    // The stick counts as "the driver takes over" only once it was let go in this press: RT is often pressed while still driving.
    private boolean stickLetGo;
    private double stallSince = Double.NaN;
    private double settledSince = Double.NaN;
    private double aimLostSince = Double.NaN;

    // The target and the plan.
    private Side targetSide;
    private CellSpec cell;
    private ScoringPlanner.Solution solution;
    private boolean onRoutePose;
    private boolean plannedTrusted;
    private double approachTimeout;
    // Fused mode: the camera's last fresh look at the UP cell (it can skip a loop between images).
    private CellSpec seenCell;
    private double seenCellSec = Double.NEGATIVE_INFINITY;
    private double seenCellRangeIn = Double.NaN;

    // ALIGN. lastServoSec: when the camera last steered (NaN = not yet); alignHold: camera lost, stay here; feedHold: aimed, stay here.
    private double lastServoSec = Double.NaN;
    private boolean cameraSteered;
    private double servoAimDeg = Double.NaN;
    private Pose2 alignHold;
    private Pose2 feedHold;
    // The camera pulled the robot past the leash: it is ignored for the rest of this alignment.
    private boolean servoLeashed;
    // Turn-only: the pose hold first puts the robot back on the route pose; whether that was decided yet; the aim is good.
    private boolean turnOnlyPoseHold;
    private boolean turnOnlyGateSet;
    private boolean turnOnlyAimed;
    // TeleOp re-aim from FEED: gate kept open, no ARRIVED cue, no ALIGN time-out fault.
    private boolean reaiming;
    // Camera trims on the planned hold pose; range + = toward the HIVE.
    private double headingTrimRad;
    private double rangeTrimIn;
    private double lastTrimSec = Double.NEGATIVE_INFINITY;

    // FEED. The range and speed are frozen for the volley: a moving target would confuse the shot counter.
    private double frozenRange;
    private double frozenTps;
    private double cameraRangeAtFeed = Double.NaN;
    private double odometryRangeAtFeed = Double.NaN;
    private boolean gateChecked;
    private boolean lastAtSpeed;
    private Refusal lastRefusal = Refusal.NONE;
    private boolean endedEmpty;
    private boolean fullCueGiven;

    /** {@code tracker} is owned and updated by the caller, before each {@link #update}. */
    public AutoShootController(Alliance alliance, FieldModel field, ScoringPlanner planner, ShotTable table,
                               HiveTracker tracker, Config cfg) {
        this.alliance = alliance;
        this.field = field;
        this.planner = planner;
        this.table = table;
        this.tracker = tracker;
        this.cfg = cfg;
        ready = new FlywheelReady(cfg.atBelow, cfg.atAbove, Shooter.AT_SPEED_FLOOR_TPS, Shooter.AT_SPEED_RISE_SEC, Shooter.AT_SPEED_FALL_SEC);
        volley = new VolleyCount(cfg);
        tags = new TagWatch(alliance, field, tracker, cfg);
        servo = new CameraServo(cfg.servo);
        carried = new CarriedAim(cfg.launchForwardIn, cfg.launchLeftIn);
    }

    /** AUTO: use the route runner's gate from now on (it may already be open). Call it after the first update, before the press. */
    public void shareGate(BallGate shared) {
        gate = shared;
    }

    /** True while it holds a "camera lost, stay here" pose (an odometry reset now would move the robot). */
    public boolean holdingInPlace() {
        return alignHold != null;
    }

    public State state() {
        return state;
    }

    /** The reason for the last FAULT, or NONE; cleared when the button is released. */
    public Fault fault() {
        return fault;
    }

    /** Shots fired since the button was pressed. */
    public int shotsFired() {
        return volley.shots();
    }

    /** True if the last volley ended because the feeder ran on with no new shot, whatever the count says (it can miss a ball). */
    public boolean endedEmpty() {
        return endedEmpty;
    }

    /** Feeder time (s) of this FEED, for the log. */
    public double feederSeconds() {
        return volley.feederSeconds();
    }

    /** Feeder time (s) since the last counted shot (all of it with none counted), for the log. */
    public double feederSecondsSinceLastShot() {
        return volley.feederSecondsSinceLastShot();
    }

    /** Last reason the shot gate was shut in this FEED (NONE if it never was). */
    public Refusal lastRefusal() {
        return lastRefusal;
    }

    /** The range (in) frozen when FEED began. For tests. */
    double shotRangeAtFeed() {
        return frozenRange;
    }

    /** The camera's range (in) when FEED began (or the first FEED loop with one); NaN if it had none. For the route log. */
    public double cameraRangeAtFeed() {
        return cameraRangeAtFeed;
    }

    /** The odometry range (in) at the same moment; NaN if none. */
    public double odometryRangeAtFeed() {
        return odometryRangeAtFeed;
    }

    /** True once the shot gate has been checked in this FEED (false on the loop FEED starts). */
    public boolean gateChecked() {
        return gateChecked;
    }

    /** The aim error (deg) the camera servo turned on this loop; NaN if it did not steer. For tests. */
    double servoAimErrorDeg() {
        return servoAimDeg;
    }

    /** The planner's latest answer for this press (null before the first PLAN or after a release). */
    public ScoringPlanner.Solution solution() {
        return solution;
    }

    /** The field pose moved under the route being driven (a camera correction): plan again on the next {@link #update}. */
    public void replan() {
        if (state == State.APPROACH) {
            enter(State.PLAN, lastNow);
        }
    }

    /**
     * Fused mode (the TeleOp pre-spin): the range (in) of the camera's last fresh view of our UP cell; NaN if too old at {@code nowSec}
     * or if the other cell is UP now. Kept every loop, even in IDLE.
     */
    public double upCellRangeSeenLately(double nowSec) {
        boolean current = seenCell != null && seenCell == field.cell(alliance, tracker.upSide()) && sightingFresh(nowSec);
        return current ? seenCellRangeIn : Double.NaN;
    }

    /** Runs one loop; call it every loop, even while the button is not held (it must see the release). */
    public Outputs update(Inputs in) {
        dt = Double.isNaN(lastNow) ? 0.0 : clamp(in.nowSec - lastNow, 0.0, AutoShoot.MAX_LOOP_DT_SEC);
        lastNow = in.nowSec;
        boolean noOdomHeading = Double.isNaN(in.odomHeadingRad) || Double.isInfinite(in.odomHeadingRad);
        headings.record(in.nowSec, !noOdomHeading ? in.odomHeadingRad : in.pose != null ? in.pose.heading : Double.NaN);
        servoAimDeg = Double.NaN;
        Pose2 prevPose = lastPose;
        lastPose = in.pose;
        if (cfg.fused) {
            rememberCellSighting(in);
        }
        boolean freshPress = shootPress.pressed(in.shootHeld);
        Outputs out = new Outputs();
        out.flywheelTargetTps = Shooter.FLYWHEEL_IDLE_TPS;

        if (!in.shootHeld) {
            releasedSeen = true;
            if (state != State.IDLE) {
                enter(State.IDLE, in.nowSec);
                fault = Fault.NONE;
                resetPress();
            }
            return finish(out, in);
        }
        if (state == State.IDLE) {
            if (!freshPress || !releasedSeen) {
                return finish(out, in);
            }
            releasedSeen = false;
            resetPress();
            enter(State.PLAN, in.nowSec);
        }
        if (state != State.DONE && state != State.FAULT && !safetyChecks(in, out, prevPose)) {
            return finish(out, in);
        }
        switch (state) {
            case PLAN:
                plan(in, out);
                break;
            case APPROACH:
                approach(in, out);
                break;
            case ALIGN:
                align(in, out);
                break;
            case FEED:
                feed(in, out);
                break;
            case DONE:
                holdHere(in, out);
                break;
            default:
                break;      // FAULT: the safe defaults
        }
        return finish(out, in);
    }

    /** Checks for every active state; false = it just gave up. */
    private boolean safetyChecks(Inputs in, Outputs out, Pose2 prevPose) {
        if (in.pose == null || (!in.poseTrusted && !cfg.cameraOnly && !cfg.fused)) {
            fail(Fault.NO_POSE, in, out);
            return false;
        }
        // a hard stick push held for a moment = the driver wants to drive; a brief bump is ignored
        if (in.stickMagnitude <= AutoShoot.DRIVER_OVERRIDE_STICK) {
            stickLetGo = true;
            overrideSince = Double.NaN;
        } else if (stickLetGo) {
            if (Double.isNaN(overrideSince)) {
                overrideSince = in.nowSec;
            }
            if (in.nowSec - overrideSince >= AutoShoot.DRIVER_OVERRIDE_SEC) {
                fail(Fault.DRIVER_OVERRIDE, in, out);
                return false;
            }
        }
        tags.update(in, cell, upView(in) != null);
        // Fused mode: the field pose was just found (or lost), so the pose is in another frame now.
        if (cfg.fused && state != State.PLAN && in.poseTrusted != plannedTrusted) {
            boolean cameraOwnsAlign = (state == State.ALIGN && !Double.isNaN(lastServoSec)) || (state == State.FEED && feedHold != null);
            if (in.poseTrusted && cameraOwnsAlign) {
                moveToFieldFrame(in, prevPose);
            } else {
                ready.reset();
                enter(State.PLAN, in.nowSec);
            }
        }
        return true;
    }

    /** The field pose was found while the camera owns the alignment: carry on, only move the held spots to the new frame. */
    private void moveToFieldFrame(Inputs in, Pose2 prevPose) {
        plannedTrusted = true;
        if (feedHold != null) {
            feedHold = in.pose;
        }
        if (alignHold != null) {
            alignHold = in.pose;
        }
        if (prevPose == null) {
            carried.clear();
        } else {
            carried.moveFrame(prevPose, in.pose);
        }
    }

    /** Clears everything that belongs to one press. */
    private void resetPress() {
        volley.newPress();
        tags.reset();
        lastRefusal = Refusal.NONE;
        overrideSince = Double.NaN;
        stickLetGo = false;
        headingTrimRad = 0.0;
        rangeTrimIn = 0.0;
        solution = null;
        cell = null;
        targetSide = null;
        fullCueGiven = false;
        ready.reset();
    }

    private void enter(State next, double now) {
        enter(next, now, false);
    }

    /** Switches state. {@code reaim} = TeleOp FEED to ALIGN only to aim again (see {@link #reaiming}). */
    private void enter(State next, double now, boolean reaim) {
        if ((state == State.FEED || reaiming) && next != State.FEED && !reaim) {
            gate.close();                 // the volley stops: the next one opens the gate again
        }
        reaiming = reaim;
        state = next;
        stateSince = now;
        stallSince = Double.NaN;
        settledSince = Double.NaN;
        if (!reaim) {
            pendingCue = next == State.ALIGN ? Cue.ARRIVED : next == State.DONE ? Cue.DONE : next == State.FAULT ? Cue.FAULT : Cue.NONE;
        }
        if (next == State.APPROACH) {
            tags.drivingAgain();
        }
        if (next != State.FEED) {
            feedHold = null;
        }
        if (next == State.ALIGN || next == State.PLAN || next == State.APPROACH) {
            alignHold = null;
            servoLeashed = false;
            turnOnlyGateSet = false;
            turnOnlyPoseHold = false;
            turnOnlyAimed = false;
            cameraSteered = false;
            lastServoSec = Double.NaN;
            servo.reset();
        }
    }

    /** Gives up: manual drive, feeder off, flywheel idle until the button is released. */
    private void fail(Fault why, Inputs in, Outputs out) {
        fault = why;
        enter(State.FAULT, in.nowSec);
        out.feederOn = false;
        out.driveMode = DriveMode.MANUAL;
        out.waypoints = Collections.emptyList();
        out.flywheelTargetTps = Shooter.FLYWHEEL_IDLE_TPS;
    }

    private static void holdHere(Inputs in, Outputs out) {
        out.driveMode = DriveMode.HOLD;
        out.holdPose = in.pose;
        out.holdInPlace = true;
    }

    // ---- PLAN and APPROACH ----

    /** PLAN: pick the UP cell, get the closest safe pose, then go to APPROACH (or ALIGN if there already). */
    private void plan(Inputs in, Outputs out) {
        targetSide = tracker.upSide();
        cell = field.cell(alliance, targetSide);
        out.flywheelTargetTps = table.velocityAt(bestRange(in));    // a pre-spun wheel must not drop to idle for a loop
        plannedTrusted = in.poseTrusted;
        if (cfg.cameraOnly || (cfg.fused && !in.poseTrusted)) {
            startCameraAlign(in, out);
            return;
        }
        onRoutePose = cfg.standPose != null;
        solution = onRoutePose ? planner.standAt(in.pose, cell, cfg.standPose) : planner.solve(in.pose, cell);
        if (onRoutePose && !planner.inBand(solution.rangeIn)) {
            // too close to an end of the shot table: a small camera range error would refuse every shot
            onRoutePose = false;
            solution = planner.solve(in.pose, cell);
        }
        // Outside the cone the camera would only fix aim and range, not the angle: drive the route first.
        boolean cameraTakesOver = cfg.fused && cameraSawCellLately(in) && insideCone(in);
        if (!solution.ok()) {
            if (cameraTakesOver) {
                startCameraAlign(in, out);
            } else {
                fail(Fault.NO_FEASIBLE_POSE, in, out);
            }
            return;
        }
        headingTrimRad = 0.0;
        rangeTrimIn = 0.0;
        double dist = PathPlanner.length(in.pose.x, in.pose.y, solution.waypoints);
        approachTimeout = dist / AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S + AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
        if (cameraTakesOver || arrivedNear(in)) {
            enter(State.ALIGN, in.nowSec);
            align(in, out);
        } else {
            enter(State.APPROACH, in.nowSec);
            approach(in, out);
        }
    }

    /** ALIGN with no plan: the camera must find the cell. */
    private void startCameraAlign(Inputs in, Outputs out) {
        solution = null;
        headingTrimRad = 0.0;
        rangeTrimIn = 0.0;
        carried.clear();
        enter(State.ALIGN, in.nowSec);
        align(in, out);
    }

    /** True if the ball exit, with the robot turned in place to aim, is inside the planner's cone in front of the cell. */
    private boolean insideCone(Inputs in) {
        Pose2 aimed = in.pose.withHeading(
                ShotGeometry.aimHeading(in.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY));
        double offDeg = Math.toDegrees(Math.abs(ShotGeometry.azimuthOffAxis(aimed, cfg.launchForwardIn, cfg.launchLeftIn, cell)));
        return offDeg <= planner.config().coneHalfAngleDeg;
    }

    /** True without a field position to plan from: camera-only mode, or fused mode without a plan. */
    private boolean camOnly() {
        return cfg.cameraOnly || (cfg.fused && solution == null);
    }

    private void rememberCellSighting(Inputs in) {
        if (!in.frame.usable() || in.frame.ageSec > BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC) {
            return;
        }
        CellSpec up = field.cell(alliance, tracker.upSide());
        ClusterView v = upViewOf(in, up);
        if (v != null && v.hasGeometry) {
            seenCell = up;
            seenCellSec = in.nowSec;
            seenCellRangeIn = v.rangeIn;
        }
    }

    private boolean sightingFresh(double nowSec) {
        return nowSec - seenCellSec <= BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC;
    }

    /** Fused mode: true if the camera may steer (aim and move) and just saw the cell we aim at. */
    private boolean cameraSawCellLately(Inputs in) {
        return cfg.cameraServo && cfg.servoMove && seenCell == cell && sightingFresh(in.nowSec);
    }

    /** True if close enough to the planned pose to start ALIGN, and HOLD can turn the robot there without touching a wall. */
    private boolean arrivedNear(Inputs in) {
        return in.pose.distanceTo(solution.pose) <= AutoShoot.APPROACH_HANDOFF_IN
                && headingErrorDeg(in, solution.pose) <= AutoShoot.APPROACH_HANDOFF_DEG
                && in.speedInS <= AutoShoot.APPROACH_HANDOFF_SPEED_IN_S
                && (onRoutePose || planner.holdIsSafe(in.pose, solution.pose));
    }

    /** APPROACH: follow the planned route; watch for arrival, a time-out or a stall. */
    private void approach(Inputs in, Outputs out) {
        if (retargetIfHiveChanged(in, out)) {
            return;
        }
        out.driveMode = DriveMode.FOLLOW;
        out.waypoints = solution.waypoints;
        out.turnHoldIn = solution.turnHoldIn;
        out.turnSettleIn = solution.turnSettleIn;
        out.holdPose = solution.pose;
        out.flywheelTargetTps = table.velocityAt(odometryRange(in));    // spin up on the way

        if (arrivedNear(in)) {
            enter(State.ALIGN, in.nowSec);
            align(in, out);
            return;
        }
        double elapsed = in.nowSec - stateSince;
        if (elapsed > approachTimeout) {
            fail(Fault.APPROACH_TIMEOUT, in, out);
            return;
        }
        // stall: barely moving while far from the pose
        boolean slow = elapsed > AutoShoot.APPROACH_STALL_GRACE_SEC && in.speedInS < AutoShoot.APPROACH_STALL_SPEED_IN_S
                && in.pose.distanceTo(solution.pose) > AutoShoot.APPROACH_STALL_MIN_DIST_IN;
        if (!slow) {
            stallSince = Double.NaN;
        } else if (Double.isNaN(stallSince)) {
            stallSince = in.nowSec;
        }
        if (slow && in.nowSec - stallSince >= AutoShoot.APPROACH_STALL_SEC) {
            fail(Fault.APPROACH_STALLED, in, out);
        }
    }

    /**
     * Plans again if the tracker now believes the other cell is up (fired shots stay counted), and handles a camera that never sees the
     * tags. True = the state changed: the caller must stop.
     */
    private boolean retargetIfHiveChanged(Inputs in, Outputs out) {
        if (cell != null && tracker.upSide() != targetSide) {
            tags.newTarget();
            if (volley.full() && !cfg.feedUntilRelease) {
                enter(State.DONE, in.nowSec);
                return true;
            }
            enter(State.PLAN, in.nowSec);
            ready.reset();
            plan(in, out);
            return true;
        }
        // Fused mode without a field pose is not "at the pose": not seeing the tags there says nothing about the HIVE.
        boolean standing = (state == State.ALIGN || state == State.FEED) && !(cfg.fused && solution == null);
        if (!standing || !tags.unseenTooLong(in) || (cfg.trustStartBeliefIfBlind && tags.trustStartBelief())) {
            return false;
        }
        if (!tags.flip(cfg.maxUnseenFlips)) {
            fail(Fault.HIVE_NOT_VISIBLE, in, out);
            return true;
        }
        enter(State.PLAN, in.nowSec);
        plan(in, out);
        return true;
    }

    // ---- ALIGN ----

    /** The pose ALIGN and FEED hold: "stay here" if one is set or there is no plan, else the planned pose plus the camera trims. */
    private Pose2 holdPose() {
        if (feedHold != null) {
            return feedHold;
        }
        if (alignHold != null) {
            return alignHold;
        }
        if (solution == null) {
            return lastPose;
        }
        Pose2 base = solution.pose;
        // The shooter fires out the back, so a range trim toward the HIVE moves the robot backward.
        double x = base.x - rangeTrimIn * Math.cos(base.heading);
        double y = base.y - rangeTrimIn * Math.sin(base.heading);
        return new Pose2(x, y, Angles.normalize(base.heading + headingTrimRad));
    }

    /** Commands {@link #holdPose} and returns it. */
    private Pose2 hold(Outputs out) {
        out.driveMode = DriveMode.HOLD;
        out.holdPose = holdPose();
        out.holdInPlace = feedHold != null || alignHold != null || solution == null;
        return out.holdPose;
    }

    /** ALIGN: the camera steers while it sees the UP cell, else hold the pose; feed once the robot has stayed settled long enough. */
    private void align(Inputs in, Outputs out) {
        if (retargetIfHiveChanged(in, out)) {
            return;
        }
        ClusterView view = steeringView(in);
        if (view != null) {
            double turned = headings.turnOver(in.nowSec, Math.max(0.0, in.frame.ageSec), in.omegaRadS);
            double[] aim = carried.now(view, in.frame.tags, turned);
            carried.see(in.nowSec, in.pose, aim);
            cameraAlign(in, out, aim);
            return;
        }
        if (camOnly()) {
            if (carried.fresh(in.nowSec, cfg.gapMaxSec)) {
                cameraAlign(in, out, carried.from(in.pose));
            } else if (!carried.known() && in.nowSec - stateSince <= cfg.gapMaxSec) {
                waitForCamera(out);         // nothing seen yet: give the camera time to find the cell
            } else if (cfg.fused && in.poseTrusted) {
                plan(in, out);
            } else {
                fail(cfg.fused ? Fault.NO_POSE : Fault.HIVE_NOT_VISIBLE, in, out);
            }
            return;
        }
        if (cfg.fused && fusedWithoutCamera(in, out)) {
            return;
        }
        if (cfg.servoMove && !Double.isNaN(lastServoSec) && alignHold == null) {
            alignHold = in.pose;            // the camera was steering and is now blind: stay here
        }
        poseAlign(in, out);
    }

    /** Stand still with the flywheel at shot speed until the next camera image. */
    private void waitForCamera(Outputs out) {
        out.driveMode = DriveMode.ROBOT;
        out.flywheelTargetTps = table.velocityAt(wantedRange());
    }

    /** ALIGN by odometry: hold the pose, let the camera trim it. */
    private void poseAlign(Inputs in, Outputs out) {
        Pose2 hold = hold(out);
        out.flywheelTargetTps = table.velocityAt(bestRange(in));
        double posErr = in.pose.distanceTo(hold);
        double headErr = headingErrorDeg(in, hold);
        // Pushed or turned far away: holding could spin a corner through a wall, so plan a new route.
        if (posErr > AutoShoot.REAPPROACH_IN || headErr > cfg.reapproachHeadingDeg) {
            plan(in, out);
            return;
        }
        boolean nearHold = posErr <= AutoShoot.VISION_TRIM_ENTER_POS_FACTOR * AutoShoot.ALIGN_POS_TOL_IN
                && headErr <= AutoShoot.VISION_TRIM_ENTER_HEADING_DEG;
        // not after the camera turned the robot in turn-only mode: the hold heading is already where the camera put it
        if (cfg.visionTrim && nearHold && solution != null && !servoLeashed && !(cameraSteered && !cfg.servoMove)) {
            applyVisionTrim(in);
            hold = hold(out);
            posErr = in.pose.distanceTo(hold);
            headErr = headingErrorDeg(in, hold);
        }
        boolean settled = posErr <= AutoShoot.ALIGN_POS_TOL_IN && headErr <= cfg.alignHeadingTolDeg && still(in);
        if (settledLongEnough(settled, in.nowSec)) {
            startFeed(in);
            return;
        }
        double elapsed = in.nowSec - stateSince;
        // Turn-only: the camera was turning us and lost a frame: hold a moment longer, the next frame decides.
        boolean inGrace = !cfg.servoMove && cameraSteered && !servoLeashed
                && elapsed < AutoShoot.ALIGN_TIMEOUT_SEC + TURN_ONLY_TIMEOUT_GRACE_SEC;
        if (elapsed < AutoShoot.ALIGN_TIMEOUT_SEC || inGrace) {
            return;
        }
        // never settled perfectly (a mecanum drive rarely does): shoot anyway if close enough and aimed
        if (posErr <= AutoShoot.SHOT_RELAXED_POS_TOL_IN && aimedToShoot(in)) {
            startFeed(in);
        } else if (!reaimWaits()) {
            fail(Fault.ALIGN_TIMEOUT, in, out);
        }
    }

    /** True if the robot moves and turns slowly enough to count as settled. */
    private static boolean still(Inputs in) {
        return in.speedInS <= AutoShoot.ALIGN_SPEED_TOL_IN_S
                && Math.toDegrees(Math.abs(in.omegaRadS)) <= AutoShoot.ALIGN_OMEGA_TOL_DEG_S;
    }

    /** Call once per ALIGN loop; true once settled for alignSettleSec (s) in a row. */
    private boolean settledLongEnough(boolean settled, double now) {
        if (!settled) {
            settledSince = Double.NaN;
        } else if (Double.isNaN(settledSince)) {
            settledSince = now;
        }
        return !Double.isNaN(settledSince) && now - settledSince >= cfg.alignSettleSec;
    }

    /**
     * Fused mode with a plan, no camera image this loop. True if it set this loop's outputs; false = hold the pose by odometry.
     * It was steering: the Pinpoint carries the aim point for gapMaxSec, then stay here if aimed and at the range, else plan again.
     */
    private boolean fusedWithoutCamera(Inputs in, Outputs out) {
        if (Double.isNaN(lastServoSec)) {
            if (!cameraSawCellLately(in)) {
                return false;
            }
            waitForCamera(out);
            return true;
        }
        if (alignHold != null) {
            return false;
        }
        if (carried.fresh(in.nowSec, cfg.gapMaxSec)) {
            cameraAlign(in, out, carried.from(in.pose));
            return true;
        }
        if (Math.toDegrees(Math.abs(odometryAimError(in.pose))) <= cfg.shotHeadingTolDeg
                && rangeOkOnTimeout(odometryRange(in), wantedRange())) {
            alignHold = in.pose;
            return false;
        }
        plan(in, out);
        return true;
    }

    /** The camera view that may steer now: the UP cell, with a position, from a fresh frame. Null = use the Pinpoint. */
    private ClusterView steeringView(Inputs in) {
        if (!cfg.cameraServo || servoLeashed || !in.frame.usable() || in.frame.ageSec > BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC) {
            return null;
        }
        ClusterView v = upView(in);
        if (v == null || !v.hasGeometry) {
            return null;
        }
        // The leash (not in fused mode): a wrong camera must not walk the robot away from the planned pose.
        if (solution != null && !cfg.fused && (in.pose.distanceTo(solution.pose) > cfg.servoLeashMoveIn
                || headingErrorDeg(in, solution.pose) > cfg.servoLeashTurnDeg)) {
            servoLeashed = true;
            alignHold = null;
            lastServoSec = Double.NaN;
            return null;
        }
        return solution != null && !cfg.servoMove && turnOnlyNeedsPoseHold(in) ? null : v;
    }

    /** Camera ALIGN: aim, move and turn from the measured aim. Once aimed, at the wanted range and still, FEED holds that pose. */
    private void cameraAlign(Inputs in, Outputs out, double[] aim) {
        double rangeIn = aim[1];
        boolean turnOnly = !cfg.servoMove;
        alignHold = null;
        double stepSec = Double.isNaN(lastServoSec) ? FIRST_SERVO_STEP_SEC
                : clamp(in.nowSec - lastServoSec, 0.0, AutoShoot.MAX_LOOP_DT_SEC);
        lastServoSec = in.nowSec;
        cameraSteered = true;
        double wanted = turnOnly ? rangeIn : wantedRange();     // turn-only: the servo never drives
        CameraServo.Command c = servo.update(stepSec, aim[0], rangeIn, wanted, headings.turnRate(in.omegaRadS));
        servoAimDeg = Math.toDegrees(aim[0]);
        double aimDeg = Math.toDegrees(Math.abs(aim[0]));
        boolean aimed = c.aimed;
        double turn = c.turn;
        if (turnOnly) {
            // Stop inside the ALIGN tolerance, turn again only past tolerance x exit ratio; never outside the shot tolerance.
            double enterDeg = Math.min(cfg.alignHeadingTolDeg, cfg.shotHeadingTolDeg);
            double exitDeg = Math.min(Math.max(enterDeg * cfg.servo.exitRatio, enterDeg), cfg.shotHeadingTolDeg);
            turnOnlyAimed = aimDeg <= (turnOnlyAimed ? exitDeg : enterDeg);
            aimed = turnOnlyAimed;
            if (aimed) {
                servo.reset();
                turn = 0.0;
            }
            if (solution != null) {
                double max = Math.toRadians(cfg.servoLeashTurnDeg);
                headingTrimRad = clamp(Angles.error(solution.pose.heading, in.pose.heading), -max, max);
            }
        }
        double shotRange = rangeFromPlan() ? odometryRange(in) : rangeIn;
        out.driveMode = DriveMode.ROBOT;
        out.cmdForward = c.forward;
        out.cmdStrafe = c.strafe;
        out.cmdTurn = turn;
        out.flywheelTargetTps = table.velocityAt(shotRange);
        out.rangeIn = shotRange;

        boolean settled = settledLongEnough(aimed && c.ranged && still(in), in.nowSec);
        double elapsed = in.nowSec - stateSince;
        boolean timedOut = elapsed >= AutoShoot.ALIGN_TIMEOUT_SEC;
        if (settled || (timedOut && aimDeg <= cfg.shotHeadingTolDeg && rangeOkOnTimeout(rangeIn, wanted))) {
            if (rangeFromPlan() && in.pose.distanceTo(solution.pose) > AutoShoot.ALIGN_POS_TOL_IN) {
                turnOnlyPoseHold = true;        // aimed, but pushed off the planned spot: go back first, then aim again
                settledSince = Double.NaN;
            } else {
                feedHold = rangeFromPlan() ? aimedAtPlannedSpot(in) : in.pose;
                startFeed(in);
            }
        } else if (timedOut && !reaimWaits()
                && (!turnOnly || elapsed >= AutoShoot.ALIGN_TIMEOUT_SEC + TURN_ONLY_TIMEOUT_GRACE_SEC)) {
            fail(Fault.ALIGN_TIMEOUT, in, out);
        }
    }

    /** The planned spot with the camera's heading, turned by how much the aim point's direction differs between here and there. */
    private Pose2 aimedAtPlannedSpot(Inputs in) {
        Pose2 spot = solution.pose.withHeading(in.pose.heading);
        double shift = odometryAimError(spot) - odometryAimError(in.pose);
        return spot.withHeading(Angles.normalize(in.pose.heading + Angles.normalize(shift)));
    }

    /** TeleOp re-aim with RT still held: a time-out keeps aiming (flywheel spinning) instead of a FAULT. */
    private boolean reaimWaits() {
        return reaiming && cfg.feedUntilRelease;
    }

    /** Turn-only: true while the pose hold must first put the robot back on the route pose (with hysteresis). */
    private boolean turnOnlyNeedsPoseHold(Inputs in) {
        double off = in.pose.distanceTo(solution.pose);
        if (!turnOnlyGateSet) {
            turnOnlyGateSet = true;
            turnOnlyPoseHold = off > AutoShoot.ALIGN_POS_TOL_IN;
        } else if (turnOnlyPoseHold && off <= AutoShoot.ALIGN_POS_TOL_IN) {
            turnOnlyPoseHold = false;           // back on the spot: the camera turns again, from a fresh start
            lastServoSec = Double.NaN;
            settledSince = Double.NaN;
            turnOnlyAimed = false;
            servo.reset();
        } else if (!turnOnlyPoseHold && off > TURN_ONLY_DROP_FACTOR * AutoShoot.ALIGN_POS_TOL_IN) {
            turnOnlyPoseHold = true;
            settledSince = Double.NaN;
        }
        return turnOnlyPoseHold;
    }

    /** Lets the camera nudge the hold heading and range in small limited steps. */
    private void applyVisionTrim(Inputs in) {
        if (!in.frame.usable() || !in.frame.newFrame || in.nowSec - lastTrimSec < AutoShoot.VISION_TRIM_PERIOD_SEC) {
            return;
        }
        ClusterView view = upView(in);
        if (view == null) {
            return;
        }
        lastTrimSec = in.nowSec;
        if (view.hasBearing) {
            double step = Math.toRadians(AutoShoot.VISION_HEADING_STEP_DEG);
            double max = Math.toRadians(cfg.headingTrimMaxDeg);
            headingTrimRad = clamp(headingTrimRad + clamp(AutoShoot.VISION_HEADING_GAIN * view.aimErrorRad, -step, step), -max, max);
        }
        if (view.hasGeometry) {
            double step = AutoShoot.VISION_RANGE_STEP_IN;
            double max = AutoShoot.VISION_RANGE_TRIM_MAX_IN;
            double before = rangeTrimIn;
            rangeTrimIn = clamp(before + clamp(AutoShoot.VISION_RANGE_GAIN * (view.rangeIn - solution.rangeIn), -step, step), -max, max);
            if (!planner.standingPoseFree(holdPose())) {
                rangeTrimIn = before;           // never trim into a wall or the HIVE frame
            }
        }
    }

    // ---- FEED ----

    /** ALIGN is done: switch to FEED and lock in the range and flywheel speed for the volley. */
    private void startFeed(Inputs in) {
        enter(State.FEED, in.nowSec);
        aimLostSince = Double.NaN;
        endedEmpty = false;
        lastRefusal = Refusal.NONE;
        gateChecked = false;
        cameraRangeAtFeed = Double.NaN;
        odometryRangeAtFeed = Double.NaN;
        rememberRangesAtFeed(in);
        if (rangeFromPlan()) {
            frozenRange = odometryRangeFrom(holdPose());
        } else {
            frozenRange = Double.isNaN(cameraRangeAtFeed) ? odometryRange(in) : cameraRangeAtFeed;
        }
        frozenTps = table.velocityAt(frozenRange);
        volley.startFeed();
    }

    /** For the route log: the first camera range in this FEED and the odometry range at that moment. */
    private void rememberRangesAtFeed(Inputs in) {
        ClusterView v = rangedView(in);
        if (Double.isNaN(cameraRangeAtFeed) && v != null) {
            cameraRangeAtFeed = v.rangeIn;
            odometryRangeAtFeed = odometryRange(in);
        }
    }

    /** FEED: hold the pose, feed only while the shot gate is open, count balls. */
    private void feed(Inputs in, Outputs out) {
        if (retargetIfHiveChanged(in, out)) {
            return;
        }
        Pose2 hold = hold(out);
        out.flywheelTargetTps = frozenTps;
        out.rangeIn = frozenRange;
        if (in.pose.distanceTo(hold) > AutoShoot.REAPPROACH_IN || headingErrorDeg(in, hold) > cfg.reapproachHeadingDeg) {
            enter(State.ALIGN, in.nowSec);      // pushed far away: ALIGN plans a new route
            align(in, out);
            return;
        }
        rememberRangesAtFeed(in);

        lastAtSpeed = ready.update(in.nowSec, true, frozenTps, in.flywheelTps);
        // a HOLD that still pushes the robot back to its spot counts as moving
        boolean pushing = in.pose.distanceTo(hold) > Math.max(AutoShoot.ALIGN_POS_TOL_IN, AutoShoot.SHOT_RELAXED_POS_TOL_IN)
                || !aimedToShoot(in);
        gate.update(in.nowSec, true, lastAtSpeed, gateSpeedInS(in), gateTurnDegS(in), pushing);
        boolean countable = volley.canCount(in.nowSec, lastAtSpeed, frozenTps, in.flywheelTps);
        Refusal refusal = evaluateGate(in, lastAtSpeed && countable);
        gateChecked = true;
        out.feederOn = refusal == Refusal.NONE && gate.fullyOpen();     // a POLLEN would jam against a half-open arm
        out.refusal = refusal == Refusal.NONE && !out.feederOn ? Refusal.GATE_OPENING : refusal;
        if (out.refusal != Refusal.NONE) {
            lastRefusal = out.refusal;
        }
        if (out.feederOn) {
            gate.feederRan();
        }
        volley.update(in.nowSec, dt, out.feederOn, lastAtSpeed, frozenTps, in.flywheelTps);

        if (cfg.feedUntilRelease) {
            keepFeeding(in, out, refusal == Refusal.HEADING_ERROR);
        } else {
            endVolleyIfDone(in, out);
        }
    }

    /** TeleOp: feed until the button is let go. Aim lost for a moment = aim again; one buzz when the shot limit is counted. */
    private void keepFeeding(Inputs in, Outputs out, boolean aimLost) {
        if (!aimLost) {
            aimLostSince = Double.NaN;
        } else if (Double.isNaN(aimLostSince)) {
            aimLostSince = in.nowSec;
        } else if (in.nowSec - aimLostSince >= REAIM_SEC) {
            aimLostSince = Double.NaN;
            enter(State.ALIGN, in.nowSec, true);
            align(in, out);
            return;
        }
        if (volley.full() && !fullCueGiven) {
            fullCueGiven = true;
            pendingCue = Cue.DONE;
        }
    }

    /** AUTO: DONE when the volley is full, the hopper is empty or the time is up. */
    private void endVolleyIfDone(Inputs in, Outputs out) {
        double elapsed = in.nowSec - stateSince;
        if (volley.full()) {
            enter(State.DONE, in.nowSec);
            holdHere(in, out);
        } else if ((out.feederOn && volley.hopperEmpty()) || volley.dipsMissed()) {
            endedEmpty = true;
            enter(State.DONE, in.nowSec);
        } else if (volley.feederSeconds() == 0.0 && elapsed > cfg.spinupTimeoutSec) {
            fail(Fault.SPINUP_TIMEOUT, in, out);
        } else if (elapsed > cfg.volleyMaxSec + cfg.spinupTimeoutSec) {
            endedEmpty = volley.noBallSinceLastShot();
            enter(State.DONE, in.nowSec);
        }
    }

    /** The first reason a ball may NOT be fed now, or NONE. */
    private Refusal evaluateGate(Inputs in, boolean atSpeed) {
        if (!in.poseTrusted && !camOnly()) {
            return Refusal.POSE_UNTRUSTED;
        }
        // G417: launch only into an UP cell. With no usable camera the driver's button is the only word on it.
        if (tags.cameraDecides(in) && tags.unconfirmed()) {
            return Refusal.HIVE_UNCONFIRMED;
        }
        if (tags.tagsLost(in.nowSec)) {
            return Refusal.TAGS_LOST;
        }
        if (!table.inRange(frozenRange)) {
            return Refusal.OUT_OF_RANGE;
        }
        if (in.speedInS > AutoShoot.SHOT_MAX_SPEED_IN_S || Math.toDegrees(Math.abs(in.omegaRadS)) > AutoShoot.SHOT_MAX_OMEGA_DEG_S) {
            return Refusal.ROBOT_MOVING;
        }
        if (!aimedToShoot(in)) {
            return Refusal.HEADING_ERROR;
        }
        if (!atSpeed) {
            return Refusal.FLYWHEEL_NOT_AT_SPEED;
        }
        return volley.full() && !cfg.feedUntilRelease ? Refusal.VOLLEY_COMPLETE : Refusal.NONE;
    }

    // ---- aim and range ----

    /** This frame's view of the cell we aim at, only if it reads UP; else null. */
    private ClusterView upView(Inputs in) {
        return upViewOf(in, cell);
    }

    private static ClusterView upViewOf(Inputs in, CellSpec wanted) {
        for (ClusterView v : in.views) {
            if (v.cell == wanted && v.orientation == ClusterView.Orientation.UP) {
                return v;
            }
        }
        return null;
    }

    /** {@link #upView} with a position, from a usable frame; else null. */
    private ClusterView rangedView(Inputs in) {
        ClusterView v = upView(in);
        return v != null && v.hasGeometry && in.frame.usable() ? v : null;
    }

    /** True if the shooter points at the aim point: by the camera if it sees the cell, else by odometry (plus the camera trim). */
    private boolean aimedToShoot(Inputs in) {
        ClusterView v = upView(in);
        if (v != null && v.hasBearing && in.frame.usable()) {
            return Math.toDegrees(Math.abs(v.aimErrorRad)) <= cfg.shotHeadingTolDeg;
        }
        // The trim moves the hold heading off the odometry aim on purpose, so allow that much more.
        double tolerance = cfg.shotHeadingTolDeg + Math.toDegrees(Math.abs(headingTrimRad));
        if (camOnly()) {
            return carried.fresh(in.nowSec, cfg.gapMaxSec) && Math.toDegrees(Math.abs(carried.from(in.pose)[0])) <= tolerance;
        }
        return Math.toDegrees(Math.abs(odometryAimError(in.pose))) <= tolerance;
    }

    private double odometryAimError(Pose2 pose) {
        return ShotGeometry.aimError(pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
    }

    private static double headingErrorDeg(Inputs in, Pose2 target) {
        return Math.toDegrees(Angles.distance(in.pose.heading, target.heading));
    }

    /** The range to stand at (in): the planner's choice, or the preferred one (kept inside the shot table). */
    private double wantedRange() {
        if (solution != null) {
            return solution.rangeIn;
        }
        return clamp(AutoShoot.PREFERRED_RANGE_IN, table.minRange() + Shooter.RANGE_MARGIN_IN, table.maxRange() - Shooter.RANGE_MARGIN_IN);
    }

    private boolean rangeOkOnTimeout(double rangeIn, double wantedIn) {
        return Math.abs(rangeIn - wantedIn) <= TIMEOUT_RANGE_DEADBANDS * cfg.servo.rangeDeadbandIn;
    }

    /** AUTO turn-only with a plan: the route checked the spot, so the range comes from its geometry, never from one camera frame. */
    private boolean rangeFromPlan() {
        return !cfg.servoMove && solution != null && !camOnly();
    }

    private double odometryRangeFrom(Pose2 pose) {
        return ShotGeometry.rangeTo(pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
    }

    private double odometryRange(Inputs in) {
        if (camOnly()) {
            return carried.known() ? carried.from(in.pose)[1] : AutoShoot.PREFERRED_RANGE_IN;
        }
        return odometryRangeFrom(in.pose);
    }

    /** The camera's range when usable, else odometry. */
    private double bestRange(Inputs in) {
        ClusterView v = rangeFromPlan() ? null : rangedView(in);
        return v != null ? v.rangeIn : odometryRange(in);
    }

    // ---- outputs ----

    /** The last step of every update(): fills in the rest of the Outputs and runs the gate arm. */
    private Outputs finish(Outputs out, Inputs in) {
        out.state = state;
        out.fault = fault;
        out.shotsFired = volley.shots();
        out.targetSide = targetSide;
        out.cue = pendingCue;
        pendingCue = Cue.NONE;
        if (cell != null && in.pose != null) {
            if (Double.isNaN(out.rangeIn)) {
                out.rangeIn = odometryRange(in);
            }
            out.aimErrorDeg = Math.toDegrees(odometryAimError(in.pose));
        }
        if (state != State.FEED) {
            out.feederOn = false;
            double speed = gateSpeedInS(in);
            double turn = gateTurnDegS(in);
            if (state == State.ALIGN && !Double.isNaN(speed) && !Double.isNaN(turn)) {
                gate.update(in.nowSec, true, false, speed, turn, driveCommanded(out, in));      // aiming: it may open early
            } else {
                gate.close();
            }
        }
        out.gateOpen = gate.commandedOpen();
        out.flywheelAtSpeed = state == State.FEED && gateChecked ? lastAtSpeed
                : ready.rawInWindow(out.flywheelTargetTps, in.flywheelTps);
        out.message = describe(out);
        return out;
    }

    /** Speed (in/s) for the gate arm; NaN when the odometry is not working. */
    private static double gateSpeedInS(Inputs in) {
        return in.motionKnown ? in.speedInS : Double.NaN;
    }

    /** Turn rate (deg/s) for the gate arm; NaN when the odometry is not working. */
    private static double gateTurnDegS(Inputs in) {
        return in.motionKnown ? Math.toDegrees(Math.abs(in.omegaRadS)) : Double.NaN;
    }

    /** ALIGN: true if this loop's drive command moves the robot (a HOLD: while it is not yet at its pose). */
    private boolean driveCommanded(Outputs out, Inputs in) {
        switch (out.driveMode) {
            case FOLLOW:
                return true;
            case ROBOT:
                return out.cmdForward != 0.0 || out.cmdStrafe != 0.0 || out.cmdTurn != 0.0;
            case MANUAL:
                return in.stickMagnitude > 0.0;
            default:
                return in.pose.distanceTo(out.holdPose) > AutoShoot.ALIGN_POS_TOL_IN
                        || headingErrorDeg(in, out.holdPose) > cfg.alignHeadingTolDeg;
        }
    }

    /** A short status line for the Driver Station. */
    private String describe(Outputs out) {
        switch (state) {
            case IDLE:
                return "Ready";
            case PLAN:
                return "Planning";
            case APPROACH:
                return "Driving to the scoring pose";
            case ALIGN:
                return "Aligning" + tags.note();
            case FEED:
                if (!gateChecked) {
                    return "Starting feed" + tags.note();
                }
                String full = cfg.feedUntilRelease && volley.full() ? " (" + volley.shots() + " counted: let go when empty)" : "";
                return (out.refusal == Refusal.NONE ? "Feeding" : "Waiting: " + out.refusal.words) + full + tags.note();
            case DONE:
                return "Done: " + volley.shots() + " shot(s)";
            default:
                return "Stopped: " + faultWords();
        }
    }

    /** The last fault with its detail, for the hub log and the route log. */
    public String faultText() {
        if (fault == Fault.SPINUP_TIMEOUT && lastRefusal != Refusal.NONE) {
            return fault + " (gate: " + lastRefusal + ")";
        }
        if (fault == Fault.NO_POSE && cfg.fused) {
            return fault + " (position unknown: let the camera see HIVE tags)";
        }
        if (fault == Fault.HIVE_NOT_VISIBLE) {
            return fault + tags.unseenText();
        }
        return String.valueOf(fault);
    }

    /** The last fault in plain words, for the Driver Hub. */
    private String faultWords() {
        if (fault == Fault.SPINUP_TIMEOUT && lastRefusal != Refusal.NONE) {
            return fault.words + " (" + lastRefusal.words + ")";
        }
        if (fault == Fault.HIVE_NOT_VISIBLE && tags.onlyOtherGoal()) {
            return "camera sees the OTHER goal";
        }
        return fault.words;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
