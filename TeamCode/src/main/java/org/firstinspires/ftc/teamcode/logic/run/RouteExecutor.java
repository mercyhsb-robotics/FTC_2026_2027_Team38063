package org.firstinspires.ftc.teamcode.logic.run;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.AutoPlanning.Run;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shooter;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.HiveFill;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Runs a checked {@link AutoRoute}: each loop it takes what the robot measured and says what to do. Each step has its own
 * {@link StepRunner}; this class holds what they share. Plain Java, so it runs on a PC too ({@code RouteExecutorSimTest}).
 * Safety: no camera, no shot after a tip; at most 4 POLLEN (G407); a failed step is skipped; all stops when AUTO ends.
 */
public final class RouteExecutor {
    /** Flywheel speed (ticks/s) while nothing is being shot. */
    static final double IDLE_TPS = Shooter.FLYWHEEL_IDLE_TPS;
    /** The camera counts as dead only after this long (s) with no usable frame. */
    private static final double CAMERA_DEAD_SEC = 0.5;

    /** What the runner is doing right now: for the screen and for the tests. */
    public enum Phase {
        START, TURNING, DRIVING, MOVING, WAITING, WAITING_FOR_TIP, CONFIRMING_TIP, SHOOTING,
        INTAKE_LINE_UP, INTAKE_SEAT, INTAKE_APPROACH, INTAKE_WIGGLE, INTAKING, INTAKE_RETREAT,
        FLOWER_LINE_UP, FLOWER_EXTEND, FLOWER_DRIVE_IN, FLOWER_COLLECT, FLOWER_BACK_OUT, FLOWER_SIDE_WIGGLE, PARKING, FINISHED, STOPPED
    }

    /** The settings that are live or that a test changes, read once when the run is made. */
    public static final class Config {
        /** Route time (s) at which everything stops. */
        public double clockStopSec = GameRules.AUTO_DURATION_SEC;
        /** Spare time (s) kept for PARK after a late volley or pick-up. */
        public double lateVolleyParkMarginSec = Run.LATE_VOLLEY_RUN_MARGIN_SEC;
        public boolean parkGuardOn = Run.PARK_GUARD_ON;
        /** The park guard leaves this much earlier (s). */
        public double parkGuardMarginSec = Run.PARK_GUARD_MARGIN_SEC;
        /** The park guard multiplies the planned times by this. */
        public double parkGuardTimeFactor = Run.PARK_GUARD_TIME_FACTOR;
        /** Route time (s) by which the route should be over. */
        public double timeBudgetSec = RouteAnalysis.timeBudgetSec();
        /** Extra time (s) before a move gives up. */
        public double moveTimeoutExtraSec = AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
        public double shootStepTimeoutSec = Run.SHOOT_STEP_TIMEOUT_SEC;
        /** The shovel numbers of a FLOWER collect, the same as in TeleOp. */
        public FlowerAssist.Config collect = FlowerAssist.Config.fromConstants();
        /** After backing clear of a FLOWER the shovel stays down this long (s). */
        public double shovelStowDelaySec = Shovel.AUTO_STOW_DELAY_SEC;
        /** Fraction (0-1) of the cruise speed for a pick-up's drive in and out. */
        public double intakeSpeedFraction = Auto.INTAKE_APPROACH_SPEED_FRACTION;
        /** GARDEN: slower than this (in/s) counts as stopped on the wall. */
        public double gardenWallStallSpeedInS = Auto.GARDEN_WALL_STALL_SPEED_IN_S;
        /** GARDEN: most time (s) to slide onto the side wall (0 = no slide), and the largest odometry reset there (in). */
        public double gardenSeatTimeoutSec = Auto.GARDEN_SEAT_TIMEOUT_SEC;
        public double gardenSeatMaxCorrectionIn = Auto.GARDEN_SEAT_MAX_CORRECTION_IN;
        /** Extra time (s) for the first ball of a volley after a collect; 0 = off. */
        public double afterFlowerFirstBallExtraSec = Shooter.AFTER_FLOWER_FIRST_BALL_EXTRA_SEC;
        /** Such a volley ends "empty" after this long (s) of feeding with no new ball. */
        public double afterCollectEmptyAfterShotSec = Shooter.AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC;
        /** True = the intake keeps running from a FLOWER collect through the volley after it. */
        public boolean intakeCarryToVolley = Shooter.AUTO_INTAKE_CARRY_TO_VOLLEY;
        /** Stop once this many of the last Run.ODOMETRY_FAULT_WINDOW_LOOPS loops had a bad Pinpoint read; 0 = off. */
        public int odometryFaultWindowMax = Run.ODOMETRY_FAULT_WINDOW_MAX;
        /** True = the flywheel spins up during the drive and wait before a volley. */
        public boolean preSpin = true;
        /** True = the odometry reset at a shooting stop uses Kinetic's pose filter, not the camera average. */
        public boolean kineticResets = Positioning.POSE_FILTER == Positioning.PoseFilter.KINETIC;

        /** The values in the config/ settings files. */
        public static Config fromConstants() {
            return new Config();
        }
    }

    /** Everything measured this loop. */
    public static final class Inputs {
        /** Seconds since AUTO started. */
        public double nowSec;
        /** The odometry pose (field frame, inches and radians). */
        public Pose2 pose;
        /** "" while the Pinpoint is READY; otherwise what is wrong, e.g. "Pinpoint FAULT_BAD_READ". */
        public String odometryFault = "";
        /** Inches per second. */
        public double speedInS;
        /** Radians per second. */
        public double omegaRadS;
        /** The Control Hub IMU yaw (rad, any zero; only its changes are used), NaN if there is none. */
        public double imuYawRad = Double.NaN;
        /** Measured flywheel speed, ticks per second. */
        public double flywheelTps;
        /** This loop's camera snapshot; the default means "no camera". */
        public VisionFrame frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 0.0);
    }

    /** Everything to command. The defaults are the safe ones. */
    public static final class Outputs {
        /** Non-null: tells the odometry the robot stands here (START, or a reset). */
        public Pose2 setPose;
        public DriveCommand drive;
        /** Ticks per second. */
        public double flywheelTps;
        /** True to push POLLEN into the flywheel. */
        public boolean feederOn;
        /** True to run the feeder very slowly while the shovel collects, so POLLEN do not stick on it (gate closed). */
        public boolean feederCreep;
        /** True to open the gate arm: in a volley, or standing still right before one ({@link BallGate}). */
        public boolean gateOpen;
        public boolean intakeOn;
        /** True to put the shovel out. */
        public boolean shovelOut;
        /** True while the out shovel is lifted a little (the jogs). */
        public boolean shovelLift;
        /** True once the route is over or stopped; the drive then only holds. */
        public boolean finished;
        public Status status;
    }

    /** Where the run is, for the Driver Station screen. */
    public static final class Status {
        /** The step being run, counted from 1. */
        public final int stepNumber;
        public final int stepCount;
        public final String stepText;
        /** What the robot is doing right now, in plain words. */
        public final String doing;
        public final Phase phase;
        /** POLLEN the robot holds, by the plan's count. */
        public final int pollenHeld;
        public final double timeLeftSec;
        public final boolean finished;
        /** Why the runner stopped everything, "" while it has not. */
        public final String stoppedBy;
        /** Everything that went wrong so far, oldest first. */
        public final List<String> problems;
        /** What the UP cell holds by our count, e.g. "AUDIENCE cell: 3 NECTAR + 2 POLLEN of ours = 7 of 8". */
        public final String hiveFill;

        private Status(RouteExecutor run) {
            int size = run.route.size();
            this.stepNumber = Math.min(run.index + 1, size);
            this.stepCount = size;
            this.stepText = run.route.step(Math.min(run.index, size - 1)).describe();
            this.doing = run.doing;
            this.phase = run.phase;
            this.pollenHeld = run.held;
            this.timeLeftSec = Math.max(0.0, run.cfg.clockStopSec - run.now);
            this.finished = run.finished;
            this.stoppedBy = run.stoppedBy;
            this.problems = Collections.unmodifiableList(new ArrayList<String>(run.failures));
            this.hiveFill = run.fill.toString();
        }

        /** One line for the screen. */
        public String line() {
            return String.format(Locale.ROOT, "step %d/%d  %s: %s  |  POLLEN %d  |  %.1f s left", stepNumber, stepCount, stepText, doing, pollenHeld, timeLeftSec);
        }
    }

    /** One thing that happened, for the match log. */
    public static final class Event {
        /** Route time (s). */
        public final double timeSec;
        /** Counted from 1. */
        public final int stepNumber;
        public final String text;
        /** True for a problem, false for a plain happening. */
        public final boolean failure;

        Event(double timeSec, int stepNumber, String text, boolean failure) {
            this.timeSec = timeSec;
            this.stepNumber = stepNumber;
            this.text = text;
            this.failure = failure;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%.2f s, step %d: %s%s", timeSec, stepNumber, failure ? "PROBLEM: " : "", text);
        }
    }

    // ---- what the step runners share ----

    final Config cfg;
    final AutoRoute route;
    final Alliance alliance;
    final FieldModel field;
    final ShotTable table = ShotTable.fromConstants();
    final ScoringPlanner planner;
    final HiveTracker tracker;
    private final ClusterAnalyzer analyzer;
    /** The plan the run started with. */
    final RouteAnalysis fullPlan;
    /** The plan followed now: the full one, its late plan after a late tip, or the give-up plan once no tip was seen. */
    RouteAnalysis plan;
    /** The plan after a tip wait gives up (null if the route has no steps for that), and whether it also takes the late branch. */
    final RouteAnalysis giveUpPlan;
    final boolean giveUpLate;

    /** This loop: the inputs, time (s), pose, camera frame and the tag clusters in it. */
    Inputs cur;
    double now;
    Pose2 pose;
    VisionFrame frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 0.0);
    List<ClusterView> views = Collections.emptyList();
    private double lastCameraOkSec = Double.NEGATIVE_INFINITY;

    private boolean started;
    private double startLoopSec;
    int index;
    StepRunner runner;
    double stepStartSec;
    /** Where the robot holds between moves. */
    Pose2 holdPose;
    private Pose2 stopPose;
    /** POLLEN in the robot, by count. */
    int held = GameRules.PRELOAD_POLLEN;
    boolean finished;
    String stoppedBy = "";
    Phase phase = Phase.START;
    String doing = "starting";
    String shooterLine = "";
    String cameraRangeNote = "";
    final List<Event> events = new ArrayList<Event>();
    final List<String> failures = new ArrayList<String>();

    /** True once no tip was seen: every volley that needs one is skipped. */
    boolean tipFailed;
    /** True on the LATE branch: the full-plan-only steps are skipped. */
    boolean lateBranch;
    /** The cell a tip wait just saw come up (null if none): the next volley needs no second confirmation. */
    Side waitConfirmedSide;
    /** True from a collect until the next volley ends. */
    boolean collectPollenAboard;
    /** True while the intake keeps running from a FLOWER collect to the volley after it. */
    boolean carryToVolley;
    boolean anyShotFired;
    /** What the UP cell holds by our count. */
    HiveFill fill;
    /** The count before a tip the camera has not confirmed yet (null if none). */
    private HiveFill fillBeforeGuess;
    private int trackerChanges;

    /** The gate arm, one for the whole run, so a gate opened in a tip wait stays open for the volley. */
    final BallGate gate = new BallGate();
    /** True if the running step looked after the gate this loop; else it closes. */
    boolean gateKept;

    final OdometryWatch odometry;
    final OdometryReset resets;
    final ParkGuardWatch guard;
    final ShovelWatch shovel;

    /** @param plan the route played through, in the frame of the alliance it runs for */
    public RouteExecutor(RouteAnalysis plan) {
        this(plan, Config.fromConstants());
    }

    public RouteExecutor(RouteAnalysis plan, Config cfg) {
        this.plan = plan;
        this.fullPlan = plan;
        this.cfg = cfg;
        this.route = plan.route();
        this.alliance = route.alliance();
        this.field = plan.field().model();
        this.analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        ScoringPlanner.Config shootCfg = ScoringPlanner.Config.fromConstants(table);
        shootCfg.area = plan.field().ownHalf(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);     // stay on our half (G402)
        this.planner = new ScoringPlanner(field, shootCfg);
        this.tracker = new HiveTracker(field, alliance, HiveTracker.Config.fromConstants());
        this.fill = HiveFill.start(tracker.upSide());
        this.trackerChanges = tracker.changeCount();
        this.giveUpPlan = route.hasGiveUpOnlySteps() ? plan.giveUpPlan() : null;
        this.giveUpLate = giveUpPlan != null && plan.lateBranchWait() != null;
        this.holdPose = route.startPose();
        this.stopPose = route.startPose();
        this.odometry = new OdometryWatch(this);
        this.resets = new OdometryReset(this);
        this.guard = new ParkGuardWatch(this);
        this.shovel = new ShovelWatch(this);
    }

    // ---- what the caller can ask ----

    public Alliance alliance() {
        return alliance;
    }

    /** The route being run (in the alliance's frame). */
    public AutoRoute route() {
        return route;
    }

    /** The robot's belief about which HIVE cell is up. */
    public HiveTracker tracker() {
        return tracker;
    }

    public int pollenHeld() {
        return held;
    }

    /** The step being run, 0-based (the route's size once the route is over). */
    public int stepIndex() {
        return index;
    }

    public Phase phase() {
        return phase;
    }

    public boolean finished() {
        return finished;
    }

    /** Why the runner stopped everything ("" if it did not). */
    public String stoppedBy() {
        return stoppedBy;
    }

    /** Everything that went wrong, oldest first. */
    public List<String> failures() {
        return Collections.unmodifiableList(failures);
    }

    /** Everything that happened, oldest first (problems included). */
    public List<Event> events() {
        return Collections.unmodifiableList(events);
    }

    /** What the UP cell holds by our count. */
    public HiveFill hiveFill() {
        return fill;
    }

    /** During a volley: flywheel speed, target and gate for the Driver Station; "" when no volley runs. */
    public String shooterLine() {
        return shooterLine;
    }

    /** The last "camera range differs from the odometry's" note; "" if none. */
    public String cameraRangeNote() {
        return cameraRangeNote;
    }

    /** Saves pose, alliance and HIVE belief for the TeleOp. Call when the route ends and when the OpMode stops. */
    public void saveForTeleOp(long nowNanos) {
        PoseStore.save(poseForTeleOp(), alliance, tracker.upSide(), tracker.confirmed(), fill.nectar(), fill.pollenOurs(), nowNanos);
    }

    /** The last odometry pose, or null if it cannot be trusted: a pose from a bad Pinpoint must never become a TeleOp start pose. */
    public Pose2 poseForTeleOp() {
        return odometry.failed || odometry.faultedNow() || !odometry.startPoseSeen ? null : pose;
    }

    /** Runs Kinetic's pose filter next to the odometry (call once, before the first update). */
    public void useShadow(KineticShadow s) {
        resets.use(s);
    }

    /** The PoseCmp lines (Kinetic filter vs odometry vs camera) since the last call, for the hub log. */
    public List<String> poseCompareLines() {
        return resets.drainLines();
    }

    /** Sends the Kinetic filter's pose to the laptop dashboard. */
    public void sendShadow() {
        if (resets.shadow != null) {
            resets.shadow.send();
        }
    }

    /** For tests: true while the park guard's straight move runs (it never goes under the HIVE). */
    boolean onShortcut() {
        return runner instanceof MoveRunner && ((MoveRunner) runner).shortcut;
    }

    /** For tests: the park guard fires now, whatever the clock says. */
    void forceParkGuard() {
        if (!guard.parkNow && started && index > 0 && index < route.size()) {
            guard.fire("forced by a test");
        }
    }

    // ---- the loop ----

    /** Runs one loop: call it exactly once per OpMode loop, from the first loop after PLAY. */
    public Outputs update(Inputs in) {
        Outputs out = new Outputs();
        out.drive = DriveCommand.hold(holdPose);
        out.flywheelTps = IDLE_TPS;
        cur = in;
        now = in.nowSec;
        if (!started) {
            return start(out);
        }
        if (in.pose == null) {
            odometry.failed = true;
            if (stoppedBy.isEmpty()) {
                stopEverything("there is no odometry pose");
            }
            return finish(out);
        }
        pose = in.pose;
        String fault = in.odometryFault == null ? "" : in.odometryFault;
        if (!stoppedBy.isEmpty()) {
            odometry.checkAfterStop(fault);
        } else {
            String why = odometry.check(fault, now - startLoopSec);
            if (why != null) {
                stopEverything(why);
                return finish(out);
            }
            if (!odometry.startPoseSeen) {
                out.drive = DriveCommand.stop(pose);          // no hold on an unconfirmed pose
                doing = "waiting for the odometry to show the start pose";
                return finish(out);
            }
        }
        look(in);
        if (!finished && now >= cfg.clockStopSec) {
            stopEverything(String.format(Locale.ROOT, "the AUTO clock reached %.1f s", cfg.clockStopSec));
        }
        if (!stoppedBy.isEmpty()) {
            return finish(out);
        }
        guard.check();
        gateKept = false;
        while (index < route.size()) {
            if (runner == null) {
                stepStartSec = now;
                runner = begin();
            }
            out.flywheelTps = IDLE_TPS;         // a step that ended leaves no speed behind
            gateKept = false;
            if (!runner.tick(out)) {
                break;
            }
            runner = null;
            index++;
        }
        resets.update(out);
        if (!gateKept) {
            gate.close();
        }
        out.gateOpen = gate.commandedOpen();
        if (index >= route.size()) {
            routeOver(out);
        }
        return finish(out);
    }

    /** START: only tells the odometry where the robot stands, with zero power: a hold would act on the Pinpoint's old reading. */
    private Outputs start(Outputs out) {
        started = true;
        startLoopSec = now;
        pose = route.startPose();
        out.setPose = pose;
        out.drive = DriveCommand.stop(pose);
        if (resets.shadow != null) {
            resets.shadow.start(pose, pose, pose, true, "auto start");
        }
        doing = "setting the odometry to the start pose";
        event("START: the odometry is set to the start pose " + pose);
        finish(out);
        index = 1;
        return out;
    }

    /** Takes in the camera frame: which cell is up, and our count of what is in it. */
    private void look(Inputs in) {
        frame = in.frame == null ? VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, now) : in.frame;
        if (frame.usable()) {
            lastCameraOkSec = now;
        }
        resets.updateShadow();
        views = analyzer.analyze(alliance, pose.heading, frame.tags);
        tracker.update(now, frame, views, HiveTracker.sideOf(pose, field));
        if (tracker.changeCount() != trackerChanges) {
            trackerChanges = tracker.changeCount();
            if (fillBeforeGuess != null && fillBeforeGuess.upSide() == tracker.upSide()) {
                fill = fillBeforeGuess;                // the tip was never confirmed and the old cell is back: a wrong guess
                fillBeforeGuess = null;
            } else {
                HiveFill before = HiveFill.of(fill.upSide(), fill.nectar(), fill.pollenOurs());
                fill.flipped(tracker.upSide());
                fillBeforeGuess = tracker.confirmed() ? null : before;
            }
        } else if (tracker.confirmed()) {
            fillBeforeGuess = null;
        }
    }

    private void routeOver(Outputs out) {
        gate.close();
        if (!finished) {
            finished = true;
            phase = Phase.FINISHED;
            doing = "the route is over: holding the last pose";
            event("the route is over after " + String.format(Locale.ROOT, "%.1f", now) + " s");
        }
        out.drive = DriveCommand.hold(holdPose);
        out.flywheelTps = IDLE_TPS;
        out.feederOn = false;
        out.gateOpen = false;
        out.intakeOn = false;
    }

    private void stopEverything(String why) {
        gate.close();
        stoppedBy = why;
        finished = true;
        phase = Phase.STOPPED;
        doing = "stopped: " + why;
        stopPose = pose != null ? pose : holdPose;
        runner = null;
        shooterLine = "";
        failures.add("stopped: " + why);
        events.add(new Event(now, Math.min(index, route.size()), "stopped everything: " + why, false));
    }

    /** The end of every loop: the shovel, the intake carry, the safe outputs of a stopped run, and the status. */
    private Outputs finish(Outputs out) {
        boolean stopped = !stoppedBy.isEmpty();
        out.finished = finished;
        shovel.update(out);
        if (carryToVolley && (held <= 0 || stopped || finished || !volleyAhead())) {
            carryToVolley = false;
            event("intake carry off: no volley is next");
        }
        out.intakeOn |= carryToVolley;          // the collected POLLEN are already counted, so G407 still holds
        out.feederCreep = out.shovelOut && out.intakeOn && !out.feederOn && !out.gateOpen && !stopped;
        out.shovelLift = out.shovelOut && shovel.lift && !stopped;
        shovel.lift = false;
        if (stopped) {
            // bad odometry: zero power, as a hold on a bad pose could drive away
            out.drive = odometry.failed ? DriveCommand.stop(stopPose) : DriveCommand.hold(stopPose);
            out.flywheelTps = IDLE_TPS;
            out.feederOn = false;
            gate.close();
            out.gateOpen = false;
            out.intakeOn = false;
        }
        out.status = new Status(this);
        return out;
    }

    /** Logs a happening of the running step. */
    void event(String text) {
        events.add(new Event(now, Math.min(index, route.size() - 1) + 1, text, false));
    }

    /** Logs a problem of the running step. */
    void fail(String text) {
        failures.add("step " + (index + 1) + ": " + text);
        events.add(new Event(now, index + 1, text, true));
    }

    // ---- the steps ----

    /** Makes the runner of the step at {@link #index}. */
    private StepRunner begin() {
        RouteAnalysis.StepInfo info = plan.step(index);
        Step step = route.step(index);
        if (skippedNow(index)) {
            String why = lateBranch && route.fullPlanOnly(index) ? "late branch: step skipped"
                    : tipFailed && route.skippedOnGiveUp(index) ? "no tip seen: step skipped"
                    : !tipFailed && route.giveUpOnly(index) ? "a tip was seen: no-tip step skipped"
                    : "park guard: step cut so the robot still parks";
            event(why + " (" + step.kind() + ")");
            return StepRunner.nothing(this);
        }
        switch (step.kind()) {
            case DRIVE: {
                StepRunner straight = guard.parkNow && !guard.keeps(index) ? guard.shortcut() : null;
                return straight != null ? straight : new DriveRunner(this, (Step.Drive) step);
            }
            case INTAKE:
                return isFlowerCollect(step) ? new FlowerCollectRunner(this, info) : new PickupRunner(this, (Step.Intake) step, info);
            case SHOOT:
                return new VolleyRunner(this, (Step.Shoot) step, info);
            case WAIT:
                return new WaitRunner(this, (Step.Wait) step);
            case WAIT_FOR_TIP:
                return new TipWaitRunner(this, info);
            case PARK:
                return new MoveRunner(this, ((Step.Park) step).pose(), false);
            default:
                throw new IllegalStateException("unexpected step " + step.kind() + " at step " + (index + 1));
        }
    }

    private static boolean isFlowerCollect(Step s) {
        return s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.FLOWER;
    }

    /**
     * True if step {@code i} is left out now: full-plan-only steps on the late branch, the steps marked for "no tip seen" (or not), and
     * what the park guard cuts. A cut DRIVE leg or tip wait is not skipped: {@link #begin} and the tip wait handle it.
     */
    boolean skippedNow(int i) {
        StepKind kind = route.step(i).kind();
        return (lateBranch && route.fullPlanOnly(i)) || (tipFailed ? route.skippedOnGiveUp(i) : route.giveUpOnly(i))
                || (guard.parkNow && kind != StepKind.DRIVE && kind != StepKind.WAIT_FOR_TIP && !guard.keeps(i));
    }

    /** True if the next step that does more than drive or wait is a volley (a FLOWER collect running now is passed over). */
    boolean volleyAhead() {
        for (int j = index; j < route.size(); j++) {
            Step s = route.step(j);
            if (skippedNow(j) || s instanceof Step.Drive || s instanceof Step.Wait || (j == index && isFlowerCollect(s))) {
                continue;
            }
            return s instanceof Step.Shoot;
        }
        return false;
    }

    /** No tip was seen: every volley that needs one is skipped from now on, and the run follows the give-up plan if the route has one. */
    void markTipFailed() {
        if (tipFailed) {
            return;
        }
        tipFailed = true;
        if (giveUpPlan != null) {
            plan = giveUpPlan;
            lateBranch |= giveUpLate;
            event("no tip seen: the robot follows the no-tip plan from here");
        }
    }

    /** True if the camera gave no usable frame for CAMERA_DEAD_SEC. */
    boolean cameraDead() {
        return !frame.usable() && now - lastCameraOkSec > CAMERA_DEAD_SEC;
    }

    /** True if this loop's speed and turn rate can be trusted. */
    boolean motionKnown() {
        return (cur.odometryFault == null || cur.odometryFault.isEmpty())
                && !Double.isNaN(cur.speedInS) && !Double.isNaN(cur.omegaRadS);
    }

    /** The pose now, as a new object with a normalized heading. */
    Pose2 here() {
        return new Pose2(pose.x, pose.y, pose.heading);
    }

    /** Speed limits of a move with the POLLEN held now (the same numbers the plan used). */
    LegMotion motion(DrivePath path, double speedFraction) {
        return plan.timing().motion(path, speedFraction, held > 0);
    }

    // ---- the flywheel and the gate before a volley ----

    /** Flywheel speed (ticks/s) while step {@code i} runs right before a volley, or NaN for idle. The feeder stays off. */
    double preSpinTps(int i) {
        int volley = plan.preSpinVolleyIndex(i);
        return volley < 0 || !cfg.preSpin ? Double.NaN : volleyTps(volley);
    }

    /** Flywheel speed (ticks/s) of the next volley after step {@code i}, or NaN if there is none or it will be skipped. */
    double nextVolleyTps(int i) {
        for (int j = i + 1; j < route.size(); j++) {
            if (route.step(j) instanceof Step.Shoot && !(tipFailed ? route.skippedOnGiveUp(j) : route.giveUpOnly(j))) {
                return volleyTps(j);
            }
        }
        return Double.NaN;
    }

    /** The shot-table speed (ticks/s) for the volley at step {@code v}, or NaN if that volley will be skipped. */
    private double volleyTps(int v) {
        RouteAnalysis.StepInfo info = plan.step(v);
        if (held <= 0 || info.shootPose == null || info.targetSide == null
                || (info.tipDependent ? tipFailed : tracker.upSide() != info.targetSide)) {
            return Double.NaN;
        }
        return table.velocityAt(RouteShotGeometry.standoff(info.shootPose, field.cell(alliance, info.targetSide)));
    }

    /** Sets the flywheel speed, unless it is NaN. */
    static void spin(Outputs out, double tps) {
        if (!Double.isNaN(tps)) {
            out.flywheelTps = tps;
        }
    }

    /**
     * The gate right before a volley: it may open early while the flywheel pre-spins ({@code tps} not NaN) and the robot stands still at
     * {@code at}. It stays closed if the camera will turn the robot first ({@code turnComes}) or the speeds cannot be trusted.
     */
    void gateWhileWaiting(Outputs out, double tps, Pose2 at, boolean turnComes) {
        if (Double.isNaN(tps) || turnComes || !motionKnown() || at == null) {
            gate.close();
        } else {
            // farther off than a settled ALIGN: the hold still pushes the robot, so it counts as moving
            boolean pushed = pose.distanceTo(at) > AutoShoot.ALIGN_POS_TOL_IN
                    || Math.toDegrees(Angles.distance(pose.heading, at.heading)) > AutoShoot.ALIGN_HEADING_TOL_DEG;
            gate.update(now, true, false, cur.speedInS, Math.toDegrees(Math.abs(cur.omegaRadS)), pushed);
        }
        gateKept = true;
        out.gateOpen = gate.commandedOpen();
    }
}
