package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.ShovelClearance;
import org.firstinspires.ftc.teamcode.logic.run.FlowerSeat;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * Hold a button next to a FLOWER and the robot collects its POLLEN: line up, shovel out, drive in, wait with the intake on, wiggle,
 * back out, wiggle side to side, stow. Come EMPTY (rule G407: at most 4 POLLEN).
 * Let go part way: the drive and intake stop, but the shovel STAYS OUT until the robot is clear, so it never swings inside the FLOWER.
 * No pose or no FLOWER near: the button is the shovel by hand. {@link Inputs} in, {@link Outputs} out, no hardware.
 */
public final class FlowerAssist {

    /** IDLE and DONE: the driver drives. HAND: refused or stopped, the button puts the shovel out by hand (intake on). */
    public enum State { IDLE, LINE_UP, EXTEND, DRIVE_IN, COLLECT, WIGGLE, BACK_OUT, DONE, HAND }

    /** Why it went to HAND. TIMEOUT = the line-up took too long, STUCK = the robot could not back out. */
    public enum Fault { NONE, NO_POSE, TOO_FAR, TIMEOUT, STUCK, DRIVER_OVERRIDE }

    /** Every number the assist uses. Units: in, deg, s, in/s, power 0-1. */
    public static final class Config {
        /** The nearest FLOWER's center must be this close to the robot's center (in). */
        public double maxRangeIn;
        /** Lined up = this close to the spot (in, deg) and this slow (in/s). */
        public double lineUpTolIn, lineUpDeg, arriveSpeedInS;
        /** Line-up time allowed = distance / timeoutSpeedInS + timeoutExtraSec (s). */
        public double timeoutSpeedInS, timeoutExtraSec;
        /** Stick (0 to 1) held beyond overrideStick for overrideSec (s) cancels the assist. */
        public double overrideStick, overrideSec;
        /** Robot center to its front edge (in); the FLOWER plate's outer edge from the wall (in). */
        public double frontExtentIn, plateEdgeFromWallIn;
        /** Gap front edge to plate where the shovel goes out; longest drive in; gap before the shovel may stow (in). */
        public double standoffIn, driveInMaxIn, clearIn;
        /** The power is cut this much short (in): the robot rolls on. */
        public double rollIn;
        /** Each wiggle backs up this far, then pushes in again (in; 0 = none). */
        public double wiggleIn;
        /** Once clear: strafe this far left, right, back to center (in; 0 = none). */
        public double sideWiggleIn;
        public int jogCount;
        public int wiggleCount;
        /** Time of the up or the down half of a shovel jog (s). */
        public double jogHalfSec;
        /** Wiggle and back-out power; strafe power per in off center; turn power per deg off square. */
        public double drivePower, centerKpPerIn, headingKpPerDeg;
        /** Least strafe power while off the centerline. */
        public double centerMinPower;
        /** Power of the first drive in. */
        public double driveInPower;
        /** Less than progressIn (in) in stallSec (s) = stopped by the back wall, or stuck. */
        public double progressIn, stallSec;
        /** As stallSec, for moves that start from a stop against the FLOWER (s). */
        public double wiggleStallSec;
        /** Shovel swing time; wait at the back wall; longest time the shovel stays out after a let-go (s). */
        public double extendSec, collectSec, stowTimeoutSec;
        /** Once clear, the out shovel keeps at least this gap from walls, the HIVE and other FLOWERS (in). */
        public double wallGuardMarginIn;

        public static Config fromConstants() {
            Config c = new Config();
            c.maxRangeIn = AutoAimSettings.FlowerAssist.MAX_RANGE_IN;
            c.lineUpTolIn = AutoPlanning.Run.FLOWER_LINEUP_TOL_IN;
            c.lineUpDeg = AutoPlanning.Run.TURN_DONE_DEG;
            c.arriveSpeedInS = AutoPlanning.Run.ARRIVE_SPEED_IN_S;
            c.timeoutSpeedInS = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
            c.timeoutExtraSec = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
            c.overrideStick = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK;
            c.overrideSec = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_SEC;
            c.frontExtentIn = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
            c.plateEdgeFromWallIn = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
            c.standoffIn = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
            c.driveInMaxIn = BioBuzzConstants.Shovel.driveInMaxIn();
            c.rollIn = BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN;
            c.clearIn = BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN;
            c.wiggleIn = BioBuzzConstants.Shovel.wiggleIn();
            c.sideWiggleIn = BioBuzzConstants.Shovel.sideWiggleIn();
            c.jogCount = BioBuzzConstants.Shovel.jogCount();
            c.wiggleCount = BioBuzzConstants.Shovel.wiggleCount();
            c.jogHalfSec = BioBuzzConstants.Shovel.jogHalfSec();
            c.drivePower = BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER;
            c.driveInPower = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER;
            c.centerKpPerIn = BioBuzzConstants.Shovel.COLLECT_CENTER_KP_PER_IN;
            c.headingKpPerDeg = BioBuzzConstants.Shovel.COLLECT_HEADING_KP_PER_DEG;
            c.centerMinPower = BioBuzzConstants.Shovel.COLLECT_CENTER_MIN_POWER;
            c.progressIn = BioBuzzConstants.Shovel.COLLECT_PROGRESS_IN;
            c.stallSec = BioBuzzConstants.Shovel.COLLECT_STALL_SEC;
            c.wiggleStallSec = BioBuzzConstants.Shovel.COLLECT_WIGGLE_STALL_SEC;
            c.extendSec = BioBuzzConstants.Shovel.extendSec();
            c.collectSec = BioBuzzConstants.Shovel.COLLECT_SEC;
            c.stowTimeoutSec = BioBuzzConstants.Shovel.STOW_TIMEOUT_SEC;
            c.wallGuardMarginIn = BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN;
            return c;
        }
    }

    /** Everything measured this loop; build a fresh one every loop. */
    public static final class Inputs {
        /** Logic clock (s). */
        public double nowSec;
        /** True while the FLOWER button is held. */
        public boolean held;
        /** Shoot, jam-clear, auto-shoot or park runs: the assist stops and needs a fresh press. */
        public boolean otherFeatureActive;
        /** Field pose (in, rad); null if there is none. */
        public Pose2 pose;
        /** Translation speed (in/s). */
        public double speedInS;
        public boolean poseTrusted;
        /** Size of the driver's translation stick push (0 to 1). */
        public double stickMagnitude;
    }

    /** Everything to command. Defaults are safe: manual drive, shovel stowed, intake off, no cue. */
    public static final class Outputs {
        /** FOLLOW and ROBOT: line up; HOLD: shovel going out; ROBOT: in, wait, out. */
        public AutoShootController.DriveMode driveMode = AutoShootController.DriveMode.MANUAL;
        /** FOLLOW: the points to drive through (the same list for the whole line-up). */
        public List<double[]> waypoints = Collections.emptyList();
        /** The pose the robot drives toward or holds. */
        public Pose2 holdPose;
        /** ROBOT: forward, strafe (+ = left) and turn (+ = counter-clockwise) power, each -1..1. */
        public double cmdForward, cmdStrafe, cmdTurn;
        public boolean shovelOut;
        /** True while the out shovel is lifted a little (the jogs at the back wall). */
        public boolean shovelLift;
        public boolean intakeOn;
        /** One-time rumble: DONE when stowed after a collect, FAULT when it refused or stopped. */
        public AutoShootController.Cue cue = AutoShootController.Cue.NONE;
        public State state = State.IDLE;
        public Fault fault = Fault.NONE;
        /** Gap (in) between the robot's front edge and the FLOWER's plate; NaN if unknown. */
        public double gapIn = Double.NaN;
        /** One short Driver Station line (at most 42 characters). */
        public String message = "";
        /** The full text for the match log. */
        public String detail = "";
        /** One-time match log line when the wall guard stowed the shovel early; else empty. */
        public String guardNote = "";

        /** The drive command for {@code PedroDrive.apply}. */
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

        private void power(double[] p, Pose2 toward) {
            driveMode = AutoShootController.DriveMode.ROBOT;
            cmdForward = p[0];
            cmdStrafe = p[1];
            cmdTurn = p[2];
            holdPose = toward;
        }
    }

    /** The slow seating on the spot starts once turned to it within this (deg). */
    private static final double SEAT_START_DEG = 10.0;
    /** A wiggle's push in counts as back at the wall within this (in). */
    private static final double WIGGLE_WALL_TOL_IN = 0.25;
    /** {@link #sideMove} when the side-to-side wiggle is over. */
    private static final int SIDE_OVER = 3;

    private final AllianceField field;
    private final Config cfg;
    private final ShovelWallGuard wallGuard;
    private final ButtonPress press = new ButtonPress();
    private final StickOverride override = new StickOverride();

    private State state = State.IDLE;
    private Fault fault = Fault.NONE;
    /** False until the button was seen released once, so a button held through INIT cannot start the assist. */
    private boolean releasedSeen = false;
    /** The button is held but a priority feature stopped the assist. */
    private boolean blocked;
    private double stateSince;
    private double timeoutSec;
    /** LINE_UP's last few inches with robot power, and since when (s); NaN = still following the road. */
    private FlowerSeat seat;
    private double seatSince = Double.NaN;
    /** When (s) the shovel started out early, while seating; NaN = not yet. */
    private double earlyOutSec = Double.NaN;
    /** The FLOWER of this collect (-1 = none), the spot in front of it and the road there. */
    private int flower = -1;
    private Pose2 start;
    private List<double[]> road = Collections.emptyList();
    /** Where the straight move under way started (in from the wall), and its stall check. */
    private double startDepthIn;
    private FlowerCollect.Stall stall;
    /** WIGGLE: true once it has backed up (now pushing in again). */
    private boolean wiggleBacked;
    private int wigglesLeft;
    /** Side-to-side wiggle: 0 left, 1 right, 2 center, 3 over; and since when (s; NaN = not begun). */
    private int sideMove;
    private double sideMoveSince = Double.NaN;
    /** The shovel may still be inside FLOWER watchFlower: it stays out until clear, or stowTimeoutSec after watchSince (NaN = no limit yet). */
    private boolean watch;
    private int watchFlower = -1;
    private double watchSince = Double.NaN;
    /** AUTO left the shovel in a FLOWER: no time limit. */
    private boolean watchFromAuto;
    /** A priority feature stopped HAND: the shovel stays out until the button is let go. */
    private boolean handOut;
    private AutoShootController.Cue pendingCue = AutoShootController.Cue.NONE;
    private String pendingGuardNote = "";

    public FlowerAssist(AllianceField field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
        this.wallGuard = new ShovelWallGuard(field);
    }

    public State state() {
        return state;
    }

    /** The reason for the last HAND, or NONE (cleared on release). */
    Fault fault() {
        return fault;
    }

    boolean blocked() {
        return blocked;
    }

    boolean sideWiggling() {
        return !Double.isNaN(sideMoveSince);
    }

    double maxRangeIn() {
        return cfg.maxRangeIn;
    }

    /** True while the assist drives the robot. */
    public boolean driving() {
        return collecting(state);
    }

    /** True for the states in which the assist drives the robot (the violet light). */
    public static boolean collecting(State s) {
        return s == State.LINE_UP || shovelOutState(s);
    }

    /** True in the states in which the shovel is out (it may be inside the FLOWER). */
    private static boolean shovelOutState(State s) {
        return s == State.EXTEND || s == State.DRIVE_IN || s == State.COLLECT || s == State.WIGGLE || s == State.BACK_OUT;
    }

    /** True while the shovel is kept out after a let-go because it may still be inside a FLOWER. */
    public boolean waitingToStow() {
        return watch;
    }

    /** True while the shovel put out by hand stays out because the button is still held. */
    public boolean handOutNow() {
        return handOut;
    }

    /** AUTO ended with the shovel out in FLOWER {@code flower}: keep it out until clear (-1 = not known: until {@link #clearOfFlower}). */
    public void holdShovelFromAuto(int flower) {
        watch = true;
        watchFlower = flower;
        watchSince = Double.NaN;
        watchFromAuto = true;
    }

    /** The OpMode measured the robot clear of the FLOWER: the shovel may stow. */
    public void clearOfFlower() {
        watch = false;
        watchSince = Double.NaN;
        watchFromAuto = false;
    }

    /** Auto-score or park put the shovel in: it must not swing back out by itself when they end. */
    public void forceStowed() {
        clearOfFlower();
        handOut = false;
    }

    /** Priority rule: the FLOWER assist yields to shooting, jam-clearing and parking. */
    public static boolean otherFeatureActive(boolean shootButtonHeld, boolean unjamHeld, boolean autoShootActive, boolean parkActive) {
        return shootButtonHeld || unjamHeld || autoShootActive || parkActive;
    }

    /** The FLOWER nearest the robot's center, or -1 if none is within {@code maxRangeIn}. */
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

    /** The spot where the shovel goes out: centered on the FLOWER, front toward it, {@code standoffIn} from the plate. */
    Pose2 collectStart(int flower) {
        return FlowerCollect.spot(field, flower, cfg.frontExtentIn, cfg.plateEdgeFromWallIn, cfg.standoffIn);
    }

    /** Gap (in) between the robot's front edge and the FLOWER's plate (negative = over the plate). */
    double gapIn(int flower, Pose2 robot) {
        return FlowerCollect.gapIn(field, flower, robot, cfg.frontExtentIn, cfg.plateEdgeFromWallIn);
    }

    /** The road to the spot. Closer to the wall than the spot: first straight out, so it never swings across the FLOWER. */
    List<double[]> roadTo(Pose2 robot, int flower, Pose2 spot) {
        List<double[]> pts = new ArrayList<double[]>();
        double depth = FlowerCollect.depthIn(field, flower, robot);
        double spotDepth = FlowerCollect.depthIn(field, flower, spot);
        if (depth < spotDepth - cfg.lineUpTolIn) {
            double out = spotDepth - depth;
            Point2 n = field.flowerInward(flower);
            pts.add(new double[]{robot.x + n.x * out, robot.y + n.y * out});
        }
        pts.add(new double[]{spot.x, spot.y});
        return pts;
    }

    /** Call once per loop, even when the button is not held (it must see the release). */
    public Outputs update(Inputs in) {
        boolean rising = press.pressed(in.held);
        wallGuard.observe(in.nowSec, in.poseTrusted ? in.pose : null);
        Outputs out = new Outputs();
        blocked = false;
        if (!in.held) {
            releasedSeen = true;
            handOut = false;
            stop(in.nowSec);
        } else if (in.otherFeatureActive) {
            releasedSeen = false;
            blocked = true;
            handOut = handOut || state == State.HAND;
            stop(in.nowSec);
        } else {
            if (state == State.IDLE && rising && releasedSeen) {
                releasedSeen = false;
                plan(in);
            }
            if (collecting(state)) {
                run(in, out);
            }
        }
        return finish(in, out);
    }

    /** One loop of the sequence. */
    private void run(Inputs in, Outputs out) {
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in.nowSec);
            return;
        }
        if (override.pushed(in.nowSec, in.stickMagnitude, cfg.overrideStick, cfg.overrideSec)) {
            fail(Fault.DRIVER_OVERRIDE, in.nowSec);
            return;
        }
        switch (state) {
            case LINE_UP:
                lineUp(in, out);
                break;
            case EXTEND:
                extend(in, out);
                break;
            case DRIVE_IN:
                driveIn(in, out);
                break;
            case COLLECT:
                collect(in, out);
                break;
            case WIGGLE:
                wiggle(in, out);
                break;
            default:
                backOut(in, out);
                break;
        }
    }

    /** Picks the FLOWER and starts the line-up (or puts the shovel out at once if already on the spot). */
    private void plan(Inputs in) {
        fault = Fault.NONE;
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in.nowSec);
            return;
        }
        int f = nearestFlower(in.pose);
        if (f < 0) {
            fail(Fault.TOO_FAR, in.nowSec);
            return;
        }
        flower = f;
        start = collectStart(f);
        if (onSpot(in)) {
            enter(State.EXTEND, in.nowSec);
            return;
        }
        road = roadTo(in.pose, f, start);
        timeoutSec = PathPlanner.length(in.pose.x, in.pose.y, road) / cfg.timeoutSpeedInS + cfg.timeoutExtraSec;
        enter(State.LINE_UP, in.nowSec);
    }

    /** True if the robot is within {@code in} (in) of the spot and turned to it within {@code deg} (deg). */
    private boolean near(Pose2 p, double in, double deg) {
        return p.distanceTo(start) <= in && Math.toDegrees(Angles.distance(p.heading, start.heading)) <= deg;
    }

    private boolean onSpot(Inputs in) {
        return near(in.pose, cfg.lineUpTolIn, cfg.lineUpDeg) && in.speedInS <= cfg.arriveSpeedInS;
    }

    /** LINE_UP: follow the road, then seat slowly with robot power (the road alone often stops 1-2 in off). */
    private void lineUp(Inputs in, Outputs out) {
        if (onSpot(in)) {
            startExtend(in, out);
            return;
        }
        if (in.nowSec - stateSince > timeoutSec) {
            fail(Fault.TIMEOUT, in.nowSec);
            return;
        }
        if (Double.isNaN(seatSince) && near(in.pose, AutoPlanning.Run.ARRIVE_LOOSE_IN, SEAT_START_DEG)) {
            seatSince = in.nowSec;
            seat = FlowerSeat.seat();
        }
        if (Double.isNaN(seatSince)) {
            out.driveMode = AutoShootController.DriveMode.FOLLOW;
            out.waypoints = road;
            out.holdPose = start;
            return;
        }
        double[] power = seat.power(in.nowSec, in.pose, start, BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN);
        if (Double.isNaN(earlyOutSec) && near(in.pose, FlowerCollect.earlyOutIn(cfg.standoffIn, cfg.frontExtentIn), cfg.lineUpDeg)) {
            earlyOutSec = in.nowSec;
        }
        boolean closeEnough = near(in.pose, cfg.lineUpTolIn, cfg.lineUpDeg)
                && in.nowSec - seatSince >= AutoPlanning.Run.FLOWER_SEAT_MAX_SEC;
        if (seat.seated() || closeEnough) {
            startExtend(in, out);
            return;
        }
        out.power(power, start);
    }

    private void startExtend(Inputs in, Outputs out) {
        enter(State.EXTEND, in.nowSec);
        extend(in, out);
    }

    /** EXTEND: hold the spot while the shovel swings out (a swing begun in the seating counts), then drive in. */
    private void extend(Inputs in, Outputs out) {
        double since = Double.isNaN(earlyOutSec) ? stateSince : Math.min(stateSince, earlyOutSec);
        if (in.nowSec - since >= cfg.extendSec) {
            startMove(State.DRIVE_IN, in);
            driveIn(in, out);
            return;
        }
        out.driveMode = AutoShootController.DriveMode.HOLD;
        out.holdPose = start;
    }

    /** DRIVE_IN: slowly straight in until the back wall stops it, or the planned end (deeper scrapes the FLOWER's back legs). */
    private void driveIn(Inputs in, Outputs out) {
        double depth = depth(in.pose);
        boolean limit = startDepthIn - depth >= cfg.driveInMaxIn - cfg.rollIn || depth <= plannedEndDepth() + cfg.rollIn;
        if (limit || stall.stalled(in.nowSec, depth, -1.0)) {
            enter(State.COLLECT, in.nowSec);
            collect(in, out);
            return;
        }
        straight(in.pose, cfg.driveInPower, out);
    }

    /** COLLECT: stand at the back wall while the POLLEN roll in, jogging the shovel at the start. */
    private void collect(Inputs in, Outputs out) {
        if (in.nowSec - stateSince < Math.max(cfg.collectSec, FlowerCollect.jogSec(cfg.jogCount, cfg.jogHalfSec))) {
            out.driveMode = AutoShootController.DriveMode.ROBOT;
            out.holdPose = in.pose;
        } else if (cfg.wiggleIn > 0.0) {
            wigglesLeft = Math.max(1, cfg.wiggleCount);
            nextWiggle(in, out);
        } else {
            startMove(State.BACK_OUT, in);
            backOut(in, out);
        }
    }

    private void nextWiggle(Inputs in, Outputs out) {
        wigglesLeft--;
        startMove(State.WIGGLE, in);
        wiggleBacked = false;
        wiggle(in, out);
    }

    /** WIGGLE: back up wiggleIn (in), then straight in again to the planned end or the back wall. */
    private void wiggle(Inputs in, Outputs out) {
        double depth = depth(in.pose);
        if (!wiggleBacked) {
            if (depth - startDepthIn < cfg.wiggleIn && !stall.stalled(in.nowSec, depth, 1.0)) {
                straight(in.pose, -cfg.drivePower, out);
                return;
            }
            wiggleBacked = true;
            startDepthIn = depth;
            stall = new FlowerCollect.Stall(cfg.progressIn, cfg.wiggleStallSec);
            stall.start(depth, in.nowSec);
        }
        if (depth > startDepthIn) {
            // still coasting out: measure the push in from the farthest point
            startDepthIn = depth;
            stall.start(depth, in.nowSec);
        }
        if (depth <= plannedEndDepth() + cfg.rollIn + WIGGLE_WALL_TOL_IN || stall.stalled(in.nowSec, depth, -1.0)) {
            if (wigglesLeft > 0) {
                nextWiggle(in, out);
            } else {
                startMove(State.BACK_OUT, in);
                backOut(in, out);
            }
            return;
        }
        straight(in.pose, cfg.drivePower, out);
    }

    /**
     * BACK_OUT: straight out until clear, the side-to-side wiggle with the shovel still out, then stow (DONE).
     * A wiggle once begun runs on, but the shovel stows only if the robot is still clear after it; else it backs out again.
     */
    private void backOut(Inputs in, Outputs out) {
        boolean clear = gapIn(flower, in.pose) >= cfg.clearIn;
        boolean sideBegun = sideMove > 0 || sideWiggling();
        if (cfg.sideWiggleIn > 0.0 && sideMove < SIDE_OVER && (sideBegun || clear)) {
            ShovelClearance.Gap tooClose = clear ? wallGuard.check(in.pose, flower, cfg.extendSec, cfg.wallGuardMarginIn) : null;
            if (tooClose != null) {
                sideMove = SIDE_OVER;
                pendingGuardNote = ShovelWallGuard.logLine(tooClose);
            } else if (sideWiggle(in, out)) {
                return;
            }
        }
        if (clear) {
            enter(State.DONE, in.nowSec);
            pendingCue = AutoShootController.Cue.DONE;
            return;
        }
        double depth = depth(in.pose);
        if (depth < startDepthIn) {
            // still rolling in after the wiggle's push: measure the back out from the deepest point
            startDepthIn = depth;
            stall.start(depth, in.nowSec);
        }
        if (stall.stalled(in.nowSec, depth, 1.0)) {
            fail(Fault.STUCK, in.nowSec);
            return;
        }
        straight(in.pose, -cfg.drivePower, out);
    }

    /** One loop of the side-to-side wiggle; false once it is over (the back-out's stuck check then starts fresh). */
    private boolean sideWiggle(Inputs in, Outputs out) {
        if (Double.isNaN(sideMoveSince)) {
            sideMoveSince = in.nowSec;
        }
        if (Math.abs(FlowerCollect.leftOfLineIn(field, flower, in.pose, sideTarget())) <= FlowerCollect.SIDE_DONE_IN
                || in.nowSec - sideMoveSince >= FlowerCollect.SIDE_MOVE_TIMEOUT_SEC) {
            sideMove++;
            sideMoveSince = in.nowSec;
        }
        if (sideMove < SIDE_OVER) {
            out.power(FlowerCollect.sidePower(field, flower, in.pose, sideTarget(), cfg.drivePower, cfg.headingKpPerDeg), in.pose);
            return true;
        }
        startDepthIn = depth(in.pose);
        stall.start(startDepthIn, in.nowSec);
        return false;
    }

    /** The line of the side move under way: in to the robot's right of the FLOWER's centerline. */
    private double sideTarget() {
        return sideMove == 0 ? -cfg.sideWiggleIn : sideMove == 1 ? cfg.sideWiggleIn : 0.0;
    }

    /** Starts a straight move (in or out): progress is measured from here. */
    private void startMove(State next, Inputs in) {
        enter(next, in.nowSec);
        sideMove = 0;
        sideMoveSince = Double.NaN;
        startDepthIn = depth(in.pose);
        stall = new FlowerCollect.Stall(cfg.progressIn, next == State.DRIVE_IN ? cfg.stallSec : cfg.wiggleStallSec);
        stall.start(startDepthIn, in.nowSec);
    }

    /** Depth (in) where the first drive in ends at the latest. */
    private double plannedEndDepth() {
        return FlowerCollect.plannedEndDepthIn(cfg.frontExtentIn, cfg.plateEdgeFromWallIn, cfg.standoffIn, cfg.driveInMaxIn);
    }

    /** Robot center out from the FLOWER's wall (in). */
    private double depth(Pose2 p) {
        return FlowerCollect.depthIn(field, flower, p);
    }

    /** Straight in (+) or out (-), kept centered on the FLOWER and square to it. */
    private void straight(Pose2 p, double forward, Outputs out) {
        out.power(FlowerCollect.straightPower(field, flower, p, forward, cfg.centerKpPerIn, cfg.headingKpPerDeg, 0.0, cfg.centerMinPower),
                FlowerCollect.onLine(field, flower, p));
    }

    /** Leaving the sequence with the shovel out: keep it out until clear ({@code timed} = the time limit starts now). */
    private void startWatch(double now, boolean timed) {
        if (shovelOutState(state)) {
            watch = true;
            watchFlower = flower;
            watchSince = timed ? now : Double.NaN;
            watchFromAuto = false;
        } else if (watch && timed && Double.isNaN(watchSince) && !watchFromAuto) {
            watchSince = now;
        }
    }

    /** Back to IDLE with no cue and no fault; the shovel may stay out (watch). */
    private void stop(double now) {
        startWatch(now, true);
        if (state != State.IDLE) {
            enter(State.IDLE, now);
            pendingCue = AutoShootController.Cue.NONE;
            fault = Fault.NONE;
            flower = -1;
        }
    }

    private void enter(State next, double now) {
        state = next;
        stateSince = now;
        override.clear();
        seatSince = Double.NaN;
        if (next != State.EXTEND) {
            earlyOutSec = Double.NaN;     // only EXTEND carries on the swing that started in the seating
        }
    }

    /** Gives up: HAND until the button is let go. */
    private void fail(Fault why, double now) {
        startWatch(now, false);
        fault = why;
        enter(State.HAND, now);
        pendingCue = AutoShootController.Cue.FAULT;
    }

    /** Fills in the shovel, intake and words; ends a watch once the robot is clear or its time is up. */
    private Outputs finish(Inputs in, Outputs out) {
        boolean clear = watch && watchFlower >= 0 && in.poseTrusted && in.pose != null && gapIn(watchFlower, in.pose) >= cfg.clearIn;
        boolean timeUp = !Double.isNaN(watchSince) && in.nowSec - watchSince >= cfg.stowTimeoutSec;
        if (clear || timeUp) {
            clearOfFlower();
        }
        boolean hand = state == State.HAND;
        out.shovelOut = shovelOutState(state) || (state == State.LINE_UP && !Double.isNaN(earlyOutSec)) || hand || watch || handOut;
        out.shovelLift = state == State.COLLECT && FlowerCollect.jogLifted(in.nowSec - stateSince, cfg.jogCount, cfg.jogHalfSec);
        out.intakeOn = (shovelOutState(state) && state != State.EXTEND) || hand || (handOut && !in.otherFeatureActive);
        out.state = state;
        out.fault = fault;
        out.cue = pendingCue;
        pendingCue = AutoShootController.Cue.NONE;
        out.guardNote = pendingGuardNote;
        pendingGuardNote = "";
        int gapFlower = flower >= 0 ? flower : watch ? watchFlower : -1;
        out.gapIn = gapFlower >= 0 && in.pose != null ? gapIn(gapFlower, in.pose) : Double.NaN;
        out.message = FlowerAssistText.shortLine(this);
        out.detail = FlowerAssistText.detail(this);
        return out;
    }
}
