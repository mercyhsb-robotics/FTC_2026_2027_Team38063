package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;

/**
 * Hold a button: the robot drives itself into its own LOADING ZONE (PARK, 5 points at the end of TeleOp) and holds. Release to drive again.
 * State machine: {@link Inputs} in, {@link Outputs} out, no hardware. No trusted pose or no safe road: it refuses, you keep the sticks.
 */
public final class ParkAssist {

    /**
     * IDLE (driver has manual control), PLAN (choose spot and road; moves on in the same loop), DRIVING (follow the road),
     * PARKED (hold the spot; screen says "release the button"), FAULT (refused or gave up; manual driving until release).
     */
    public enum State { IDLE, PLAN, DRIVING, PARKED, FAULT }

    /**
     * Why the assist stopped: NO_POSE (no trusted pose), NO_SAFE_ROUTE (no spot with a road clear of walls, HIVE and FLOWERS),
     * TIMEOUT (too slow), STALLED (barely moved, still far from the spot), DRIVER_OVERRIDE (translation stick pushed hard).
     */
    public enum Fault { NONE, NO_POSE, NO_SAFE_ROUTE, TIMEOUT, STALLED, DRIVER_OVERRIDE }

    /** Every number the assist uses (defaults from {@link AutoAimSettings} and {@link AutoPlanning}). Units: in, deg, s, in/s. */
    public static final class Config {
        /** Minimum overlap with the zone at a park spot (in); only spots with at least this are used. */
        public double minOverlapIn;
        /** "Parked" is shown only if the robot's real outline overlaps the zone by at least this (in; the validator's safe minimum). */
        public double safeOverlapIn;
        /** Spacing of the park spots (in) and the heading step (deg) besides the current heading. */
        public double gridStepIn, headingStepDeg;
        /** Most park spots whose whole road is wall-checked before giving up. */
        public int maxRouteChecks;
        /** Arrived = within arriveIn (in), arriveDeg (deg) and arriveSpeedInS (in/s) of the spot. */
        public double arriveIn, arriveDeg, arriveSpeedInS;
        /** Cost of turning (in of driving per deg), so "nearest" is about travel time. */
        public double rotationCostPerDeg;
        /**
         * Time allowed = distance / timeoutSpeedInS + timeoutExtraSec (s). Stall = slower than stallSpeedInS (in/s) for stallSec (s)
         * after stallGraceSec (s), while farther than stallMinDistIn (in).
         */
        public double timeoutSpeedInS, timeoutExtraSec, stallSpeedInS, stallSec, stallGraceSec, stallMinDistIn;
        /** Pushed more than reapproachIn (in) or reapproachHeadingDeg (deg) off the spot: plan again. */
        public double reapproachIn, reapproachHeadingDeg;
        /** Stick (0 to 1) held beyond overrideStick for overrideSec (s) cancels the assist. */
        public double overrideStick, overrideSec;
        /** A road leg shorter than this (in) is not driven (see {@link HeadingProfile}). */
        public double minLegIn;

        public static Config fromConstants() {
            Config c = new Config();
            c.minOverlapIn = AutoAimSettings.Park.MIN_OVERLAP_IN;
            c.safeOverlapIn = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN;
            c.gridStepIn = AutoAimSettings.Park.GRID_STEP_IN;
            c.headingStepDeg = AutoAimSettings.Park.HEADING_STEP_DEG;
            c.maxRouteChecks = AutoAimSettings.Park.MAX_ROUTE_CHECKS;
            c.arriveIn = AutoAimSettings.Park.ARRIVE_IN;
            c.arriveDeg = AutoAimSettings.Park.ARRIVE_DEG;
            c.arriveSpeedInS = AutoAimSettings.Park.ARRIVE_SPEED_IN_S;
            c.rotationCostPerDeg = AutoAimSettings.AutoShoot.PLAN_ROTATION_COST_IN_PER_DEG;
            c.timeoutSpeedInS = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
            c.timeoutExtraSec = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
            c.stallSpeedInS = AutoAimSettings.AutoShoot.APPROACH_STALL_SPEED_IN_S;
            c.stallSec = AutoAimSettings.AutoShoot.APPROACH_STALL_SEC;
            c.stallGraceSec = AutoAimSettings.AutoShoot.APPROACH_STALL_GRACE_SEC;
            c.stallMinDistIn = AutoAimSettings.AutoShoot.APPROACH_STALL_MIN_DIST_IN;
            c.reapproachIn = AutoAimSettings.AutoShoot.REAPPROACH_IN;
            c.reapproachHeadingDeg = AutoAimSettings.AutoShoot.REAPPROACH_HEADING_DEG;
            c.overrideStick = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK;
            c.overrideSec = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_SEC;
            c.minLegIn = AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN;
            return c;
        }
    }

    /** Everything measured this loop; build a fresh one every loop. Units: s, in, in/s. */
    public static final class Inputs {
        /** Logic clock (s); only differences between loops matter. */
        public double nowSec;
        /** True while the park button is held. */
        public boolean parkHeld;
        /** True while something with priority runs (shoot, jam-clear or auto-shoot); the assist stops and needs a fresh press. */
        public boolean otherFeatureActive;
        /** Odometry pose (field frame); null if there is no odometry. */
        public Pose2 pose;
        /** Translation speed (in/s). */
        public double speedInS;
        /** False = the pose cannot be trusted, so the assist refuses (NO_POSE). */
        public boolean poseTrusted;
        /** Magnitude (0 to 1) of the driver's translation stick. */
        public double stickMagnitude;
    }

    /** Everything to command. Defaults are safe: manual drive, no cue. */
    public static final class Outputs {
        /** Who drives this loop (same {@link AutoShootController.DriveMode} as hold-to-shoot). */
        public AutoShootController.DriveMode driveMode = AutoShootController.DriveMode.MANUAL;
        /** FOLLOW: the points to drive through; the last is the park spot. Same list instance for the whole drive. */
        public List<double[]> waypoints = Collections.emptyList();
        /** FOLLOW: keep the start heading for this many inches before turning (the road was checked with this turn). */
        public double turnHoldIn;
        /** FOLLOW: be done turning this many inches before the road ends. */
        public double turnSettleIn;
        /** FOLLOW: the destination. HOLD: the pose to hold. */
        public Pose2 holdPose;
        /** One-time driver notification: DONE when parked, FAULT when it refused or gave up. */
        public AutoShootController.Cue cue = AutoShootController.Cue.NONE;
        public State state = State.IDLE;
        public Fault fault = Fault.NONE;
        /** How deep the robot's outline overlaps the zone now (in; NaN while idle or without a pose). */
        public double overlapIn = Double.NaN;
        /** One short Driver Station line (at most 42 characters). */
        public String message = "";
        /** The same in full, with what to do (the match log). */
        public String detail = "";

        /** The drive command for {@code PedroDrive.apply}. The waypoint list stays the same instance while the road is the same. */
        public AutoShootController.Outputs toDriveCommand() {
            AutoShootController.Outputs drive = new AutoShootController.Outputs();
            drive.driveMode = driveMode;
            drive.waypoints = waypoints;
            drive.turnHoldIn = turnHoldIn;
            drive.turnSettleIn = turnSettleIn;
            drive.holdPose = holdPose;
            return drive;
        }
    }

    /** The answer of {@link #choose}: where to stop and the road there. */
    public static final class Plan {
        /** The park spot: robot center of rotation and heading (field frame). */
        public final Pose2 pose;
        /** Points to drive through (empty if already at the spot: it just holds). */
        public final List<double[]> waypoints;
        /** The turn window the road was checked with (in; see {@link HeadingProfile}). */
        public final double turnHoldIn, turnSettleIn;
        /** Road length (in). */
        public final double travelIn;
        /** What the choice minimized: road length plus turn cost, in inches of driving. */
        public final double cost;
        /** How deep the robot overlaps the zone at the spot (in). */
        public final double overlapIn;

        Plan(Pose2 pose, List<double[]> waypoints, double turnHoldIn, double turnSettleIn, double travelIn, double cost, double overlapIn) {
            this.pose = pose;
            this.waypoints = waypoints;
            this.turnHoldIn = turnHoldIn;
            this.turnSettleIn = turnSettleIn;
            this.travelIn = travelIn;
            this.cost = cost;
            this.overlapIn = overlapIn;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "park at %s, travel %.1f in, overlap %.1f in", pose, travelIn, overlapIn);
        }
    }

    /** A park spot that fits, with the least its trip can cost (a straight line plus the turn). */
    private static final class Candidate {
        final Pose2 pose;
        final double lowerBound;

        Candidate(Pose2 pose, double lowerBound) {
            this.pose = pose;
            this.lowerBound = lowerBound;
        }
    }

    private final Alliance alliance;
    private final FieldModel field;
    private final ScoringPlanner planner;
    private final Config cfg;
    private final RobotShape shape;
    // Own LOADING ZONE in the field frame, and the RED one it is the half turn of (all searching is done in the RED frame).
    private final Rect zone;
    private final Rect redZone;

    private State state = State.IDLE;
    private Fault fault = Fault.NONE;
    private final ButtonPress parkPress = new ButtonPress();
    /** False until the button was seen released once, so holding it through INIT or a priority feature cannot start a park. */
    private boolean releasedSeen = false;
    /** True while the button is held but a priority feature has stopped the assist (shown on screen). */
    private boolean blocked;
    private double stateSince;
    private Plan plan;
    private double driveTimeoutSec;
    private double stallSince = Double.NaN;
    private double overrideSince = Double.NaN;
    private AutoShootController.Cue pendingCue = AutoShootController.Cue.NONE;

    /** {@code planner} gives wall-checked roads and says if a pose fits; {@code cfg} is normally {@link Config#fromConstants()}. */
    public ParkAssist(Alliance alliance, FieldModel field, ScoringPlanner planner, Config cfg) {
        this.alliance = alliance;
        this.field = field;
        this.planner = planner;
        this.cfg = cfg;
        this.shape = planner.config().robot;
        this.redZone = new Rect(FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        this.zone = alliance == Alliance.RED ? redZone : redZone.rotated180(field.center(), field.center());
    }

    public State state() {
        return state;
    }

    /** The reason for the last FAULT, or NONE (cleared on release). */
    public Fault fault() {
        return fault;
    }

    /** The plan of this press (null before the first PLAN and after a release). */
    public Plan plan() {
        return plan;
    }

    /** The own LOADING ZONE as a box in the field frame (in). */
    public Rect zone() {
        return zone;
    }

    /**
     * The field pose moved under the road being driven (a camera correction): choose the spot and road again from where the robot is,
     * on the next {@link #update}. Only DRIVING is affected. BioBuzzRobot calls it.
     */
    public void replan() {
        if (state == State.DRIVING) {
            enter(State.PLAN, stateSince);
        }
    }

    /** Priority rule: park yields to the shoot button, a jam-clear button or a running auto-shoot. */
    public static boolean otherFeatureActive(boolean shootButtonHeld, boolean unjamHeld, boolean autoShootActive) {
        return shootButtonHeld || unjamHeld || autoShootActive;
    }

    /** Depth (in) of the outline at {@code pose} inside the own LOADING ZONE: the smaller side of the part inside (0 if none). */
    public double overlapIn(Pose2 pose) {
        Rect clipped = Footprint.of(pose, shape).clippedBounds(zone);
        return clipped == null ? 0.0 : Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
    }

    /**
     * Picks the park spot and the road to it from where the robot is now: the cheapest spot, tried nearest first, whose whole road
     * passes the wall check. Null if there is none (no safe park from here).
     */
    public Plan choose(Pose2 robot) {
        List<Candidate> spots = candidates(robot);
        Plan best = null;
        int checks = 0;
        for (Candidate c : spots) {
            if (best != null && c.lowerBound >= best.cost - 1e-9) {
                break;                   // a straight line is the least a road costs: no spot left can win
            }
            if (checks >= cfg.maxRouteChecks) {
                break;
            }
            checks++;
            ScoringPlanner.Route road = planner.routeTo(robot, c.pose);
            if (road == null) {
                continue;
            }
            double turnDeg = Math.toDegrees(Angles.distance(robot.heading, c.pose.heading));
            double cost = road.travelIn + cfg.rotationCostPerDeg * turnDeg;
            if (best == null || cost < best.cost - 1e-9) {
                // Shorter than the drive's shortest leg: already there, just hold.
                boolean noRoad = road.travelIn < cfg.minLegIn;
                best = new Plan(c.pose, noRoad ? Collections.<double[]>emptyList() : road.waypoints,
                        noRoad ? 0.0 : road.turnHoldIn, noRoad ? 0.0 : road.turnSettleIn, road.travelIn, cost, overlapIn(c.pose));
            }
        }
        return best;
    }

    /**
     * Every park spot that fits ({@link ScoringPlanner#standingPoseFree}, enough zone overlap), nearest first. Spots lie on a RED-frame
     * grid, at the current heading and every {@code headingStepDeg} degrees; the robot's own pose counts too.
     */
    private List<Candidate> candidates(Pose2 robot) {
        Pose2 own = alliance.toRed(robot, field.size());
        double reach = shape.reachIn();
        double minX = Math.max(0.0, redZone.minX - reach);
        double maxX = Math.min(field.size(), redZone.maxX + reach);
        double minY = Math.max(0.0, redZone.minY - reach);
        double maxY = Math.min(field.size(), redZone.maxY + reach);

        List<Double> headings = new ArrayList<Double>();
        headings.add(own.heading);
        double step = Math.toRadians(cfg.headingStepDeg);
        int count = (int) Math.round(Angles.TWO_PI / step);
        for (int k = 0; k < count; k++) {
            double h = Angles.normalize(k * step);
            if (Angles.distance(h, own.heading) > 1e-6) {
                headings.add(h);
            }
        }

        List<Candidate> out = new ArrayList<Candidate>();
        addIfFits(out, robot, own);
        // The grid lies on whole multiples of its step, so spots are round numbers.
        for (int i = (int) Math.ceil(minX / cfg.gridStepIn); i * cfg.gridStepIn <= maxX + 1e-9; i++) {
            for (int j = (int) Math.ceil(minY / cfg.gridStepIn); j * cfg.gridStepIn <= maxY + 1e-9; j++) {
                for (double h : headings) {
                    addIfFits(out, robot, new Pose2(i * cfg.gridStepIn, j * cfg.gridStepIn, h));
                }
            }
        }
        // Stable sort: equal bounds keep their order, so the answer is the same every time.
        Collections.sort(out, new Comparator<Candidate>() {
            @Override
            public int compare(Candidate a, Candidate b) {
                return Double.compare(a.lowerBound, b.lowerBound);
            }
        });
        return out;
    }

    /** Adds the spot (RED frame) if the robot fits there and reaches deep enough into the zone. */
    private void addIfFits(List<Candidate> out, Pose2 robot, Pose2 redSpot) {
        Pose2 spot = alliance.fromRed(redSpot, field.size());
        if (!planner.standingPoseFree(spot) || overlapIn(spot) < cfg.minOverlapIn - 1e-9) {
            return;
        }
        double turnDeg = Math.toDegrees(Angles.distance(robot.heading, spot.heading));
        out.add(new Candidate(spot, robot.distanceTo(spot) + cfg.rotationCostPerDeg * turnDeg));
    }

    /** Runs one loop and returns what to command. Call once per loop, even when the button is not held (it must see the release). */
    public Outputs update(Inputs in) {
        boolean rising = parkPress.pressed(in.parkHeld);
        Outputs out = new Outputs();
        blocked = false;

        // Button released: hand back control now and forget this press.
        if (!in.parkHeld) {
            releasedSeen = true;
            stop(in.nowSec);
            return finish(out, in);
        }

        // Shoot or jam-clear has priority: stop and wait for a fresh press.
        if (in.otherFeatureActive) {
            releasedSeen = false;
            blocked = true;
            stop(in.nowSec);
            return finish(out, in);
        }

        // Button held while idle: start only on a fresh press after a release.
        if (state == State.IDLE) {
            if (rising && releasedSeen) {
                releasedSeen = false;
                resetPress();
                enter(State.PLAN, in.nowSec);
            } else {
                return finish(out, in);
            }
        }

        if (state != State.FAULT) {
            // Without a trusted pose the drive would be blind.
            if (!in.poseTrusted || in.pose == null) {
                fail(Fault.NO_POSE, in, out);
                return finish(out, in);
            }
            // Driver override: translation stick pushed hard for a moment = "I want to drive".
            if (in.stickMagnitude > cfg.overrideStick) {
                if (Double.isNaN(overrideSince)) {
                    overrideSince = in.nowSec;
                }
                if (in.nowSec - overrideSince >= cfg.overrideSec) {
                    fail(Fault.DRIVER_OVERRIDE, in, out);
                    return finish(out, in);
                }
            } else {
                overrideSince = Double.NaN;
            }
        }

        switch (state) {
            case PLAN:
                plan(in, out);
                break;
            case DRIVING:
                drive(in, out);
                break;
            case PARKED:
                parked(in, out);
                break;
            case FAULT:
            default:
                break;
        }
        return finish(out, in);
    }

    /** Back to IDLE (if not already) with no cue and no fault, and forget this press. */
    private void stop(double now) {
        if (state != State.IDLE) {
            enter(State.IDLE, now);
            pendingCue = AutoShootController.Cue.NONE;
            fault = Fault.NONE;
            resetPress();
        }
    }

    /** Forgets the plan and the stall and override timers. */
    private void resetPress() {
        plan = null;
        stallSince = Double.NaN;
        overrideSince = Double.NaN;
    }

    private void enter(State next, double now) {
        state = next;
        stateSince = now;
        stallSince = Double.NaN;
        if (next == State.PARKED) {
            pendingCue = AutoShootController.Cue.DONE;
        }
    }

    /** PLAN: choose the spot and road; drive there, or just hold if already parked. */
    private void plan(Inputs in, Outputs out) {
        Plan chosen = choose(in.pose);
        if (chosen == null) {
            fail(Fault.NO_SAFE_ROUTE, in, out);
            return;
        }
        plan = chosen;
        driveTimeoutSec = chosen.travelIn / cfg.timeoutSpeedInS + cfg.timeoutExtraSec;
        enter(State.DRIVING, in.nowSec);
        drive(in, out);
    }

    /** DRIVING: follow the road; watch for arrival, time-out or stall. */
    private void drive(Inputs in, Outputs out) {
        out.holdPose = plan.pose;
        if (plan.waypoints.isEmpty()) {
            out.driveMode = AutoShootController.DriveMode.HOLD;
        } else {
            out.driveMode = AutoShootController.DriveMode.FOLLOW;
            out.waypoints = plan.waypoints;
            out.turnHoldIn = plan.turnHoldIn;
            out.turnSettleIn = plan.turnSettleIn;
        }
        // Arrived is judged on the MEASURED pose, never on a path-finished flag.
        if (arrived(in)) {
            enter(State.PARKED, in.nowSec);
            out.driveMode = AutoShootController.DriveMode.HOLD;
            out.waypoints = Collections.emptyList();
            return;
        }
        double elapsed = in.nowSec - stateSince;
        if (elapsed > driveTimeoutSec) {
            fail(Fault.TIMEOUT, in, out);
            return;
        }
        // Stall: past the start-up grace period, barely moving while still far from the spot for long enough = blocked.
        if (elapsed > cfg.stallGraceSec && in.speedInS < cfg.stallSpeedInS && in.pose.distanceTo(plan.pose) > cfg.stallMinDistIn) {
            if (Double.isNaN(stallSince)) {
                stallSince = in.nowSec;
            }
            if (in.nowSec - stallSince >= cfg.stallSec) {
                fail(Fault.STALLED, in, out);
            }
        } else {
            stallSince = Double.NaN;
        }
    }

    /** True if at the spot (within the arrive limits) AND the real outline overlaps the zone by the safe minimum. */
    private boolean arrived(Inputs in) {
        return in.pose.distanceTo(plan.pose) <= cfg.arriveIn
                && Math.toDegrees(Angles.distance(in.pose.heading, plan.pose.heading)) <= cfg.arriveDeg
                && in.speedInS <= cfg.arriveSpeedInS
                && overlapIn(in.pose) >= cfg.safeOverlapIn;
    }

    /** PARKED: hold the spot; if the robot is shoved far away (or no longer reaches the zone), plan again. */
    private void parked(Inputs in, Outputs out) {
        out.driveMode = AutoShootController.DriveMode.HOLD;
        out.holdPose = plan.pose;
        double posErr = in.pose.distanceTo(plan.pose);
        double headErr = Math.toDegrees(Angles.distance(in.pose.heading, plan.pose.heading));
        if (posErr > cfg.reapproachIn || headErr > cfg.reapproachHeadingDeg || overlapIn(in.pose) < cfg.safeOverlapIn) {
            enter(State.PLAN, in.nowSec);
            pendingCue = AutoShootController.Cue.NONE;
            plan(in, out);
        }
    }

    /** Gives up: records why, enters FAULT and hands back manual drive until the button is released. */
    private void fail(Fault why, Inputs in, Outputs out) {
        fault = why;
        enter(State.FAULT, in.nowSec);
        pendingCue = AutoShootController.Cue.FAULT;
        out.driveMode = AutoShootController.DriveMode.MANUAL;
        out.waypoints = Collections.emptyList();
    }

    private Outputs finish(Outputs out, Inputs in) {
        out.state = state;
        out.fault = fault;
        out.cue = pendingCue;
        pendingCue = AutoShootController.Cue.NONE;
        if (state != State.IDLE && in.pose != null) {
            out.overlapIn = overlapIn(in.pose);
        }
        out.message = shortText();
        out.detail = describe();
        return out;
    }

    /** The Driver Station line: at most 42 characters ({@link #describe} has the full text for the match log). */
    private String shortText() {
        switch (state) {
            case IDLE:
                return blocked ? "Park off: shoot/jam has priority" : "Park: hold " + Controls.PARK_BUTTON.shortLabel();
            case PLAN:
                return "Parking: planning";
            case DRIVING:
                return "Parking: driving to the LOADING ZONE";
            case PARKED:
                return "Parked: release the button";
            case FAULT:
            default:
                switch (fault) {
                    case NO_POSE:
                        return "Park refused: position unknown";
                    case NO_SAFE_ROUTE:
                        return "Park refused: no safe route from here";
                    case TIMEOUT:
                        return "Park stopped: too slow (blocked?)";
                    case STALLED:
                        return "Park stopped: stuck (blocked?)";
                    case DRIVER_OVERRIDE:
                        return "Park cancelled: you pushed the stick";
                    case NONE:
                    default:
                        return "Park stopped";
                }
        }
    }

    private String describe() {
        switch (state) {
            case IDLE:
                return blocked
                        ? "Park off: the shoot or jam-clearing button has priority (release " + Controls.PARK_BUTTON.label() + ", then press it again)"
                        : "Ready: hold " + Controls.PARK_BUTTON.label() + " to park in the LOADING ZONE";
            case PLAN:
                return "Parking: planning the route";
            case DRIVING:
                return "Parking: driving to the LOADING ZONE";
            case PARKED:
                return "Parked: release the button";
            case FAULT:
            default:
                return faultText();
        }
    }

    private String faultText() {
        switch (fault) {
            case NO_POSE:
                return "Park refused: the robot does not know where it is on the field yet (let the camera see HIVE tags, then press again)";
            case NO_SAFE_ROUTE:
                return "Park refused: no safe route to the LOADING ZONE from here (a wall, the HIVE or a FLOWER is in the way)";
            case TIMEOUT:
                return "Park stopped: the robot took too long to get there (is something blocking it?)";
            case STALLED:
                return "Park stopped: the robot is stuck (is something blocking it?)";
            case DRIVER_OVERRIDE:
                return "Park cancelled: you pushed the stick, so you are driving";
            case NONE:
            default:
                return "Park stopped";
        }
    }
}
