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
 * Hold a button: the robot drives itself into its own LOADING ZONE (PARK, 5 points at the end of TeleOp) and holds there. Release to drive
 * again. No trusted pose or no safe road: it refuses, you keep the sticks. {@link Inputs} in, {@link Outputs} out, no hardware.
 */
public final class ParkAssist {

    /** PLAN moves on in the same loop. FAULT: refused or gave up; manual driving until release. */
    public enum State { IDLE, PLAN, DRIVING, PARKED, FAULT }

    /** Why the assist stopped. TIMEOUT = too slow, STALLED = barely moved, still far from the spot. */
    public enum Fault { NONE, NO_POSE, NO_SAFE_ROUTE, TIMEOUT, STALLED, DRIVER_OVERRIDE }

    /** Every number the assist uses. Units: in, deg, s, in/s. */
    public static final class Config {
        /** Least overlap of a park spot with the zone (in). */
        public double minOverlapIn;
        /** "Parked" needs at least this much of the robot in the zone (in). */
        public double safeOverlapIn;
        /** Spacing of the park spots (in) and of the headings tried (deg). */
        public double gridStepIn, headingStepDeg;
        /** Most park spots whose road is wall-checked before giving up. */
        public int maxRouteChecks;
        /** Arrived = this close to the spot (in, deg) and this slow (in/s). */
        public double arriveIn, arriveDeg, arriveSpeedInS;
        /** Cost of turning (in of driving per deg). */
        public double rotationCostPerDeg;
        /**
         * Time allowed = distance / timeoutSpeedInS + timeoutExtraSec (s). Stall = slower than stallSpeedInS for stallSec, after
         * stallGraceSec, while farther than stallMinDistIn.
         */
        public double timeoutSpeedInS, timeoutExtraSec, stallSpeedInS, stallSec, stallGraceSec, stallMinDistIn;
        /** Pushed this far off the spot (in, deg): plan again. */
        public double reapproachIn, reapproachHeadingDeg;
        /** Stick (0 to 1) held beyond overrideStick for overrideSec (s) cancels the assist. */
        public double overrideStick, overrideSec;
        /** A road leg shorter than this is not driven (in). */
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

    /** Everything measured this loop; build a fresh one every loop. */
    public static final class Inputs {
        /** Logic clock (s). */
        public double nowSec;
        /** True while the park button is held. */
        public boolean parkHeld;
        /** Shoot, jam-clear or auto-shoot runs: the assist stops and needs a fresh press. */
        public boolean otherFeatureActive;
        /** Field pose (in, rad); null if there is none. */
        public Pose2 pose;
        /** Translation speed (in/s). */
        public double speedInS;
        public boolean poseTrusted;
        /** Size of the driver's translation stick push (0 to 1). */
        public double stickMagnitude;
    }

    /** Everything to command. Defaults are safe: manual drive, no cue. */
    public static final class Outputs {
        public AutoShootController.DriveMode driveMode = AutoShootController.DriveMode.MANUAL;
        /** FOLLOW: the points to drive through (the same list for the whole drive). */
        public List<double[]> waypoints = Collections.emptyList();
        /** FOLLOW: keep the start heading for this far (in) before turning. */
        public double turnHoldIn;
        /** FOLLOW: be done turning this far (in) before the road ends. */
        public double turnSettleIn;
        /** The park spot. */
        public Pose2 holdPose;
        /** One-time rumble: DONE when parked, FAULT when it refused or gave up. */
        public AutoShootController.Cue cue = AutoShootController.Cue.NONE;
        public State state = State.IDLE;
        public Fault fault = Fault.NONE;
        /** How deep the robot is in the zone now (in; NaN while idle or without a pose). */
        public double overlapIn = Double.NaN;
        /** One short Driver Station line (at most 42 characters). */
        public String message = "";
        /** The full text for the match log. */
        public String detail = "";

        /** The drive command for {@code PedroDrive.apply}. */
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

    /** Where to stop and the road there. */
    public static final class Plan {
        public final Pose2 pose;
        /** Points to drive through (empty if already there: it just holds). */
        public final List<double[]> waypoints;
        /** The turn window the road was checked with (in; see {@link HeadingProfile}). */
        public final double turnHoldIn, turnSettleIn;
        /** Road length (in). */
        public final double travelIn;
        /** Road length plus turn cost (in of driving). */
        public final double cost;
        /** How deep the robot is in the zone at the spot (in). */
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
    // Own LOADING ZONE in the field frame, and the RED one it is the half turn of (the search runs in the RED frame).
    private final Rect zone;
    private final Rect redZone;

    private State state = State.IDLE;
    private Fault fault = Fault.NONE;
    private final ButtonPress parkPress = new ButtonPress();
    /** False until the button was seen released once, so a button held through INIT cannot start a park. */
    private boolean releasedSeen = false;
    /** The button is held but a priority feature stopped the assist. */
    private boolean blocked;
    private double stateSince;
    private Plan plan;
    private double driveTimeoutSec;
    private double stallSince = Double.NaN;
    private final StickOverride override = new StickOverride();
    private AutoShootController.Cue pendingCue = AutoShootController.Cue.NONE;

    /** {@code planner} gives wall-checked roads and says if a pose fits. */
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

    /** The plan of this press (null when idle). */
    public Plan plan() {
        return plan;
    }

    /** The own LOADING ZONE (field frame, in). */
    public Rect zone() {
        return zone;
    }

    /** Priority rule: park yields to the shoot button, a jam-clear button or a running auto-shoot. */
    public static boolean otherFeatureActive(boolean shootButtonHeld, boolean unjamHeld, boolean autoShootActive) {
        return shootButtonHeld || unjamHeld || autoShootActive;
    }

    /** How deep (in) the robot at {@code pose} is in the own LOADING ZONE: the smaller side of the part inside (0 if none). */
    public double overlapIn(Pose2 pose) {
        Rect clipped = Footprint.of(pose, shape).clippedBounds(zone);
        return clipped == null ? 0.0 : Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
    }

    /** The cheapest park spot whose whole road passes the wall check, tried nearest first; null if there is none. */
    public Plan choose(Pose2 robot) {
        Plan best = null;
        int checks = 0;
        for (Candidate c : candidates(robot)) {
            boolean noneBetterLeft = best != null && c.lowerBound >= best.cost - 1e-9;
            if (noneBetterLeft || checks >= cfg.maxRouteChecks) {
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
     * Every park spot that fits, nearest first: a grid at the current heading and every {@code headingStepDeg}, plus the robot's own pose.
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
        for (int i = (int) Math.ceil(minX / cfg.gridStepIn); i * cfg.gridStepIn <= maxX + 1e-9; i++) {
            for (int j = (int) Math.ceil(minY / cfg.gridStepIn); j * cfg.gridStepIn <= maxY + 1e-9; j++) {
                for (double h : headings) {
                    addIfFits(out, robot, new Pose2(i * cfg.gridStepIn, j * cfg.gridStepIn, h));
                }
            }
        }
        Collections.sort(out, new Comparator<Candidate>() {
            @Override
            public int compare(Candidate a, Candidate b) {
                return Double.compare(a.lowerBound, b.lowerBound);
            }
        });
        return out;
    }

    /** Adds the spot (RED frame) if the robot fits there and is deep enough in the zone. */
    private void addIfFits(List<Candidate> out, Pose2 robot, Pose2 redSpot) {
        Pose2 spot = alliance.fromRed(redSpot, field.size());
        if (!planner.standingPoseFree(spot) || overlapIn(spot) < cfg.minOverlapIn - 1e-9) {
            return;
        }
        double turnDeg = Math.toDegrees(Angles.distance(robot.heading, spot.heading));
        out.add(new Candidate(spot, robot.distanceTo(spot) + cfg.rotationCostPerDeg * turnDeg));
    }

    /** Call once per loop, even when the button is not held (it must see the release). */
    public Outputs update(Inputs in) {
        boolean rising = parkPress.pressed(in.parkHeld);
        Outputs out = new Outputs();
        blocked = false;
        if (!in.parkHeld) {
            releasedSeen = true;
            stop(in.nowSec);
        } else if (in.otherFeatureActive) {
            releasedSeen = false;
            blocked = true;
            stop(in.nowSec);
        } else {
            if (state == State.IDLE && rising && releasedSeen) {
                releasedSeen = false;
                resetPress();
                enter(State.PLAN, in.nowSec);
            }
            if (state != State.IDLE && state != State.FAULT) {
                run(in, out);
            }
        }
        return finish(out, in);
    }

    /** One loop of the park. */
    private void run(Inputs in, Outputs out) {
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in, out);
        } else if (override.pushed(in.nowSec, in.stickMagnitude, cfg.overrideStick, cfg.overrideSec)) {
            fail(Fault.DRIVER_OVERRIDE, in, out);
        } else if (state == State.PLAN) {
            plan(in, out);
        } else if (state == State.DRIVING) {
            drive(in, out);
        } else {
            parked(in, out);
        }
    }

    /** Back to IDLE with no cue and no fault. */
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
        override.clear();
    }

    private void enter(State next, double now) {
        state = next;
        stateSince = now;
        stallSince = Double.NaN;
        if (next == State.PARKED) {
            pendingCue = AutoShootController.Cue.DONE;
        }
    }

    /** PLAN: choose the spot and road, then drive (or hold if already there). */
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

    /** True if within {@code in} (in) and {@code deg} (deg) of the park spot. */
    private boolean near(Pose2 pose, double in, double deg) {
        return pose.distanceTo(plan.pose) <= in && Math.toDegrees(Angles.distance(pose.heading, plan.pose.heading)) <= deg;
    }

    private boolean arrived(Inputs in) {
        return near(in.pose, cfg.arriveIn, cfg.arriveDeg)
                && in.speedInS <= cfg.arriveSpeedInS
                && overlapIn(in.pose) >= cfg.safeOverlapIn;
    }

    /** PARKED: hold the spot; shoved away from it = plan again. */
    private void parked(Inputs in, Outputs out) {
        out.driveMode = AutoShootController.DriveMode.HOLD;
        out.holdPose = plan.pose;
        if (!near(in.pose, cfg.reapproachIn, cfg.reapproachHeadingDeg) || overlapIn(in.pose) < cfg.safeOverlapIn) {
            enter(State.PLAN, in.nowSec);
            pendingCue = AutoShootController.Cue.NONE;
            plan(in, out);
        }
    }

    /** Gives up: manual drive until the button is released. */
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

    /** The Driver Station line: at most 42 characters. */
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

    /** The full text for the match log. */
    private String describe() {
        if (state == State.IDLE) {
            String button = Controls.PARK_BUTTON.label();
            return blocked ? "Park off: the shoot or jam-clearing button has priority (release " + button + ", then press it again)"
                    : "Ready: hold " + button + " to park in the LOADING ZONE";
        }
        return state == State.PLAN ? "Parking: planning the route" : state == State.FAULT ? faultText() : shortText();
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
