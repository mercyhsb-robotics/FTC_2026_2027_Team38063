package org.firstinspires.ftc.teamcode.logic.run;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ShootWorld;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Closed-loop test world: {@link ShootWorld} driven by the real {@link RouteExecutor}, plus a path-following robot, a partner,
 * FLOWER and GARDEN POLLEN and a field-rule referee. Odometry is perfect: a pass proves the logic, not the robot.
 */
public final class RouteWorld extends ShootWorld {
    /** The route being played. */
    public final RouteAnalysis plan;
    /** The real runner under test. */
    public final RouteExecutor executor;
    private final AllianceField allianceField;
    private final RobotShape perimeter = RobotShape.fromConstants();
    private RobotShape chassis;
    /** True = the robot cannot move, whatever it is told (like a wall or another robot). */
    public boolean frozen;
    /** True = the robot cannot turn, whatever it is told. */
    public boolean headingFrozen;
    /**
     * Odometry heading error (rad): the robot is really turned this much MORE than its odometry says (0 = perfect odometry).
     * Set it before the first tick: the robot was put down turned by this much, but the odometry is told the planned start heading.
     */
    public double odoHeadingErrorRad;
    /** True once the camera steered the robot (a ROBOT drive command that turns). */
    public boolean cameraSteered;
    /** From this route time (s) the Pinpoint is dead (loose I2C cable): its pose stays what it last read; 0 = dead from the start. */
    public double odometryDeadFrom = Double.POSITIVE_INFINITY;
    /** From this route time (s) the dead Pinpoint works again (READY, true pose); infinity = it stays dead. */
    public double odometryDeadUntil = Double.POSITIVE_INFINITY;
    /** The status a dead Pinpoint reports to the runner ("" = it still says READY). */
    public String deadOdometryFault = "Pinpoint FAULT_BAD_READ";
    /** Every this many ticks one Pinpoint read is bad (0 = never); a healthy Pinpoint does this now and then. */
    public int badReadEvery;
    /** Drive commands waiting for the command delay ({@code commandDelayTicks}), oldest first. */
    private final List<DriveCommand> pendingCommands = new ArrayList<DriveCommand>();
    /** The odometry's last reading; a Pinpoint never read says (0, 0, 0). */
    private Pose2 lastOdometry = new Pose2(0, 0, 0);
    private int ticks;

    /** Route time (s) at which the alliance partner's tip is done and the HIVE flips; infinity = never. */
    public double partnerTipAt = Double.POSITIVE_INFINITY;
    private boolean partnerTipped;
    /** Seconds at the GARDEN with the intake on per POLLEN; 4 percent quicker than the plan, so it never takes extra POLLEN. */
    public double gardenSecPerPollen = GARDEN_PACE_OF_THE_SIMULATION * BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC / GameRules.GARDEN_POLLEN;
    private static final double GARDEN_PACE_OF_THE_SIMULATION = 0.96;
    /** Largest distance (in) from the robot's center to the middle of the GARDEN POLLEN line for taking POLLEN. */
    public double gardenReachIn = 14.0;

    // what the world counted
    /** Route times (s) at which a POLLEN left the robot. */
    public final List<Double> shotTimes = new ArrayList<Double>();
    /** The HIVE side (the cell aimed at) for each POLLEN that left, in the same order as {@link #shotTimes}. */
    public final List<Side> shotSides = new ArrayList<Side>();
    /** The most POLLEN the robot held at one moment. */
    public int maxHeld = 4;
    /** POLLEN the robot took from FLOWERs and from the GARDEN. */
    public int takenFromFlowers;
    public int takenFromGarden;
    /** Robot center this close (in) to an emptied FLOWER: the intake can take nothing more there. */
    private static final double EMPTIED_FLOWER_NEAR_IN = 24.0;
    /** Seconds the intake ran while the robot held 4 or more POLLEN where it could take another (must be 0: G407). */
    public double intakeOnWhenFullSec;
    /** Ticks on which the robot's rectangle broke a field rule (wall, HIVE frame, chassis over a FLOWER plate). */
    public int clipTicks;
    /** The first such moment in words, or null if none. */
    public String firstClip;
    /** Smallest gap (in) between a robot corner and a wall during the run; negative = through the wall. */
    public double worstWallGapIn = Double.POSITIVE_INFINITY;
    /** Every heading target (rad) the runner gave while the FLOWER wiggle ran. */
    public final List<Double> wiggleTargets = new ArrayList<Double>();
    /** Every DRIVE leg the runner gave to the drive, each once, in order. */
    public final List<DrivePath> legsFollowed = new ArrayList<DrivePath>();
    /** The last outputs the runner gave. */
    public RouteExecutor.Outputs lastOut;
    /** Every phase the runner went through, in order. */
    public final List<RouteExecutor.Phase> phases = new ArrayList<RouteExecutor.Phase>();

    // the FLOWER and GARDEN sources
    private final int[] flowerBalls = new int[FieldGeometry.FLOWER_CENTERS_IN.length];
    private final boolean[][] pressing = new boolean[FieldGeometry.FLOWER_CENTERS_IN.length][2];
    private int gardenBalls = GameRules.GARDEN_POLLEN;
    private double gardenProgress;

    // the follower
    private Object activeCommand;
    private HeadingProfile profile;
    private DrivePath leg;
    private double along;
    private double pathSpeed;
    private double legSpeedFraction = 1.0;

    /** Follower numbers: heading gain (1/s), turn limit (rad/s), slow-down (in/s per inch left), speed lag (s). */
    private static final double HEADING_GAIN = 10.0;
    private static final double TURN_LIMIT = 6.0;
    private static final double SLOW_DOWN_PER_SEC = 4.0;
    private static final double SPEED_LAG_SEC = 0.12;
    /** The follower's top speed along a path (in/s), below the plan's 40 in/s so a route runs a little slower than planned. */
    private static final double TOP_SPEED = 32.0;

    /** @param plan the route played, in its alliance's frame; the robot starts ON its start pose */
    public RouteWorld(RouteAnalysis plan) {
        super(plan.route().alliance(), plan.route().startPose(), false);
        this.plan = plan;
        this.allianceField = plan.field();
        this.executor = new RouteExecutor(plan);
        setIntakeReach(BioBuzzConstants.Robot.INTAKE_REACH_IN);
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                Step.Intake pickUp = (Step.Intake) info.step;
                gardenSecPerPollen = GARDEN_PACE_OF_THE_SIMULATION * pickUp.dwellSec() / pickUp.expectedCount();
                break;
            }
        }
        for (int i = 0; i < flowerBalls.length; i++) {
            flowerBalls[i] = GameRules.FLOWER_POLLEN;
        }
        // The UP cell holds 3 staged NECTAR (the 3rd POLLEN tips it); the next cell is empty and needs 8.
        // A ball flies half a second, the HIVE swings over a second.
        this.tipAfterHits = GameRules.NECTAR_STAGED_IN_UP_CELL;
        this.tipAfterHitsLater = GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD;
        this.flightSec = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        this.swingSec = 1.2;
    }

    /** Sets how far (in) the flat wheels stick out in front of the chassis; the referee's chassis is the perimeter without that stretch. */
    public void setIntakeReach(double reachIn) {
        this.chassis = new RobotShape(perimeter.frontIn() - reachIn, perimeter.rearIn(), perimeter.leftIn(), perimeter.rightIn());
    }

    // ---- one tick ----

    /** Runs one 20 ms tick: the world measures, the runner decides, the world moves. */
    public void tick() {
        t += DT;
        ticks++;
        landBalls();
        if (!partnerTipped && t >= partnerTipAt) {
            partnerTipped = true;
            tipNow();
        }
        VisionFrame frame = makeFrame();
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.nowSec = t;
        in.pose = odometryPose();
        boolean dead = odometryDead();
        boolean badRead = badReadEvery > 0 && ticks % badReadEvery == 0;
        in.odometryFault = dead ? deadOdometryFault : badRead ? "Pinpoint FAULT_BAD_READ" : "";
        in.speedInS = Math.hypot(vx, vy);
        in.omegaRadS = omega;
        in.flywheelTps = flyV;
        in.frame = frame;
        RouteExecutor.Outputs out = executor.update(in);
        lastOut = out;
        if (phases.isEmpty() || phases.get(phases.size() - 1) != out.status.phase) {
            phases.add(out.status.phase);
        }
        if (out.setPose != null) {
            x = out.setPose.x;
            y = out.setPose.y;
            heading = Angles.normalize(out.setPose.heading + odoHeadingErrorRad);   // the odometry is told the plan; the truth is turned
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
        }
        if (frozen) {
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
        } else {
            drive(delayed(pendingCommands, out.drive));
        }
        AutoShootController.Outputs shooter = new AutoShootController.Outputs();
        shooter.flywheelTargetTps = out.flywheelTps;
        shooter.feederOn = out.feederOn;
        applyFlywheelAndFeeder(shooter);
        intake(out.intakeOn);
        referee();
        if (out.status.phase == RouteExecutor.Phase.FLOWER_WIGGLE) {
            wiggleTargets.add(out.drive.pose.heading);
        }
    }

    /** Runs until the runner is finished or {@code maxSec} (s) of simulated time has passed. */
    public void runUntilFinished(double maxSec) {
        while (t < maxSec && !executor.finished()) {
            tick();
        }
    }

    /** Runs {@code seconds} (s) more of simulated time; a finished runner only holds. */
    public void runFor(double seconds) {
        double end = t + seconds;
        while (t < end) {
            tick();
        }
    }

    @Override
    public void fire(AutoShootController.Outputs out) {
        shotTimes.add(t);
        shotSides.add(robotSide());
        super.fire(out);
    }

    // ---- the robot follows the command ----

    private void drive(DriveCommand cmd) {
        switch (cmd.kind) {
            case WAYPOINTS:
                if (activeCommand != cmd.waypoints) {
                    activeCommand = cmd.waypoints;
                    profile = HeadingProfile.build(pose(), cmd.waypoints, cmd.pose.heading, cmd.turnHoldIn, cmd.turnSettleIn);
                    leg = null;
                    along = 0.0;
                    pathSpeed = Math.hypot(vx, vy);
                    legSpeedFraction = 1.0;
                }
                if (profile.isEmpty()) {
                    hold(cmd.pose);
                } else {
                    followPath(profile.length());
                }
                break;
            case LEG:
                if (activeCommand != cmd.leg) {
                    legsFollowed.add(cmd.leg);
                    activeCommand = cmd.leg;
                    leg = cmd.leg;
                    profile = null;
                    along = 0.0;
                    pathSpeed = Math.hypot(vx, vy);
                    legSpeedFraction = cmd.speedFraction;
                }
                followPath(leg.length());
                break;
            case ROBOT:
                // The camera steers: robot-centric power, turned into the field frame by the heading.
                activeCommand = null;
                double vf = cmd.forward * TOP_SPEED;
                double vl = cmd.strafe * TOP_SPEED;
                vx = vf * Math.cos(heading) - vl * Math.sin(heading);
                vy = vf * Math.sin(heading) + vl * Math.cos(heading);
                omega = headingFrozen ? 0.0 : cmd.turn * TURN_LIMIT;
                if (Math.abs(omega) < minTurnRateRadS) {
                    omega = 0.0;              // stiction: too little power to start turning
                }
                cameraSteered |= Math.abs(cmd.turn) > 1e-6;
                x += vx * DT;
                y += vy * DT;
                heading = Angles.normalize(heading + omega * DT);
                break;
            case HOLD:
            default:
                activeCommand = null;
                hold(cmd.pose);
                break;
        }
    }

    /** Moves along the active path: speeds up to the top speed, slows for the last inches, and turns toward the path's heading. */
    private void followPath(double length) {
        double wanted = Math.min(TOP_SPEED * legSpeedFraction, SLOW_DOWN_PER_SEC * (length - along));
        pathSpeed += (wanted - pathSpeed) * Math.min(1.0, DT / SPEED_LAG_SEC);
        along = Math.min(length, along + pathSpeed * DT);
        Pose2 on = profile != null ? profile.poseAt(along) : leg.poseAt(along);
        vx = (on.x - x) / DT;
        vy = (on.y - y) / DT;
        x = on.x;
        y = on.y;
        omega = turnRateTo(on.heading);
        heading = Angles.normalize(heading + omega * DT);
    }

    /** Turn rate (rad/s) toward {@code targetHeading} (rad), limited; 0 while the heading is frozen. */
    private double turnRateTo(double targetHeading) {
        if (headingFrozen) {
            return 0.0;
        }
        return Math.max(-TURN_LIMIT, Math.min(TURN_LIMIT, HEADING_GAIN * Angles.error(odometryHeading(), targetHeading)));
    }

    /** True while the Pinpoint is dead (between odometryDeadFrom and odometryDeadUntil). */
    private boolean odometryDead() {
        return t >= odometryDeadFrom && t < odometryDeadUntil;
    }

    /** The heading the odometry reports (the truth minus the odometry error). */
    private double odometryHeading() {
        return Angles.normalize(heading - odoHeadingErrorRad);
    }

    /** The pose the odometry reports: the true position with the odometry's heading; frozen while the Pinpoint is dead. */
    private Pose2 odometryPose() {
        if (odometryDead()) {
            return lastOdometry;
        }
        lastOdometry = new Pose2(x, y, odometryHeading());
        return lastOdometry;
    }

    private void hold(Pose2 target) {
        double dx = target.x - x;
        double dy = target.y - y;
        double dist = Math.hypot(dx, dy);
        double speed = Math.min(20.0, 5.0 * dist);
        double tvx = dist > 1e-6 ? speed * dx / dist : 0.0;
        double tvy = dist > 1e-6 ? speed * dy / dist : 0.0;
        double a = Math.min(1.0, DT / 0.12);
        vx += (tvx - vx) * a;
        vy += (tvy - vy) * a;
        omega = turnRateTo(target.heading);
        x += vx * DT;
        y += vy * DT;
        heading = Angles.normalize(heading + omega * DT);
    }

    // ---- taking POLLEN ----

    private void intake(boolean on) {
        if (!on) {
            for (boolean[] row : pressing) {
                row[0] = false;
                row[1] = false;
            }
            return;
        }
        if (balls >= GameRules.POLLEN_CAPACITY) {
            // At the emptied GARDEN or an emptied FLOWER, running the intake longer takes nothing more, so it is no G407 risk;
            // anywhere else it counts (also at a FLOWER that still holds POLLEN).
            Point2 g = allianceField.ownGardenPollenCenter();
            boolean emptiedSource = gardenBalls == 0 && Math.hypot(x - g.x, y - g.y) <= gardenReachIn;
            for (int f = 0; f < flowerBalls.length; f++) {
                Point2 ball = allianceField.flowerCenter(f);
                emptiedSource |= flowerBalls[f] == 0 && Math.hypot(x - ball.x, y - ball.y) <= EMPTIED_FLOWER_NEAR_IN;
            }
            if (!emptiedSource) {
                intakeOnWhenFullSec += DT;
            }
        }
        double half = (BioBuzzConstants.Auto.FLOWER_WHEEL_PRESS_OFFSET_IN + BioBuzzConstants.Auto.FLOWER_WHEEL_START_OFFSET_IN) / 2.0;
        for (int f = 0; f < flowerBalls.length; f++) {
            Point2 ball = allianceField.flowerCenter(f);
            IntakeWheel[] wheels = IntakeWheel.physical();
            for (int w = 0; w < wheels.length; w++) {
                Point2 c = Footprint.wheelCenter(pose(), wheels[w]);
                boolean pressed = Math.hypot(c.x - ball.x, c.y - ball.y) < half;
                if (pressed && !pressing[f][w] && flowerBalls[f] > 0) {
                    flowerBalls[f]--;
                    balls++;
                    takenFromFlowers++;
                }
                pressing[f][w] = pressed;
            }
        }
        Point2 garden = allianceField.ownGardenPollenCenter();
        if (gardenBalls > 0 && Math.hypot(x - garden.x, y - garden.y) <= gardenReachIn) {
            gardenProgress += DT;
            if (gardenProgress >= gardenSecPerPollen) {
                gardenProgress = 0.0;
                gardenBalls--;
                balls++;
                takenFromGarden++;
            }
        }
        maxHeld = Math.max(maxHeld, balls);
    }

    // ---- the referee ----

    private void referee() {
        Pose2 p = pose();
        Rect fieldRect = field.fieldRect();
        double poke = BruteForceFootprint.wallPoke(p, perimeter, fieldRect);
        worstWallGapIn = Math.min(worstWallGapIn, -poke);
        String what = null;
        if (poke > AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN) {
            what = String.format("%.2f in through a wall", poke);
        } else if (BruteForceFootprint.overlaps(p, perimeter, field.hiveFrame(), AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN)) {
            what = "inside the HIVE frame";
        } else {
            for (int f = 0; f < flowerBalls.length && what == null; f++) {
                if (BruteForceFootprint.overlaps(p, chassis, allianceField.flowerPlate(f), AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN)) {
                    what = "the chassis is over the plate of FLOWER " + (f + 1);
                }
            }
        }
        if (what != null) {
            clipTicks++;
            if (firstClip == null) {
                firstClip = String.format("t=%.2f s at %s: %s", t, p, what);
            }
        }
    }
}
