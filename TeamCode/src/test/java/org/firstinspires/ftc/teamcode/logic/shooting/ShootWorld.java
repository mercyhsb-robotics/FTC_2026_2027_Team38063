package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Simulated robot, flywheel, HIVE and camera around the real shooting controller; shared by the closed-loop tests.
 * Set the public fields for a situation, then {@link #shoot} (or {@code held} = the button, and {@link #run}).
 */
public class ShootWorld {
    public final FieldModel field = new FieldModel();
    public final ShotTable table = ShotTable.fromConstants();
    public final CameraModel camera = CameraModel.fromConstants();
    public final ClusterAnalyzer analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
    public final ScoringPlanner.Config plannerCfg;
    /** {@code cameraOnly} is off; the camera-only tests switch it on. */
    public final AutoShootController.Config ctrlCfg = AutoShootController.Config.fromConstants();

    public final Alliance alliance;
    public final HiveTracker tracker;
    public final AutoShootController controller;

    /** True pose (x, y in in; heading in rad) and velocity (vx, vy in in/s; omega in rad/s). */
    public double x, y, heading, vx, vy, omega;
    /** The cell that is really UP (the truth, not the robot's belief). */
    public Side trueUp;
    /** Balls that landed in the UP cell since the last tip. */
    public int hitsIntoUp;
    /** Balls needed to tip the HIVE; 1000 = never tips. The real HIVE tips after about 8. */
    public int tipAfterHits = 1000;
    /** Balls needed for each tip after the first (0 = same number every time). */
    public int tipAfterHitsLater = 0;
    /** Seconds a ball is in the air. 0 = it lands the instant it leaves; real is about 0.5 s ({@code Auto.BALL_FLIGHT_SEC}). */
    public double flightSec = 0.0;
    /** Seconds the HIVE takes to swing over (0 = at once). The camera sees the old cluster for the first half, then no tags. */
    public double swingSec = 0.0;
    /** Seconds of feeding between two balls (0.45 = the fast pace most tests use). */
    public double feedSecPerBall = 0.45;
    /** Landing times (s) of the balls in the air. */
    private final List<Double> landings = new ArrayList<Double>();
    /** When the swing started (s); NaN = not swinging. */
    private double swingStartedAt = Double.NaN;
    /** POLLEN in the hopper; the robot may hold at most 4 (G407). */
    public int balls = 4;
    /** The flywheel's true speed (ticks/s). */
    public double flyV;
    /** Fraction of the commanded speed the flywheel can reach (1.0 = healthy, 0.5 = weak). */
    public double flyMaxFrac = 1.0;
    /** Flywheel time constant (s): each tick it closes part of the gap to the command. 0.35 = the light flywheel. */
    public double flyTauSec = 0.35;
    /** Seconds the feeder has run since the last ball left. */
    public double feedProgress;
    /** False = the camera is not connected. */
    public boolean cameraAlive = true;
    /** From this simulated time (s) on, the camera stops delivering images (stalled USB link). */
    public double cameraDeadFrom = Double.POSITIVE_INFINITY;
    /** Fraction of camera frames that arrive with no tags (0 = never, 1 = always). */
    public double dropoutRate = 0.0;
    /** Random error (in) added to the measured tag positions (0 = perfect). */
    public double visionNoiseIn = 0.0;
    /** Seconds from taking an image to the robot reading it (the real Limelight: about 0.06-0.10 with the loop); the frame age says so. */
    public double cameraLatencySec = 0.05;
    /** Camera range error (in): every tag looks this much farther from the camera (a wrong mount or tag size); the bearing stays right. */
    public double cameraRangeBiasIn = 0.0;
    /** Drive commands reach the wheels this many ticks late (the real robot: one loop). */
    public int commandDelayTicks = 0;
    /** Stiction: a commanded camera turn slower than this (rad/s) does not turn the robot at all (0 = no stiction). */
    public double minTurnRateRadS = 0.0;
    /** Camera turn rate per turn power, as a multiple of MAX_OMEGA (3 = a robot that turns 3 times as fast). */
    public double turnRateScale = 1.0;
    /** The last tags the camera reported: repeated on loops without a new image, as LimelightVision does. */
    private List<TagObservation> lastTags = new ArrayList<TagObservation>();
    /** True pose history (t, x, y, heading) for the camera delay. */
    private final List<double[]> poseHistory = new ArrayList<double[]>();
    /** Drive outputs waiting for the command delay, oldest first. */
    private final List<AutoShootController.Outputs> pendingDrive = new ArrayList<AutoShootController.Outputs>();
    /** Whether the odometry has a trustworthy start pose. */
    public boolean poseTrusted = true;
    /** False = the odometry speeds cannot be trusted this step (a Pinpoint fault): the gate arm then ignores them. */
    public boolean motionKnown = true;
    /** True = no speed reading (NaN speed and turn rate) although motionKnown stays true. */
    public boolean speedUnknown;
    /** While the pose is NOT trusted the controller sees it shifted by this (in), as in the odometry's own frame. */
    public double odomShiftX, odomShiftY;
    /** True when this tick's pose went out shifted (a HOLD target is then shifted back). */
    private boolean shifted;
    /** Random numbers for noise and dropouts. The fixed seed makes every run identical. */
    public final Random rng = new Random(11);

    /** Simulated clock (s). */
    public double t;
    /** Balls that went into the UP cell (good shots). */
    public int shotsIntoUpCell;
    /** Balls fired at a DOWN cell (a foul, G417). Must stay 0, or 1 right after a tip. */
    public int shotsAtDownCell;
    /** Balls fired while the HIVE was swinging down. Only counted when a test sets {@link #swingSec}. */
    public int shotsIntoSwingingCell;
    /** Balls fired at an UP cell but too slow, out of range or badly aimed. */
    public int badShots;
    /** Every ball that left the robot. */
    public int shotsFired;
    /** Time (s) the feeder first turned on (NaN = never). */
    public double firstFeedAt = Double.NaN;
    /** Flywheel speed (ticks/s) at that moment. */
    public double flyAtFirstFeed = Double.NaN;
    /** Seconds the feeder ran while the flywheel was below 90% of its target (should be tiny). */
    public double feederBelowSpeedSec;
    /** Every controller state seen so far. */
    public final Set<AutoShootController.State> visited = EnumSet.noneOf(AutoShootController.State.class);
    /** What the controller commanded on the latest tick. */
    public AutoShootController.Outputs last;
    /** Time (s) of the latest new camera frame. */
    public double lastFrameAt = -1;

    /** Set true to press the shoot button, false to release it. */
    public boolean held;
    /** How far the driver pushes the translation stick (0 to 1). */
    public double stick;

    /** One tick (s). */
    public static final double DT = 0.02;
    /** Time between new camera frames (s): 25 frames per second. */
    public static final double FRAME_PERIOD = 0.04;
    /** Top driving speed along a path (in/s). */
    public static final double MAX_SPEED = 32.0;
    /** Top turn rate (rad/s). */
    public static final double MAX_OMEGA = 3.0;

    /** A primed world: one loop with the button up has already run. */
    public ShootWorld(Alliance alliance, Pose2 startInAllianceFrame) {
        this(alliance, startInAllianceFrame, true);
    }

    /** Robot starts at the given pose (alliance frame). {@code primed} runs one loop with the button up first, like before START. */
    public ShootWorld(Alliance alliance, Pose2 startInAllianceFrame, boolean primed) {
        this(alliance, startInAllianceFrame, primed, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
    }

    /** The same with these planner settings. */
    protected ShootWorld(Alliance alliance, Pose2 startInAllianceFrame, boolean primed, ScoringPlanner.Config plannerCfg) {
        this.plannerCfg = plannerCfg;
        ctrlCfg.cameraOnly = false;
        this.alliance = alliance;
        this.x = startInAllianceFrame.x;
        this.y = startInAllianceFrame.y;
        this.heading = startInAllianceFrame.heading;
        this.trueUp = field.initialUpSide(alliance);
        this.tracker = new HiveTracker(field, alliance, HiveTracker.Config.fromConstants());
        ScoringPlanner planner = new ScoringPlanner(field, plannerCfg);
        this.controller = new AutoShootController(alliance, field, planner, table, tracker, ctrlCfg);
        if (primed) {
            step();
        }
    }

    public Pose2 pose() {
        return new Pose2(x, y, heading);
    }

    /** The controller settings of BioBuzzRobot's TeleOp: planner and camera together. Call before the first step. */
    public void useFusedMode() {
        ctrlCfg.fused = true;
        ctrlCfg.cameraOnly = false;
        ctrlCfg.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
        ctrlCfg.servoLeashMoveIn = Double.POSITIVE_INFINITY;
        ctrlCfg.visionTrim = false;
    }

    /** Which side of the HIVE the robot is standing on (AUDIENCE or REAR). */
    public Side robotSide() {
        return HiveTracker.sideOf(pose(), field);
    }

    /** Builds the VisionFrame the Limelight would give this tick; tags are seen only from the side of the HIVE whose cell is UP. */
    public VisionFrame makeFrame() {
        rememberPose();
        if (!cameraAlive) {
            return VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, t);
        }
        if (t >= cameraDeadFrom) {
            return VisionFrame.unavailable(VisionFrame.Status.STALLED, t);
        }
        boolean newFrame = t - lastFrameAt >= FRAME_PERIOD - 1e-9;
        if (newFrame) {
            lastFrameAt = t;
        }
        double ageSec = cameraLatencySec + (t - lastFrameAt);
        if (!newFrame) {
            return new VisionFrame(VisionFrame.Status.OK, false, ageSec, t, lastTags);
        }
        List<TagObservation> tags = new ArrayList<TagObservation>();
        boolean swingHidesTheTags = swinging() && t >= swingStartedAt + 0.5 * swingSec;
        if (rng.nextDouble() >= dropoutRate && robotSide() == trueUp && !swingHidesTheTags) {
            CellSpec cell = field.cell(alliance, trueUp);
            Pose2 p = poseAgo(cameraLatencySec);
            double cf = BioBuzzConstants.Vision.CAMERA_FORWARD_IN;
            double cl = BioBuzzConstants.Vision.CAMERA_LEFT_IN;
            double ch = BioBuzzConstants.Vision.CAMERA_HEIGHT_IN;
            for (int i = 0; i < cell.tagCount(); i++) {
                double wx = cell.tagFieldX(i);
                double f = p.forwardOf(wx, cell.tagRowY) + visionNoiseIn * rng.nextGaussian();
                double l = p.leftOf(wx, cell.tagRowY) + visionNoiseIn * rng.nextGaussian();
                double u = cell.tagRowZ;
                if (cameraRangeBiasIn != 0.0) {
                    // Stretch the line from the lens to the tag: the direction (tx, ty) stays, the distance grows by the bias.
                    double d = Math.sqrt((f - cf) * (f - cf) + (l - cl) * (l - cl) + (u - ch) * (u - ch));
                    double k = (d + cameraRangeBiasIn) / d;
                    f = cf + (f - cf) * k;
                    l = cl + (l - cl) * k;
                    u = ch + (u - ch) * k;
                }
                double[] tt = camera.txTyOf(f, l, u);
                // Inside the camera's field of view (half-angles 27 and 21 deg) and in front of the lens.
                boolean inView = Math.abs(tt[0]) <= 27.0 && Math.abs(tt[1]) <= 21.0
                        && camera.robotToCamera(f, l, u)[2] > 0;
                if (inView) {
                    tags.add(TagObservation.withPosition(cell.baseTagId + i, tt[0], tt[1], 0.4,
                            camera.azimuthOf(tt[0], tt[1]), f, l, u));
                }
            }
        }
        lastTags = tags;
        return new VisionFrame(VisionFrame.Status.OK, true, ageSec, t, tags);
    }

    /** Records the true pose of this tick (keeps one second). */
    private void rememberPose() {
        poseHistory.add(new double[]{t, x, y, heading});
        while (poseHistory.size() > 1 && poseHistory.get(0)[0] < t - 1.0) {
            poseHistory.remove(0);
        }
    }

    /** A test moved the robot by hand (a jump, not a drive): forget the old place, so the delayed camera shows the new one at once. */
    public void teleported() {
        poseHistory.clear();
    }

    /** The true pose {@code sec} seconds ago (the newest recorded one at or before then; the oldest if none). */
    public Pose2 poseAgo(double sec) {
        double when = t - sec + 1e-9;
        double[] best = poseHistory.isEmpty() ? new double[]{t, x, y, heading} : poseHistory.get(0);
        for (double[] h : poseHistory) {
            if (h[0] <= when) {
                best = h;
            }
        }
        return new Pose2(best[1], best[2], best[3]);
    }

    /** The drive command to act on this tick: this tick's, or the one from {@link #commandDelayTicks} ticks ago. */
    protected <T> T delayed(List<T> queue, T now) {
        queue.add(now);
        return queue.size() > commandDelayTicks ? queue.remove(0) : queue.get(0);
    }

    /** Runs one 20 ms tick: measure the world, update the tracker, run the controller, apply its commands. */
    public void step() {
        t += DT;
        landBalls();
        VisionFrame frame = makeFrame();
        List<ClusterView> views = analyzer.analyze(alliance, heading, frame.tags);
        tracker.update(t, frame, views, robotSide());

        AutoShootController.Inputs in = new AutoShootController.Inputs();
        in.nowSec = t;
        in.shootHeld = held;
        shifted = !poseTrusted;
        in.pose = shifted ? new Pose2(x + odomShiftX, y + odomShiftY, heading) : pose();
        in.speedInS = speedUnknown ? Double.NaN : Math.hypot(vx, vy);
        in.omegaRadS = speedUnknown ? Double.NaN : omega;
        in.poseTrusted = poseTrusted;
        in.motionKnown = motionKnown;
        in.flywheelTps = flyV;
        in.frame = frame;
        in.views = views;
        in.stickMagnitude = stick;
        AutoShootController.Outputs out = controller.update(in);
        last = out;
        visited.add(out.state);

        applyDrive(delayed(pendingDrive, out));
        applyFlywheelAndFeeder(out);
    }

    /** Moves the robot as commanded, with a 0.12 s lag; no collisions or wheel slip. */
    public void applyDrive(AutoShootController.Outputs out) {
        double tvx = 0, tvy = 0, tw = 0;
        boolean follow = out.driveMode == AutoShootController.DriveMode.FOLLOW;
        if ((follow || out.driveMode == AutoShootController.DriveMode.HOLD) && out.holdPose != null) {
            double[] to = follow ? nextWaypoint(out)
                    : new double[]{out.holdPose.x - (shifted ? odomShiftX : 0.0), out.holdPose.y - (shifted ? odomShiftY : 0.0)};
            double dx = to[0] - x;
            double dy = to[1] - y;
            double dist = Math.hypot(dx, dy);
            boolean isLast = follow && to == out.waypoints.get(out.waypoints.size() - 1);
            double speed = !follow ? Math.min(20.0, 5.0 * dist) : isLast ? Math.min(MAX_SPEED, 4.0 * dist) : MAX_SPEED;
            if (dist > 1e-6) {
                tvx = speed * dx / dist;
                tvy = speed * dy / dist;
            }
            tw = Math.max(-MAX_OMEGA, Math.min(MAX_OMEGA, (follow ? 5.0 : 6.0) * Angles.error(heading, out.holdPose.heading)));
        } else if (out.driveMode == AutoShootController.DriveMode.ROBOT) {
            double vf = out.cmdForward * MAX_SPEED;
            double vl = out.cmdStrafe * MAX_SPEED;
            tvx = vf * Math.cos(heading) - vl * Math.sin(heading);
            tvy = vf * Math.sin(heading) + vl * Math.cos(heading);
            tw = out.cmdTurn * MAX_OMEGA * turnRateScale;
            if (Math.abs(tw) < minTurnRateRadS) {
                tw = 0.0;                     // stiction: too little power to start turning
            }
        }
        double a = Math.min(1.0, DT / 0.12);
        vx += (tvx - vx) * a;
        vy += (tvy - vy) * a;
        omega += (tw - omega) * a;
        x += vx * DT;
        y += vy * DT;
        heading = Angles.normalize(heading + omega * DT);
    }

    /** Index of the waypoint the robot is heading for. */
    private int waypointIndex = 0;
    /** The route that index belongs to (a new route restarts it). */
    private List<double[]> activeRoute;

    /** The waypoint to head for: moves on once the robot is within 2 in of the current one; restarts on a new route. */
    public double[] nextWaypoint(AutoShootController.Outputs out) {
        if (activeRoute != out.waypoints) {
            activeRoute = out.waypoints;
            waypointIndex = 0;
        }
        while (waypointIndex < out.waypoints.size() - 1
                && Math.hypot(out.waypoints.get(waypointIndex)[0] - x, out.waypoints.get(waypointIndex)[1] - y) < 2.0) {
            waypointIndex++;
        }
        return out.waypoints.get(waypointIndex);
    }

    /** Spins the flywheel toward the commanded speed and, while the feeder runs, releases a ball every {@link #feedSecPerBall}. */
    public void applyFlywheelAndFeeder(AutoShootController.Outputs out) {
        double target = out.flywheelTargetTps * flyMaxFrac;
        flyV += (target - flyV) * (1.0 - Math.exp(-DT / flyTauSec));
        if (out.feederOn) {
            if (Double.isNaN(firstFeedAt)) {
                firstFeedAt = t;
                flyAtFirstFeed = flyV;
            }
            if (out.flywheelTargetTps > 0 && flyV < 0.9 * out.flywheelTargetTps) {
                feederBelowSpeedSec += DT;
            }
            if (balls > 0) {
                feedProgress += DT;
                if (feedProgress >= feedSecPerBall) {
                    feedProgress = 0;
                    fire(out);
                }
            }
        }
    }

    /** One ball leaves, the flywheel dips 10% and the shot is judged; enough good shots tip the HIVE. */
    public void fire(AutoShootController.Outputs out) {
        balls--;
        shotsFired++;
        flyV *= 0.90;
        Side robotSide = robotSide();
        CellSpec aimed = field.cell(alliance, robotSide);
        double range = ShotGeometry.rangeTo(pose(), plannerCfg.launchForwardIn, plannerCfg.launchLeftIn, aimed.originX, aimed.originY);
        double aimErr = Math.abs(Math.toDegrees(ShotGeometry.aimError(pose(), plannerCfg.launchForwardIn,
                plannerCfg.launchLeftIn, aimed.originX, aimed.originY)));
        double az = Math.abs(Math.toDegrees(ShotGeometry.azimuthOffAxis(pose(), plannerCfg.launchForwardIn,
                plannerCfg.launchLeftIn, aimed)));
        boolean speedOk = flyV / 0.90 >= 0.9 * table.velocityAt(range);
        // looser than the controller's own limits: bad only if they let something clearly wrong through
        boolean geometryOk = table.inRange(range) && aimErr <= 6.0 && az <= plannerCfg.coneHalfAngleDeg + 5.0;
        if (robotSide != trueUp) {
            shotsAtDownCell++;
            return;
        }
        if (!speedOk || !geometryOk) {
            badShots++;
            return;
        }
        if (swinging()) {
            shotsIntoSwingingCell++;
            return;
        }
        shotsIntoUpCell++;
        if (flightSec <= 0.0) {
            land();
        } else {
            landings.add(t + flightSec);
        }
    }

    /** True while the HIVE is swinging down after a tip. */
    public boolean swinging() {
        return !Double.isNaN(swingStartedAt);
    }

    /** One ball has landed in the UP cell; enough balls tip the HIVE (at once or after a swing). */
    private void land() {
        hitsIntoUp++;
        if (hitsIntoUp >= tipAfterHits) {
            if (swingSec <= 0.0) {
                flip();
            } else if (!swinging()) {
                swingStartedAt = t;
            }
        }
    }

    /** Times (s) the HIVE finished tipping, in order; the camera can only confirm a tip after these. */
    public final List<Double> flipTimes = new ArrayList<Double>();

    /** The HIVE tips: the other cell is up, empty, and counts its own balls from 0. */
    private void flip() {
        flipTimes.add(t);
        hitsIntoUp = 0;
        trueUp = trueUp.opposite();
        if (tipAfterHitsLater > 0) {
            tipAfterHits = tipAfterHitsLater;
        }
    }

    /** The HIVE tips right now, as if the alliance PARTNER's volley had tipped it: the other cell is up at once and empty. */
    public void tipNow() {
        flip();
    }

    /** Lands the balls whose flight is over and ends the swing when its time is up. */
    public void landBalls() {
        for (int i = landings.size() - 1; i >= 0; i--) {
            if (landings.get(i) <= t + 1e-9) {
                landings.remove(i);
                land();
            }
        }
        if (swinging() && t >= swingStartedAt + swingSec) {
            swingStartedAt = Double.NaN;
            flip();
        }
    }

    /** Holds the button and runs until the volley is DONE or a FAULT, for up to {@code seconds}. */
    public void shoot(double seconds) {
        held = true;
        run(seconds, AutoShootController.State.DONE, AutoShootController.State.FAULT);
    }

    /** The volley ended normally. */
    public void assertDone() {
        assertEquals(last.message, AutoShootController.State.DONE, controller.state());
    }

    /** The volley ended normally with all four POLLEN in the UP cell. */
    public void assertAllScored() {
        assertDone();
        assertEquals("into the UP cell", 4, shotsIntoUpCell);
        assertEquals("bad shots", 0, badShots);
        assertEquals("at a DOWN cell", 0, shotsAtDownCell);
    }

    /** The sequence stopped for this reason. */
    public void assertFault(AutoShootController.Fault fault) {
        assertEquals(last.message, AutoShootController.State.FAULT, controller.state());
        assertEquals(fault, controller.fault());
    }

    /** Runs for up to {@code seconds}, stopping early once the controller reaches one of the given states. */
    public void run(double seconds, AutoShootController.State... until) {
        double end = t + seconds;
        while (t < end) {
            step();
            if (Arrays.asList(until).contains(controller.state())) {
                return;
            }
        }
    }
}
