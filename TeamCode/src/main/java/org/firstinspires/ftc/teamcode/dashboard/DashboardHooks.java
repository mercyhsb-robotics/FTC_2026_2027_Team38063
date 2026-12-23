package org.firstinspires.ftc.teamcode.dashboard;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;
import com.kinetic.KineticDrive;
import com.kinetic.KineticMechanism;
import com.kinetic.KineticOdometry;
import com.kinetic.KineticRoles;
import com.kinetic.KineticTopic;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotCounter;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The values robot code sends to the Kinetic dashboard by hand (telemetry is automatic). docs/KINETIC.md lists the topics.
 * Every method is cheap, may be called every loop, never throws, and does nothing in competition mode.
 */
public final class DashboardHooks {
    /** Limelight frame rate is averaged over this many seconds. */
    private static final double FPS_WINDOW_SEC = 1.0;
    /** Tags that corrected the pose at most this long ago (s) draw it as a tag fix on the dashboard. */
    public static final double TAG_FIX_MAX_AGE_SEC = 0.25;
    /** The route plan topic is "Field/Auto", its progress "Field/AutoStep". */
    private static final String ROUTE_TOPIC = "Auto";

    // Tabs of our Kinetic layout (assets/kinetic/layout.json); KineticLayoutTest checks the names.
    public static final String TAB_ROUTE = "Route";
    public static final String TAB_AUTO = "Auto";
    public static final String TAB_FLYWHEEL = "Flywheel";
    public static final String TAB_VISION = "Vision";
    public static final String TAB_DRIVE = "Drive";
    public static final String TAB_HEALTH = "Health";
    /** Kinetic picks its own tab at INIT too, so ours is sent again this long after INIT (ms). */
    private static final long TAB_RESEND_MS = 1000;
    /** A tab still waiting this long (ms) is dropped: its OpMode never called loopTick(). */
    private static final long TAB_FORGET_MS = 5000;

    private static String pendingTab;
    private static long tabSentMs;
    // Limelight frame rate: frame count and time at the start of the window (-1 = not started).
    private static long fpsWindowStartNanos;
    private static int fpsWindowStartFrames = -1;
    // Tag IDs last sent (null = none yet).
    private static int[] lastTagIds;
    // The route plan and the progress number last sent.
    private static volatile AutoPlan autoPlan;
    private static volatile int lastRouteStep = Integer.MIN_VALUE;
    // Route step last marked on the graphs (MAX_VALUE = done or stopped, MIN_VALUE = none yet).
    private static volatile int lastMarkedStep = Integer.MIN_VALUE;
    // Last value sent per two-way topic.
    private static final Map<String, Double> lastNumbers = new HashMap<String, Double>();
    private static final Map<String, Boolean> lastToggles = new HashMap<String, Boolean>();
    // Status last sent.
    private static String lastStatusLevel;
    private static String lastStatusText;
    // At-speed window and shot counter, both rebuilt at INIT (resetAtSpeedWindow).
    private static volatile FlywheelReady atSpeedWindow;
    private static volatile ShotCounter launchCounter;
    // Last Shooter/Shots value sent (-1 = none yet).
    private static int lastLaunchSent = -1;

    /** Topic handles with their roles, made on first use inside {@link #send}, so a Kinetic problem cannot stop the robot code. */
    private static final class Topics {
        static final KineticTopic HEADING = Kinetic.topic("Robot/HeadingDeg").role(KineticRoles.HEADING).group("Robot").units("deg");
        static final KineticOdometry ODOMETRY = Kinetic.odometry("Robot");
        static final KineticDrive DRIVE = Kinetic.drive("Drive");
        static final KineticMechanism SHOOTER = Kinetic.mechanism("Shooter").names("TargetTps", "VelocityTps", "AtSpeed").units("ticks/s");
        static final KineticTopic SHOOTER_RANGE = Kinetic.topic("Shooter/RangeIn").role(KineticRoles.TARGET_RANGE).group("Shooter").units("in");
        /** POLLEN launched in this OpMode: Kinetic's Practice Match page and shot log follow it. */
        static final KineticTopic SHOTS = Kinetic.topic("Shooter/Shots").role(KineticRoles.LAUNCH_COUNT)
                .meta(KineticRoles.META_ELEMENT, "pollen").group("Shooter");
    }

    /** Limelight topic handles. Group "Limelight" lets the Camera card draw its marker on the stream. */
    private static final class Vision {
        static final KineticTopic STATUS = limelight("status", KineticRoles.VISION_STATUS, null);
        static final KineticTopic VALID = limelight("valid", KineticRoles.VISION_VALID, null);
        static final KineticTopic AGE_MS = limelight("ageMs", KineticRoles.LATENCY_MS, "ms");
        static final KineticTopic TAG_COUNT = limelight("tagCount", KineticRoles.TAG_COUNT, null);
        static final KineticTopic TAGS = limelight("tags", KineticRoles.TAG_IDS, null);
        static final KineticTopic TX = limelight("tx", KineticRoles.TX, "deg");
        static final KineticTopic TY = limelight("ty", KineticRoles.TY, "deg");
        static final KineticTopic TA = limelight("ta", KineticRoles.TA, "%");
        static final KineticTopic TAG_ID = limelight("tagId", KineticRoles.TAG_ID, null);
        /** Floor range to the nearest tag, not the straight-line range. */
        static final KineticTopic RANGE_IN = limelight("rangeIn", KineticRoles.TARGET_RANGE, "in");
        static final KineticTopic FPS = limelight("fps", KineticRoles.FPS, "Hz");
        static final KineticTopic NEW_FRAME = Kinetic.topic("Limelight/newFrame");
        static final KineticTopic FORWARD_IN = Kinetic.topic("Limelight/forwardIn").units("in");
        static final KineticTopic LEFT_IN = Kinetic.topic("Limelight/leftIn").units("in");
        static final KineticTopic HEIGHT_IN = Kinetic.topic("Limelight/heightIn").units("in");

        private static KineticTopic limelight(String leaf, String role, String units) {
            return Kinetic.topic("Limelight/" + leaf).role(role).group("Limelight").units(units);
        }
    }

    private DashboardHooks() {
    }

    /** True while the laptop link is on (competition mode off). False if Kinetic cannot answer. */
    public static boolean linkOn() {
        try {
            return !Kinetic.isCompetitionMode();
        } catch (Throwable ignored) {
            return false;
        }
    }

    /** Runs one dashboard call: nothing in competition mode, and its errors never reach the robot code. */
    public static void send(Runnable call) {
        try {
            if (linkOn()) {
                call.run();
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ---- robot

    /** Opens one tab of our Kinetic layout. Call once in init(); {@link #loopTick} sends it again about 1 s later. */
    public static void tab(String name) {
        send(() -> {
            Kinetic.selectTab(name);
            pendingTab = name;
            tabSentMs = System.currentTimeMillis();
        });
    }

    /** Sends the INIT tab once more; one older than TAB_FORGET_MS belongs to another OpMode and is dropped. */
    private static void resendTab() {
        long age = System.currentTimeMillis() - tabSentMs;
        if (pendingTab == null || age < TAB_RESEND_MS) {
            return;
        }
        if (age < TAB_FORGET_MS) {
            Kinetic.selectTab(pendingTab);
        }
        pendingTab = null;
    }

    /** Call as the FIRST line of init_loop() and loop(): Kinetic times the loop ("Robot/LoopMs" and LoopHz). */
    public static void loopTick() {
        send(() -> {
            ControlLabels.publishIfMissed();   // labels missed at boot (competition mode was on)
            resendTab();
            Kinetic.loop();
        });
    }

    /** The status line in the app: "ok", "info", "warn" or "error", plus a short text. Sent only when it changed. */
    public static void status(String level, String text) {
        send(() -> {
            if (level.equals(lastStatusLevel) && text.equals(lastStatusText)) {
                return;
            }
            Kinetic.status(level, text);
            lastStatusLevel = level;
            lastStatusText = text;
        });
    }

    /** Heading (rad, counter-clockwise) as "Robot/HeadingDeg". OpModes that send {@link #pose} do not need it. */
    public static void heading(double headingRad) {
        send(() -> Topics.HEADING.put(Math.toDegrees(headingRad)));
    }

    /** Mecanum wheel powers (-1 to 1) for the Wheels card. */
    public static void wheels(double fl, double fr, double bl, double br) {
        send(() -> Topics.DRIVE.wheels(fl, fr, bl, br).send());
    }

    // ---- field

    /**
     * Robot pose (in, rad, field frame) and speed (in/s, in/s, rad/s; NaN = unknown, sent so an old speed never stays).
     * {@code tagsUsed} = tags that corrected this pose just now ({@link #tagsUsed}): 1 or more draws a green "tag fix".
     */
    public static void pose(Pose2 pose, double vxInS, double vyInS, double omegaRadS, int tagsUsed) {
        if (pose != null) {
            send(() -> Topics.ODOMETRY.pose(pose.x, pose.y, pose.heading).velocity(vxInS, vyInS, omegaRadS)
                    .tagsInView(Math.max(0, tagsUsed)).send());
        }
    }

    /** Tags for {@link #pose}: {@code tagCount} if the camera corrected the pose at most {@link #TAG_FIX_MAX_AGE_SEC} ago, else 0. */
    public static int tagsUsed(int tagCount, double secondsSinceCamera) {
        return secondsSinceCamera >= 0.0 && secondsSinceCamera <= TAG_FIX_MAX_AGE_SEC ? Math.max(0, tagCount) : 0;
    }

    /** Where the robot drives to now: "Field/Target", a dashed outline. */
    public static void target(Pose2 pose) {
        if (pose != null) {
            send(() -> Kinetic.targetPose(pose.x, pose.y, pose.heading));
        }
    }

    /** The start pose of the chosen autonomous route. */
    static void start(Pose2 pose) {
        if (pose != null) {
            send(() -> Kinetic.pose("Start", pose.x, pose.y, pose.heading));
        }
    }

    /** A waypoint route the robot starts following: the start pose, then each {x, y} (in). */
    public static void route(Pose2 start, List<double[]> waypoints) {
        send(() -> {
            double[] xy = new double[(waypoints.size() + 1) * 2];
            xy[0] = start.x;
            xy[1] = start.y;
            for (int i = 0; i < waypoints.size(); i++) {
                xy[2 * i + 2] = waypoints.get(i)[0];
                xy[2 * i + 3] = waypoints.get(i)[1];
            }
            Kinetic.path("Path", xy);
        });
    }

    /** One DRIVE leg (straight or curved). */
    public static void leg(DrivePath leg) {
        send(() -> Kinetic.path("Path", AutoPlan.sample(leg)));
    }

    // ---- route plan

    /**
     * Sends the chosen route as the plan "Field/Auto" and keeps it for {@link #routeProgress}. Call when the route or
     * alliance changes and at PLAY, not every loop.
     */
    public static void plan(RoutePicker.Choice c, Alliance alliance) {
        send(() -> {
            try {
                AutoPlan p = AutoPlan.of(ROUTE_TOPIC, c.analysis, c.issues, alliance);
                p.plan.send();
                autoPlan = p;
                lastRouteStep = Integer.MIN_VALUE;   // the next progress call always sends
                lastMarkedStep = Integer.MIN_VALUE;  // and marks the first step again
            } catch (RuntimeException e) {
                Kinetic.warn("dashboard", "Route plan failed: " + e);
            }
        });
    }

    /** Sends "Field/AutoStep", the plan step running now, when it changes. A route stopped early stays on its step. */
    public static void routeProgress(RouteExecutor executor) {
        send(() -> {
            if (executor == null || autoPlan == null) {
                routeStep(-1);
                return;
            }
            routeStep(autoPlan.planIndex(executor.stepIndex(), executor.phase()));
            markRouteStep(executor.stepIndex(), executor.phase());
        });
    }

    /** A labeled tick on the graphs and recordings when the route starts a new step (counted from 1), finishes or stops. */
    static void markRouteStep(int stepIndex, RouteExecutor.Phase phase) {
        send(() -> {
            boolean finished = phase == RouteExecutor.Phase.FINISHED;
            boolean done = finished || phase == RouteExecutor.Phase.STOPPED;
            int key = done ? Integer.MAX_VALUE : stepIndex;
            if (stepIndex < 0 || key == lastMarkedStep) {
                return;
            }
            lastMarkedStep = key;
            Kinetic.mark(finished ? "Auto done" : done ? "Auto stopped" : "Auto step " + (stepIndex + 1));
        });
    }

    /** Sends "Field/AutoStep" = {@code planIndex} if it changed; -1 = the route is not running. */
    public static void routeStep(int planIndex) {
        send(() -> {
            if (planIndex != lastRouteStep) {
                Kinetic.routeStep(ROUTE_TOPIC, planIndex);
                lastRouteStep = planIndex;
            }
        });
    }

    // ---- shooter

    /**
     * Flywheel target and measured speed (ticks/s), and whether it is in the at-speed window now. While {@code feeding},
     * each speed dip counts as one launched POLLEN (an estimate: no ball sensor). Called by Launcher.velocity().
     */
    public static void shooter(double targetTps, double measuredTps, boolean feeding) {
        send(() -> {
            if (atSpeedWindow == null || launchCounter == null) {
                resetAtSpeedWindow();
            }
            boolean inWindow = atSpeedWindow.rawInWindow(targetTps, measuredTps);
            Topics.SHOOTER.setpoint(targetTps).measured(measuredTps).atTarget(inWindow).send();
            if (!Double.isNaN(measuredTps)) {
                launchCounter.update(System.nanoTime() / 1e9, feeding, inWindow, targetTps, measuredTps);
                sendLaunches(launchCounter.count());
            }
        });
    }

    private static void sendLaunches(int total) {
        if (total == lastLaunchSent) {
            return;
        }
        Topics.SHOTS.put(total);
        if (total > 0 && total > lastLaunchSent) {
            Kinetic.mark("Shot " + total);   // a tick on the graphs and recordings
        }
        lastLaunchSent = total;
    }

    /** Copies the at-speed and shot-dip constants and restarts the shot count: at INIT, when the robot's own logic copies them too. */
    public static void resetAtSpeedWindow() {
        try {
            atSpeedWindow = new FlywheelReady(BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC,
                    BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS, 0.0, 0.0);
            ShotCounter c = new ShotCounter(BioBuzzConstants.Shooter.SHOT_DIP_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS,
                    BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC, BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC);
            c.start(System.nanoTime() / 1e9);
            lastLaunchSent = -1;
            launchCounter = c;
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Range (in) of the shot: the Shooter Tuner's, or the planner's. The app's shot table uses it. */
    public static void range(double rangeIn) {
        send(() -> Topics.SHOOTER_RANGE.put(rangeIn));
    }

    // ---- vision

    /** One Limelight snapshot (called by LimelightVision.read). */
    public static void vision(VisionFrame frame, int framesSeen) {
        send(() -> {
            int n = frame.tags.size();
            Vision.STATUS.put(frame.status.name());
            Vision.VALID.put(frame.usable() && n > 0);
            Vision.NEW_FRAME.put(frame.newFrame);
            Vision.AGE_MS.put(frame.ageSec * 1000.0);
            Vision.TAG_COUNT.put(n);
            if (lastTagIds == null || frame.newFrame || lastTagIds.length != n) {
                lastTagIds = new int[n];
                for (int i = 0; i < n; i++) {
                    lastTagIds[i] = frame.tags.get(i).id;
                }
                Vision.TAGS.put(lastTagIds);
            }
            TagObservation nearest = nearest(frame.tags);
            if (nearest != null) {
                Vision.TX.put(nearest.txDeg);
                Vision.TY.put(nearest.tyDeg);
                Vision.TA.put(nearest.areaPct);
                Vision.TAG_ID.put(nearest.id);
                if (nearest.hasPosition) {
                    Vision.RANGE_IN.put(nearest.horizontalRangeIn());
                    Vision.FORWARD_IN.put(nearest.forwardIn);
                    Vision.LEFT_IN.put(nearest.leftIn);
                    Vision.HEIGHT_IN.put(nearest.heightIn);
                }
            }
            countFrames(framesSeen);
        });
    }

    /** The nearest tag with a 3D position, else the first tag; null without tags. */
    private static TagObservation nearest(List<TagObservation> tags) {
        TagObservation nearest = null;
        for (TagObservation t : tags) {
            if (nearest == null || (t.hasPosition && (!nearest.hasPosition || t.horizontalRangeIn() < nearest.horizontalRangeIn()))) {
                nearest = t;
            }
        }
        return nearest;
    }

    /** Sends the frame rate once per window. */
    private static void countFrames(int framesSeen) {
        long now = System.nanoTime();
        double sec = (now - fpsWindowStartNanos) / 1.0e9;
        if (fpsWindowStartFrames >= 0 && sec < FPS_WINDOW_SEC) {
            return;
        }
        if (fpsWindowStartFrames >= 0) {
            Vision.FPS.put((framesSeen - fpsWindowStartFrames) / sec);
        }
        fpsWindowStartFrames = framesSeen;
        fpsWindowStartNanos = now;
    }

    // ---- two-way inputs (the Shooter Tuner)

    /**
     * A slider ({@code min} to {@code max} by {@code step}) both the gamepad and the dashboard can change: returns the
     * dashboard's value if it changed since the last call, else {@code robotValue} as it is. Call once per loop.
     */
    public static double syncNumber(String name, double robotValue, double min, double max, double step) {
        if (!linkOn()) {
            return robotValue;
        }
        try {
            double dash = Kinetic.number(name, robotValue, min, max, step);
            Double last = lastNumbers.get(name);
            // the dashboard clamps what it returns, so compare with the clamped last value
            double result = last != null && dash != Math.min(max, Math.max(min, last)) ? dash : robotValue;
            Kinetic.put(name, result);
            lastNumbers.put(name, result);
            return result;
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /** Same as {@link #syncNumber} for an on/off switch. */
    public static boolean syncToggle(String name, boolean robotValue) {
        if (!linkOn()) {
            return robotValue;
        }
        try {
            Boolean last = lastToggles.get(name);
            boolean dash = Kinetic.toggle(name, robotValue);
            boolean result = last != null && dash != last ? dash : robotValue;
            Kinetic.put(name, result);
            lastToggles.put(name, result);
            return result;
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /** True once each time the dashboard button is pressed. */
    public static boolean button(String name) {
        try {
            return linkOn() && Kinetic.button(name);
        } catch (Throwable ignored) {
            return false;
        }
    }
}
