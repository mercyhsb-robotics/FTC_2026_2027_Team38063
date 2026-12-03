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
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * The values robot code sends to the Kinetic dashboard by hand (telemetry is sent automatically).
 * Topics: Robot/LoopMs, Robot/Status, Robot/HeadingDeg, Robot/Velocity, Drive/*, Shooter/*, Limelight/*, Field/Robot,
 * Field/Target, Field/Start, Field/Path, Field/Auto (route plan) and Field/AutoStep (plan step now). Each has a Kinetic
 * role so the app's cards find it. The app draws the field itself.
 * Every method is cheap, safe to call every loop, never throws into robot code, and does nothing in competition mode.
 */
public final class DashboardHooks {
    /** Limelight frame rate is averaged over this many seconds. */
    private static final double FPS_WINDOW_SEC = 1.0;
    /** A Limelight frame at most this old (s) makes the robot pose a tag fix on the dashboard. */
    public static final double TAG_FIX_MAX_AGE_SEC = 0.25;
    private static final long TAG_FIX_MAX_AGE_NANOS = (long) (TAG_FIX_MAX_AGE_SEC * 1.0e9);
    /** A reported image age above this (s) is not believed (treated as 0). */
    private static final double MAX_FRAME_AGE_SEC = 10.0;
    /** A gap between loops this long or longer (s) is a pause or an OpMode switch, not a loop time; not sent. */
    public static final double MAX_LOOP_GAP_SEC = 1.0;
    private static final long MAX_LOOP_GAP_NANOS = (long) (MAX_LOOP_GAP_SEC * 1.0e9);
    /** The route plan topic: "Field/Auto", with progress in "Field/AutoStep". */
    private static final String ROUTE_TOPIC = "Auto";
    private static final int[] NO_TAGS = new int[0];

    // Limelight frame rate: frame count and time at the start of the current window (-1 = not started).
    private static long fpsWindowStartNanos;
    private static int fpsWindowStartFrames = -1;
    // Pose source: tags in the latest usable Limelight frame and when it was taken (System.nanoTime(); 0 = never).
    private static volatile int lastTagCount;
    private static volatile long lastTagNanos;
    // Tag IDs last sent (null = none yet); a new array is made only for a new frame.
    private static int[] lastTagIds;
    // The route plan last sent and the progress number last sent.
    private static volatile AutoPlan autoPlan;
    private static volatile int lastRouteStep = Integer.MIN_VALUE;
    // Last value sent per two-way topic (see syncNumber).
    private static final Map<String, Double> lastNumbers = new HashMap<String, Double>();
    private static final Map<String, Boolean> lastToggles = new HashMap<String, Boolean>();
    // Time of the last loopTick (System.nanoTime(); 0 = none yet).
    private static long lastLoopNanos;
    // Status last sent (null = none yet).
    private static String lastStatusLevel;
    private static String lastStatusText;
    // At-speed window and the 3 constants it was built from (rebuilt only when one of them changes).
    private static FlywheelReady atSpeedWindow;
    private static double windowBelowFrac = Double.NaN;
    private static double windowAboveFrac = Double.NaN;
    private static double windowFloorTps = Double.NaN;

    /**
     * Topic handles with their roles, made once on first use (inside a try block, so a Kinetic problem cannot stop the
     * robot code). Names are the same as before roles were added.
     */
    private static final class Topics {
        static final KineticTopic LOOP_MS = Kinetic.topic("Robot/LoopMs").role(KineticRoles.LOOP_TIME).units("ms");
        // Same handle and meta as the odometry heading, so the two never fight.
        static final KineticTopic HEADING = Kinetic.topic("Robot/HeadingDeg").role(KineticRoles.HEADING).group("Robot")
                .units("deg");
        static final KineticOdometry ODOMETRY = Kinetic.odometry("Robot");
        static final KineticDrive DRIVE = Kinetic.drive("Drive");
        static final KineticMechanism SHOOTER = Kinetic.mechanism("Shooter").names("TargetTps", "VelocityTps", "AtSpeed")
                .units("ticks/s");
        static final KineticTopic SHOOTER_RANGE = Kinetic.topic("Shooter/RangeIn").role(KineticRoles.TARGET_RANGE)
                .group("Shooter").units("in");
    }

    /** Limelight topic handles. Group "Limelight" lets the Camera widget draw its marker on the Limelight stream. */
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
        // Floor (horizontal) range to the nearest tag, not the straight-line range.
        static final KineticTopic RANGE_IN = limelight("rangeIn", KineticRoles.TARGET_RANGE, "in");
        static final KineticTopic FPS = limelight("fps", KineticRoles.FPS, "Hz");
        // No role: plain readouts.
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

    // ------------------------------------------------------------------------------------------------ robot

    /**
     * Loop time: call as the FIRST line of init_loop() and loop(). Sends "Robot/LoopMs" (ms since the last call). The
     * first call, and a gap of {@link #MAX_LOOP_GAP_SEC} or more, send nothing.
     */
    public static void loopTick() {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            ControlLabels.publishIfMissed(); // labels missed at boot (competition mode was on)
            long now = System.nanoTime();
            double ms = loopMs(lastLoopNanos, now);
            lastLoopNanos = now == 0L ? 1L : now;   // 0 means "none yet"
            if (!Double.isNaN(ms)) {
                Topics.LOOP_MS.put(ms);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Ms between two System.nanoTime() readings; NaN if there is no earlier reading (0) or the gap is not 0 to 1 s. */
    static double loopMs(long prevNanos, long nowNanos) {
        if (prevNanos == 0L) {
            return Double.NaN;
        }
        long gap = nowNanos - prevNanos;
        if (gap <= 0L || gap >= MAX_LOOP_GAP_NANOS) {
            return Double.NaN;
        }
        return gap / 1.0e6;
    }

    /**
     * The status line in the app ("ok", "info", "warn" or "error", plus a short text). Sends only when level or text
     * changed. Build the text only when something happens, not every loop.
     */
    public static void status(String level, String text) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (same(level, lastStatusLevel) && same(text, lastStatusText)) {
                return;
            }
            Kinetic.status(level, text);
            lastStatusLevel = level;
            lastStatusText = text;
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Same object, or equal text (null-safe). */
    private static boolean same(String a, String b) {
        return a == b || (a != null && a.equals(b));
    }

    /**
     * Robot heading from the IMU (rad, counter-clockwise): "Robot/HeadingDeg" in degrees. In Manual TeleOp this is the
     * IMU heading from the driver's zero. OpModes that send {@link #pose} get the heading from there.
     */
    public static void heading(double headingRad) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.HEADING.put(Math.toDegrees(headingRad));
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Mecanum wheel powers (-1 to 1) for the app's Drive card: "Drive/frontLeft/power" and the other 3. */
    public static void wheels(double fl, double fr, double bl, double br) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.DRIVE.wheels(fl, fr, bl, br).send();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ field

    /**
     * Robot pose (in, rad, field frame) and its speed (in/s, in/s, rad/s; field frame, NaN = unknown). Sends
     * "Field/Robot" with its tag count (tags in a Limelight frame at most TAG_FIX_MAX_AGE_SEC old, else 0),
     * "Robot/HeadingDeg" (deg) and "Robot/Velocity".
     */
    public static void pose(Pose2 pose, double vxInS, double vyInS, double omegaRadS) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (pose != null) {
                int tags = 0;
                long seen = lastTagNanos;
                if (seen != 0L && (System.nanoTime() - seen) <= TAG_FIX_MAX_AGE_NANOS) {
                    tags = lastTagCount;
                }
                // NaN speed is still sent, so an old speed never stays on the card
                Topics.ODOMETRY.pose(pose.x, pose.y, pose.heading).velocity(vxInS, vyInS, omegaRadS)
                        .tagsInView(tags).send();
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Where the robot is told to hold. */
    public static void target(Pose2 pose) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (pose != null) {
                Kinetic.pose("Target", pose.x, pose.y, pose.heading);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** The start pose of the chosen autonomous route. */
    public static void start(Pose2 pose) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            if (pose != null) {
                Kinetic.pose("Start", pose.x, pose.y, pose.heading);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** A waypoint route the robot starts following: the start pose, then each {x, y} (in). */
    public static void route(Pose2 start, List<double[]> waypoints) {
        try {
            double[] xy = new double[(waypoints.size() + 1) * 2];
            xy[0] = start.x;
            xy[1] = start.y;
            for (int i = 0; i < waypoints.size(); i++) {
                xy[2 * i + 2] = waypoints.get(i)[0];
                xy[2 * i + 3] = waypoints.get(i)[1];
            }
            Kinetic.path("Path", xy);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** One DRIVE leg (straight or curved), sampled every {@link AutoPlan#SAMPLE_IN} inches. */
    public static void leg(DrivePath leg) {
        try {
            Kinetic.path("Path", AutoPlan.sample(leg));
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ route plan

    /**
     * Sends the chosen route as the plan "Field/Auto" (see {@link AutoPlan}) and keeps it for {@link #routeProgress}.
     * Call when the route or alliance changes and once at PLAY, not every loop. {@code c} is already in that alliance's frame.
     */
    public static void plan(RoutePicker.Choice c, Alliance alliance) {
        try {
            AutoPlan p = AutoPlan.of(ROUTE_TOPIC, c.analysis, c.issues, alliance);
            p.plan.send();
            autoPlan = p;
            lastRouteStep = Integer.MIN_VALUE;   // next progress call always sends
        } catch (Throwable t) {
            try {
                Kinetic.log("warn", "dashboard", "Route plan failed: " + t);
            } catch (Throwable ignored) {
                // the dashboard is optional
            }
        }
    }

    /**
     * Sends "Field/AutoStep", the plan step running now (a route stopped early stays on its step, not "done").
     * Sends only when the step changes; call every loop while the route runs.
     */
    public static void routeProgress(RouteExecutor executor) {
        try {
            AutoPlan p = autoPlan;
            if (executor == null || p == null) {
                routeStep(-1);
                return;
            }
            // FINISHED gives the end step, STOPPED the step it stopped in
            int index = p.planIndex(executor.stepIndex(), executor.phase());
            routeStep(index);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Sends "Field/AutoStep" = {@code planIndex} if it changed; -1 = the route is not running. */
    public static void routeStep(int planIndex) {
        try {
            if (planIndex != lastRouteStep) {
                Kinetic.routeStep(ROUTE_TOPIC, planIndex);
                lastRouteStep = planIndex;
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ shooter

    /**
     * Flywheel target and measured speed (ticks/s), sent as the Kinetic mechanism "Shooter": Shooter/TargetTps,
     * Shooter/VelocityTps and Shooter/AtSpeed (in the at-speed window right now, no debounce). Called by Launcher.velocity().
     */
    public static void shooter(double targetTps, double measuredTps) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.SHOOTER.setpoint(targetTps).measured(measuredTps)
                    .atTarget(atSpeedWindow().rawInWindow(targetTps, measuredTps)).send();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** The at-speed window, rebuilt only when one of its 3 constants changed (so live-tuned limits apply). */
    private static FlywheelReady atSpeedWindow() {
        double below = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;
        double above = BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC;
        double floor = BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
        FlywheelReady w = atSpeedWindow;
        if (w == null || Double.compare(below, windowBelowFrac) != 0 || Double.compare(above, windowAboveFrac) != 0
                || Double.compare(floor, windowFloorTps) != 0) {
            w = new FlywheelReady(below, above, floor, 0.0, 0.0);
            atSpeedWindow = w;
            windowBelowFrac = below;
            windowAboveFrac = above;
            windowFloorTps = floor;
        }
        return w;
    }

    /** Range (in) the shot is labelled with: the Shooter Tuner's range, or the planner's. Used by the app's shot table. */
    public static void range(double rangeIn) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            Topics.SHOOTER_RANGE.put(rangeIn);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ vision

    /** One Limelight snapshot (called by LimelightVision.read). Tag IDs are re-sent only on a new frame. */
    public static void vision(VisionFrame frame, int framesSeen) {
        if (Kinetic.isCompetitionMode()) {
            return;
        }
        try {
            int n = frame.tags.size();
            Vision.STATUS.put(frame.status.name());
            Vision.VALID.put(frame.usable() && n > 0);
            Vision.NEW_FRAME.put(frame.newFrame);
            Vision.AGE_MS.put(frame.ageSec * 1000.0);
            Vision.TAG_COUNT.put(n);
            TagObservation nearest = null;
            for (int i = 0; i < n; i++) {
                TagObservation t = frame.tags.get(i);
                // Nearest tag with a 3D position wins; else the first tag.
                if (nearest == null || (t.hasPosition && (!nearest.hasPosition || t.horizontalRangeIn() < nearest.horizontalRangeIn()))) {
                    nearest = t;
                }
            }
            int[] last = lastTagIds;
            if (last == null || frame.newFrame || last.length != n) {
                int[] ids = n == 0 ? NO_TAGS : new int[n];
                for (int i = 0; i < n; i++) {
                    ids[i] = frame.tags.get(i).id;
                }
                lastTagIds = ids;
                Vision.TAGS.put(ids);
            }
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
            long now = System.nanoTime();
            if (frame.usable()) {
                // Pose source for pose(): when the image was taken (now minus its age) and how many tags it shows.
                double age = frame.ageSec;
                long ageNanos = (age > 0.0 && age < MAX_FRAME_AGE_SEC) ? (long) (age * 1.0e9) : 0L;
                lastTagCount = n;
                long taken = now - ageNanos;
                lastTagNanos = taken == 0L ? 1L : taken;   // 0 means "never seen"
            }
            double sec = (now - fpsWindowStartNanos) / 1.0e9;
            if (fpsWindowStartFrames < 0) {
                fpsWindowStartFrames = framesSeen;
                fpsWindowStartNanos = now;
            } else if (sec >= FPS_WINDOW_SEC) {
                Vision.FPS.put((framesSeen - fpsWindowStartFrames) / sec);
                fpsWindowStartFrames = framesSeen;
                fpsWindowStartNanos = now;
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    // ------------------------------------------------------------------------------------------------ two-way inputs

    /**
     * A number both the gamepad and the dashboard can change. Returns the dashboard's value if it changed since the last
     * call, else {@code robotValue}. Call once per loop.
     */
    public static double syncNumber(String name, double robotValue) {
        if (Kinetic.isCompetitionMode()) {
            return robotValue;
        }
        try {
            return sync(name, robotValue, Kinetic.number(name, robotValue), Double.NaN, Double.NaN);
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /**
     * Same as {@link #syncNumber(String, double)}, shown as a slider from {@code min} to {@code max} moving by
     * {@code step} (same units as the value). The dashboard cannot set a value outside the range; the robot value is
     * passed through as it is.
     */
    public static double syncNumber(String name, double robotValue, double min, double max, double step) {
        if (Kinetic.isCompetitionMode()) {
            return robotValue;
        }
        try {
            return sync(name, robotValue, Kinetic.number(name, robotValue, min, max, step), min, max);
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /** Picks the dashboard value if it moved since the last call (compared inside [min, max]; NaN = open), then sends it. */
    private static double sync(String name, double robotValue, double dash, double min, double max) {
        Double last = lastNumbers.get(name);
        // the dashboard clamps what it returns, so compare with the clamped last value
        double result = (last != null && dash != clamp(last, min, max)) ? dash : robotValue;
        Kinetic.put(name, result);
        if (last == null || last != result) {
            lastNumbers.put(name, result);
        }
        return result;
    }

    private static double clamp(double v, double min, double max) {
        if (!Double.isNaN(min) && v < min) {
            return min;
        }
        if (!Double.isNaN(max) && v > max) {
            return max;
        }
        return v;
    }

    /** Same as {@link #syncNumber} for an on/off switch. */
    public static boolean syncToggle(String name, boolean robotValue) {
        if (Kinetic.isCompetitionMode()) {
            return robotValue;
        }
        try {
            Boolean last = lastToggles.get(name);
            boolean dash = Kinetic.toggle(name, robotValue);
            boolean result = (last != null && dash != last) ? dash : robotValue;
            Kinetic.put(name, result);
            lastToggles.put(name, result);
            return result;
        } catch (Throwable ignored) {
            return robotValue;
        }
    }

    /** True once each time the dashboard button is pressed. */
    public static boolean button(String name) {
        if (Kinetic.isCompetitionMode()) {
            return false;
        }
        try {
            return Kinetic.button(name);
        } catch (Throwable ignored) {
            return false;
        }
    }
}
