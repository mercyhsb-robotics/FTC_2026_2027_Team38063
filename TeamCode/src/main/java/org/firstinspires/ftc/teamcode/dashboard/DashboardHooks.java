package org.firstinspires.ftc.teamcode.dashboard;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;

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
 * Topics: Shooter/*, Limelight/*, Field/Robot, Field/Target, Field/Start, Field/Path, Field/Auto (route plan) and
 * Field/AutoStep (plan step now). The app draws the field itself.
 * Every method is cheap, safe to call every loop, and never throws into robot code.
 */
public final class DashboardHooks {
    /** Limelight frame rate is averaged over this many seconds. */
    private static final double FPS_WINDOW_SEC = 1.0;
    /** A Limelight frame at most this old (s) makes the robot pose a tag fix on the dashboard. */
    public static final double TAG_FIX_MAX_AGE_SEC = 0.25;
    private static final long TAG_FIX_MAX_AGE_NANOS = (long) (TAG_FIX_MAX_AGE_SEC * 1.0e9);
    /** A reported image age above this (s) is not believed (treated as 0). */
    private static final double MAX_FRAME_AGE_SEC = 10.0;
    /** The route plan topic: "Field/Auto", with progress in "Field/AutoStep". */
    private static final String ROUTE_TOPIC = "Auto";

    // Limelight frame rate: frame count and time at the start of the current window (-1 = not started).
    private static long fpsWindowStartNanos;
    private static int fpsWindowStartFrames = -1;
    // Pose source: tags in the latest usable Limelight frame and when it was taken (System.nanoTime(); 0 = never).
    private static volatile int lastTagCount;
    private static volatile long lastTagNanos;
    // The route plan last sent and the progress number last sent.
    private static volatile AutoPlan autoPlan;
    private static volatile int lastRouteStep = Integer.MIN_VALUE;
    // Last value sent per two-way topic (see syncNumber).
    private static final Map<String, Double> lastNumbers = new HashMap<String, Double>();
    private static final Map<String, Boolean> lastToggles = new HashMap<String, Boolean>();

    private DashboardHooks() {
    }

    // ------------------------------------------------------------------------------------------------ field

    /** Robot pose (in, rad, field frame) and its tag count: tags in a Limelight frame at most TAG_FIX_MAX_AGE_SEC old, else 0. */
    public static void pose(Pose2 pose) {
        try {
            if (pose != null) {
                int tags = 0;
                long seen = lastTagNanos;
                if (seen != 0L && (System.nanoTime() - seen) <= TAG_FIX_MAX_AGE_NANOS) {
                    tags = lastTagCount;
                }
                Kinetic.pose("Robot", pose.x, pose.y, pose.heading, tags);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Where the robot is told to hold. */
    public static void target(Pose2 pose) {
        if (pose != null) {
            Kinetic.pose("Target", pose.x, pose.y, pose.heading);
        }
    }

    /** The start pose of the chosen autonomous route. */
    public static void start(Pose2 pose) {
        if (pose != null) {
            Kinetic.pose("Start", pose.x, pose.y, pose.heading);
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

    /** Flywheel target and measured speed (ticks/s). Called by Launcher.velocity(). */
    public static void shooter(double targetTps, double measuredTps) {
        Kinetic.put("Shooter/TargetTps", targetTps);
        Kinetic.put("Shooter/VelocityTps", measuredTps);
        // In the at-speed window right now, with no debounce. Built each call so live-tuned limits apply.
        FlywheelReady window = new FlywheelReady(BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC,
                BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS, 0.0, 0.0);
        Kinetic.put("Shooter/AtSpeed", window.rawInWindow(targetTps, measuredTps));
    }

    /** Range (in) the shot is labelled with: the Shooter Tuner's range, or the planner's. */
    public static void range(double rangeIn) {
        Kinetic.put("Shooter/RangeIn", rangeIn);
    }

    // ------------------------------------------------------------------------------------------------ vision

    /** One Limelight snapshot (called by LimelightVision.read). */
    public static void vision(VisionFrame frame, int framesSeen) {
        try {
            Kinetic.put("Limelight/status", frame.status.name());
            Kinetic.put("Limelight/valid", frame.usable() && !frame.tags.isEmpty());
            Kinetic.put("Limelight/newFrame", frame.newFrame);
            Kinetic.put("Limelight/ageMs", frame.ageSec * 1000.0);
            Kinetic.put("Limelight/tagCount", frame.tags.size());
            String[] ids = new String[frame.tags.size()];
            TagObservation nearest = null;
            for (int i = 0; i < frame.tags.size(); i++) {
                TagObservation t = frame.tags.get(i);
                ids[i] = String.valueOf(t.id);
                // Nearest tag with a 3D position wins; else the first tag.
                if (nearest == null || (t.hasPosition && (!nearest.hasPosition || t.horizontalRangeIn() < nearest.horizontalRangeIn()))) {
                    nearest = t;
                }
            }
            Kinetic.put("Limelight/tags", ids);
            if (nearest != null) {
                Kinetic.put("Limelight/tx", nearest.txDeg);
                Kinetic.put("Limelight/ty", nearest.tyDeg);
                Kinetic.put("Limelight/ta", nearest.areaPct);
                Kinetic.put("Limelight/tagId", nearest.id);
                if (nearest.hasPosition) {
                    Kinetic.put("Limelight/rangeIn", nearest.horizontalRangeIn());
                    Kinetic.put("Limelight/forwardIn", nearest.forwardIn);
                    Kinetic.put("Limelight/leftIn", nearest.leftIn);
                    Kinetic.put("Limelight/heightIn", nearest.heightIn);
                }
            }
            long now = System.nanoTime();
            if (frame.usable()) {
                // Pose source for pose(): when the image was taken (now minus its age) and how many tags it shows.
                double age = frame.ageSec;
                long ageNanos = (age > 0.0 && age < MAX_FRAME_AGE_SEC) ? (long) (age * 1.0e9) : 0L;
                lastTagCount = frame.tags.size();
                long taken = now - ageNanos;
                lastTagNanos = taken == 0L ? 1L : taken;   // 0 means "never seen"
            }
            double sec = (now - fpsWindowStartNanos) / 1.0e9;
            if (fpsWindowStartFrames < 0) {
                fpsWindowStartFrames = framesSeen;
                fpsWindowStartNanos = now;
            } else if (sec >= FPS_WINDOW_SEC) {
                Kinetic.put("Limelight/fps", (framesSeen - fpsWindowStartFrames) / sec);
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
        Double last = lastNumbers.get(name);
        double dash = Kinetic.number(name, robotValue);
        double result = (last != null && dash != last) ? dash : robotValue;
        Kinetic.put(name, result);
        lastNumbers.put(name, result);
        return result;
    }

    /** Same as {@link #syncNumber} for an on/off switch. */
    public static boolean syncToggle(String name, boolean robotValue) {
        Boolean last = lastToggles.get(name);
        boolean dash = Kinetic.toggle(name, robotValue);
        boolean result = (last != null && dash != last) ? dash : robotValue;
        Kinetic.put(name, result);
        lastToggles.put(name, result);
        return result;
    }

    /** True once each time the dashboard button is pressed. */
    public static boolean button(String name) {
        return Kinetic.button(name);
    }
}
