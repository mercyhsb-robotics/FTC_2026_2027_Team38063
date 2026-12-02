package org.firstinspires.ftc.teamcode.dashboard;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.TagObservation;
import org.firstinspires.ftc.teamcode.autoshoot.core.VisionFrame;
import org.firstinspires.ftc.teamcode.autoshoot.routes.DrivePath;
import org.firstinspires.ftc.teamcode.autoshoot.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.autoshoot.run.RoutePicker;

/**
 * The few values the robot code sends to the Kinetic dashboard by itself (telemetry is captured automatically).
 * Every method is cheap, safe to call every loop, and never throws into robot code.
 * <p>
 * Topic names used by the app's default layout: Shooter/TargetTps, Shooter/VelocityTps, Shooter/RangeIn, Limelight/*,
 * Field/Robot (pose with its tag count: tag fix or odometry only), Field/Path, Field/Target, Field/Start, Field/Auto (the
 * chosen autonomous route plan), and Field/AutoStep (the plan step running now). The app draws the BIOBUZZ field itself
 * (generated from FieldModel), so the robot sends only what moves.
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

    // Limelight frame-rate bookkeeping.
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

    /**
     * Odometry pose (inches, radians, field frame) with its source, called by PedroDrive every loop. The 4th element is the
     * number of AprilTags in the latest usable Limelight frame if that frame is at most {@link #TAG_FIX_MAX_AGE_SEC} old
     * (the dashboard draws a tag fix), else 0 (an odometry-only estimate).
     */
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

    /** A waypoint route that PedroDrive starts following: start pose then each {x, y}. */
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
     * Sends the chosen autonomous route as the route plan "Field/Auto" (start, drive legs, intake, shoot, wait, park, and
     * end markers; see {@link AutoPlan} for how each step maps) and keeps its step table for {@link #routeProgress}. Call it
     * when the route or alliance changes and once at PLAY, not every loop. Never throws.
     *
     * @param c        the picker's choice: the route is already in the frame of {@code alliance}
     * @param alliance the alliance the route runs for (path ink)
     */
    public static void plan(RoutePicker.Choice c, Alliance alliance) {
        try {
            AutoPlan p = AutoPlan.of(ROUTE_TOPIC, c.analysis, c.issues, alliance);
            p.plan.send();
            autoPlan = p;
            lastRouteStep = Integer.MIN_VALUE;   // the next progress call sends, even if the number is the same
        } catch (Throwable t) {
            try {
                Kinetic.log("warn", "dashboard", "Route plan failed: " + t);
            } catch (Throwable ignored) {
                // the dashboard is optional
            }
        }
    }

    /**
     * Route progress "Field/AutoStep": the plan step the robot is doing now, from the executor's step index and phase (the
     * approach drive while it moves to an intake or shooting pose, the end marker once every step is done). A route stopped
     * early (the AUTO clock, no odometry) stays on the step it stopped in, so the dashboard does not show it as complete.
     * Cheap: sends only when the number changes. Call every loop while the route runs.
     */
    public static void routeProgress(RouteExecutor executor) {
        try {
            AutoPlan p = autoPlan;
            if (executor == null || p == null) {
                routeStep(-1);
                return;
            }
            // planIndex gives the end step for FINISHED (every step done) and the stopped step for STOPPED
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

    /** Flywheel target and measured speed in ticks per second. Called by Launcher.velocity(). */
    public static void shooter(double targetTps, double measuredTps) {
        Kinetic.put("Shooter/TargetTps", targetTps);
        Kinetic.put("Shooter/VelocityTps", measuredTps);
        // Inside the at-speed window right now (the OpModes add a short debounce before they feed).
        double below = targetTps * BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC + BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
        double above = targetTps * BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC + BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
        boolean atSpeed = targetTps > 0.0 && measuredTps >= targetTps - below && measuredTps <= targetTps + above;
        Kinetic.put("Shooter/AtSpeed", atSpeed);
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
            boolean valid = frame.usable() && !frame.tags.isEmpty();
            Kinetic.put("Limelight/valid", valid);
            Kinetic.put("Limelight/newFrame", frame.newFrame);
            Kinetic.put("Limelight/ageMs", frame.ageSec * 1000.0);
            Kinetic.put("Limelight/tagCount", frame.tags.size());
            String[] ids = new String[frame.tags.size()];
            TagObservation nearest = null;
            for (int i = 0; i < frame.tags.size(); i++) {
                TagObservation t = frame.tags.get(i);
                ids[i] = String.valueOf(t.id);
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
                // The pose source for pose(): when the image was taken (now minus its age) and how many tags it shows.
                double age = frame.ageSec;
                long ageNanos = (age > 0.0 && age < MAX_FRAME_AGE_SEC) ? (long) (age * 1.0e9) : 0L;
                lastTagCount = frame.tags.size();
                long taken = now - ageNanos;
                lastTagNanos = taken == 0L ? 1L : taken;   // 0 means "never seen"
            }
            if (fpsWindowStartFrames < 0) {
                fpsWindowStartFrames = framesSeen;
                fpsWindowStartNanos = now;
            } else if ((now - fpsWindowStartNanos) / 1.0e9 >= FPS_WINDOW_SEC) {
                double sec = (now - fpsWindowStartNanos) / 1.0e9;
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
     * A number that both the robot (gamepad) and the dashboard can change. Returns the value to use: the dashboard's if it
     * changed it since the last call, else {@code robotValue}. Call once per loop.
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
