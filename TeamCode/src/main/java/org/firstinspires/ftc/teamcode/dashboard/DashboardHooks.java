package org.firstinspires.ftc.teamcode.dashboard;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Point2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.TagObservation;
import org.firstinspires.ftc.teamcode.autoshoot.core.VisionFrame;
import org.firstinspires.ftc.teamcode.autoshoot.routes.DrivePath;

/**
 * The few values the robot code sends to the Kinetic dashboard by itself (telemetry is captured automatically).
 * Every method is cheap, safe to call every loop, and never throws into robot code.
 * <p>
 * Topic names used by the app's default layout: Shooter/TargetTps, Shooter/VelocityTps, Shooter/RangeIn, Limelight/*,
 * Field/Robot (pose), Field/Path, Field/Target, and Field/Start. The app draws the BIOBUZZ field itself (generated from
 * FieldModel), so the robot sends only what moves.
 */
public final class DashboardHooks {
    /** Inches between the points sent for a curved DRIVE leg. */
    private static final double LEG_SAMPLE_IN = 2.0;
    /** Upper bound on points sent for one leg. */
    private static final int LEG_MAX_POINTS = 200;
    /** Limelight frame rate is averaged over this many seconds. */
    private static final double FPS_WINDOW_SEC = 1.0;

    // Limelight frame-rate bookkeeping.
    private static long fpsWindowStartNanos;
    private static int fpsWindowStartFrames = -1;
    // Last value sent per two-way topic (see syncNumber).
    private static final Map<String, Double> lastNumbers = new HashMap<String, Double>();
    private static final Map<String, Boolean> lastToggles = new HashMap<String, Boolean>();

    private DashboardHooks() {
    }

    // ------------------------------------------------------------------------------------------------ field

    /** Odometry pose (inches, radians, field frame). Called by PedroDrive every loop. */
    public static void pose(Pose2 pose) {
        if (pose != null) {
            Kinetic.pose("Robot", pose.x, pose.y, pose.heading);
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

    /** One DRIVE leg (straight or curved), sampled every LEG_SAMPLE_IN inches. */
    public static void leg(DrivePath leg) {
        try {
            int n = (int) Math.min(LEG_MAX_POINTS, Math.max(2, Math.ceil(leg.length() / LEG_SAMPLE_IN) + 1));
            double[] xy = new double[n * 2];
            for (int i = 0; i < n; i++) {
                Point2 p = leg.pointAt(leg.length() * i / (n - 1));
                xy[2 * i] = p.x;
                xy[2 * i + 1] = p.y;
            }
            Kinetic.path("Path", xy);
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
