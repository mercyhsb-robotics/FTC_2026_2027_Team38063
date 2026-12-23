package org.firstinspires.ftc.teamcode.hardware;

import android.content.Context;

import com.kinetic.Kinetic;
import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.dashboard.EventLog;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/**
 * One match log line (tag "Act") each time something changes (command, button, state), with the time (s) since start and the pose
 * (in, in, deg). Hub folder: /sdcard/FIRST/matchlogs/. Every INIT starts a new log. Never throws.
 */
public final class ActionLog {
    private static final double NANOS_PER_SEC = 1e9;
    private static final String TAG = "Act";
    private static final String POSE_TAG = "PoseCmp";
    /** A stick counts as moved past this (0-1). */
    private static final double STICK_MOVED = 0.1;
    /** At most this many lines a second also go to the Kinetic log (the robot log gets every line). */
    private static final int KINETIC_LINES_PER_SEC = 10;

    private static long kineticSecond;
    private static int kineticLines;
    private static long startNanos = System.nanoTime();
    private static Pose2 pose;
    private static boolean poseKnown;
    private static final Map<String, String> LAST = new HashMap<String, String>();
    private static final java.util.regex.Pattern NUMBER = java.util.regex.Pattern.compile("[0-9]+(\\.[0-9]+)?");
    /** The OpMode manager {@link #register} listens to (a robot restart makes a new one). */
    private static OpModeManagerImpl hooked;

    private ActionLog() {
    }

    /** The SDK calls this once at startup, so every OpMode's INIT starts a new log. */
    @OnCreateEventLoop
    public static void register(Context context, FtcEventLoop eventLoop) {
        try {
            final OpModeManagerImpl manager = eventLoop.getOpModeManager();
            if (manager == null || manager == hooked) {
                return;
            }
            hooked = manager;
            manager.registerListener(new OpModeManagerNotifier.Notifications() {
                @Override
                public void onOpModePreInit(OpMode opMode) {
                    try {
                        String name = manager.getActiveOpModeName();
                        if (!OpModeManagerImpl.DEFAULT_OP_MODE_NAME.equals(name)) {   // not the idle "stop" OpMode
                            start(name + ": INIT");
                        }
                    } catch (Throwable ignored) {
                        // never stop an OpMode for a log line
                    }
                }

                @Override
                public void onOpModePreStart(OpMode opMode) {
                }

                @Override
                public void onOpModePostStop(OpMode opMode) {
                }
            });
        } catch (Throwable ignored) {
            // no event loop: the OpModes' own start() calls still work
        }
    }

    /** Starts a new log: clock 0, no pose, every value counts as new. */
    public static void start(String what) {
        startNanos = System.nanoTime();
        LAST.clear();
        pose = null;
        poseKnown = false;
        log("---- " + what);
    }

    /** The robot's pose for the next lines (in, in, rad); null = unknown. */
    public static void pose(Pose2 p) {
        pose = p;
        poseKnown = true;
    }

    private static String poseText() {
        if (!poseKnown) {
            return "";
        }
        return pose == null ? " @?" : String.format(Locale.ROOT, " @(%.1f, %.1f, %.0f deg)", pose.x, pose.y, Math.toDegrees(pose.heading));
    }

    private static double seconds() {
        return (System.nanoTime() - startNanos) / NANOS_PER_SEC;
    }

    /** Writes one line now. */
    public static void log(String what) {
        try {
            RobotLog.ii(TAG, String.format(Locale.ROOT, "%7.2f s %s%s", seconds(), what, poseText()));
            if (!Kinetic.isCompetitionMode()) {
                toKinetic(what + poseText());
            }
        } catch (Throwable ignored) {
            // no Android log (unit tests): never stop the robot for a log line
        }
    }

    /** The same line in the Kinetic log, rate limited so a loop that fails every time cannot flood it. */
    private static synchronized void toKinetic(String line) {
        long second = (long) (System.nanoTime() / NANOS_PER_SEC);
        if (second != kineticSecond) {
            kineticSecond = second;
            kineticLines = 0;
        }
        if (++kineticLines <= KINETIC_LINES_PER_SEC) {
            EventLog.event("info", "action", line);
        }
    }

    /** One pose-filter comparison line (tag "PoseCmp"; tools/compare-pose-logs.py reads them). */
    public static void poseCompare(String what) {
        try {
            RobotLog.ii(POSE_TAG, String.format(Locale.ROOT, "%7.2f s %s", seconds(), what));
        } catch (Throwable ignored) {
            // never stop the robot for a log line
        }
    }

    /** Writes "key: value" only if the value changed since the last call with this key. */
    public static void change(String key, String value) {
        change(key, value, "");
    }

    /** As {@link #change(String, String)}; {@code detail} is added to the line but not compared. */
    public static void change(String key, String value, String detail) {
        if (!value.equals(LAST.put(key, value))) {
            log(key + ": " + value + detail);
        }
    }

    /** For text with live numbers in it: written only when the words change. */
    public static void changeWords(String key, String value) {
        String words = NUMBER.matcher(value).replaceAll("#");
        if (!words.equals(LAST.put(key + " (words)", words))) {
            log(key + ": " + value);
        }
    }

    /** Logs a gamepad's button changes, and when a stick starts or stops moving. */
    public static void gamepad(String name, Gamepad g) {
        if (g == null) {
            return;
        }
        StringBuilder held = new StringBuilder();
        for (Button b : Button.values()) {
            boolean down;
            try {
                down = GamepadButtons.pressed(g, b);
            } catch (RuntimeException e) {
                continue;
            }
            if (down) {
                held.append(held.length() == 0 ? "" : ", ").append(b.name());
            }
        }
        change(name + " buttons", held.length() == 0 ? "none" : held.toString());
        boolean left = Math.abs(g.left_stick_x) > STICK_MOVED || Math.abs(g.left_stick_y) > STICK_MOVED;
        boolean right = Math.abs(g.right_stick_x) > STICK_MOVED || Math.abs(g.right_stick_y) > STICK_MOVED;
        change(name + " sticks", (left ? "left moving" : "left still") + ", " + (right ? "right moving" : "right still"));
    }
}
