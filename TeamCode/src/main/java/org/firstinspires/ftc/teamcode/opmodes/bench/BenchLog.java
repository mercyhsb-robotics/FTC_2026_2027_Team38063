package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.util.List;
import java.util.Locale;

import com.qualcomm.robotcore.util.RobotLog;

/**
 * The bench log: every attempt and result of a bench OpMode as one line in the robot log, tag "LLBench", with the time since the
 * OpMode's INIT (s). Same place as the action log (tag "Act"): pull /sdcard/FIRST/matchlogs/ (one file per OpMode run) or
 * /sdcard/robotControllerLog.txt from the hub, then search for "LLBench". Thread-safe; never throws.
 */
public final class BenchLog {
    /** The log tag of every bench line. */
    public static final String TAG = "LLBench";
    /** Nanoseconds in one second. */
    private static final double NANOS_PER_SEC = 1e9;

    private static volatile long startNanos = System.nanoTime();

    private BenchLog() {
    }

    /** Restarts the clock at 0 and writes a "---- what" line (call at INIT). */
    public static void start(String what) {
        startNanos = System.nanoTime();
        log("---- " + what);
    }

    /** Writes one line now. */
    public static void log(String what) {
        try {
            RobotLog.ii(TAG, "%s", String.format(Locale.ROOT, "%8.3f s %s", (System.nanoTime() - startNanos) / NANOS_PER_SEC, what));
        } catch (Throwable ignored) {
            // no Android log (unit tests): never stop an OpMode for a log line
        }
    }

    /** Writes each line with a prefix ("ifaces: eth0 up ..."). */
    public static void lines(String prefix, List<String> lines) {
        for (String line : lines) {
            log(prefix + line);
        }
    }
}
