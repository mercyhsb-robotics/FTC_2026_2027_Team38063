package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Locale;

/**
 * PASS or FAIL of a bench stream run: every stream must have frames, no more dropouts than allowed and the link connected for at
 * least the given share of the time. Plain Java.
 */
public final class StreamVerdict {
    private StreamVerdict() {
    }

    /** What is wrong with one stream, or "" if it passed. A null stream = the camera was never reached. */
    public static String problem(StreamStats s, double nowSec, double minConnectedFraction, int maxDropouts) {
        if (s == null) {
            return "not reached";
        }
        if (s.frames() == 0) {
            return "no frames";
        }
        int d = s.dropouts(nowSec);
        if (d > maxDropouts) {
            return d + " dropouts (limit " + maxDropouts + ")";
        }
        if (s.connectedFraction() < minConnectedFraction) {
            return String.format(Locale.ROOT, "connected %.2f%% (need %.2f%%)", s.connectedFraction() * 100.0, minConnectedFraction * 100.0);
        }
        return "";
    }

    /** "PASS", or "FAIL: name problem; name problem" for the streams that failed. names and problems have the same length. */
    public static String verdict(String[] names, String[] problems) {
        StringBuilder fails = new StringBuilder();
        for (int i = 0; i < names.length; i++) {
            if (problems[i] != null && !problems[i].isEmpty()) {
                fails.append(fails.length() == 0 ? "" : "; ").append(names[i]).append(' ').append(problems[i]);
            }
        }
        return fails.length() == 0 ? "PASS" : "FAIL: " + fails;
    }
}
