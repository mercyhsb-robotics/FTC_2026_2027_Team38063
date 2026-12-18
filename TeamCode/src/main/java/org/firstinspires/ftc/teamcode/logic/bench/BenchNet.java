package org.firstinspires.ftc.teamcode.logic.bench;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.zip.CRC32;

/**
 * Small network text helpers of the bench OpModes (plain Java): same /24 subnet, a signature of a network listing (to compare a
 * listing before and after a reboot at a glance) and short text for the Driver Station screen.
 */
public final class BenchNet {
    /** Octets in an IPv4 address. */
    private static final int OCTETS = 4;
    /** Highest value of one octet. */
    private static final int OCTET_MAX = 255;

    private BenchNet() {
    }

    /** The 4 octets of a dotted IPv4 address ("172.29.1.1"), or null if it is not one. */
    public static int[] octets(String ip) {
        if (ip == null) {
            return null;
        }
        String[] parts = ip.trim().split("\\.", -1);
        if (parts.length != OCTETS) {
            return null;
        }
        int[] out = new int[OCTETS];
        for (int i = 0; i < OCTETS; i++) {
            try {
                out[i] = Integer.parseInt(parts[i]);
            } catch (NumberFormatException e) {
                return null;
            }
            if (out[i] < 0 || out[i] > OCTET_MAX) {
                return null;
            }
        }
        return out;
    }

    /** True if both are IPv4 addresses with the same first three octets (same /24, as the Limelight USB network). */
    public static boolean sameSlash24(String a, String b) {
        int[] x = octets(a);
        int[] y = octets(b);
        return x != null && y != null && x[0] == y[0] && x[1] == y[1] && x[2] == y[2];
    }

    /** "172.29.1.x" for "172.29.1.1" (for messages); the text itself if it is not an IPv4 address. */
    public static String slash24Text(String ip) {
        int[] x = octets(ip);
        return x == null ? String.valueOf(ip) : x[0] + "." + x[1] + "." + x[2] + ".x";
    }

    /** 8 hex digits that change if any line changes; the line order does not matter. */
    public static String signature(List<String> lines) {
        List<String> sorted = new ArrayList<String>(lines);
        Collections.sort(sorted);
        CRC32 crc = new CRC32();
        for (String line : sorted) {
            crc.update(line.getBytes(StandardCharsets.UTF_8));
            crc.update('\n');
        }
        return String.format(Locale.ROOT, "%08X", crc.getValue());
    }

    /**
     * One {@code ip rule} or {@code ip route show table all} line without the parts that change by themselves (the countdown of
     * "expires 1234sec" on IPv6 routes), for the routing signature.
     */
    public static String stableRouteLine(String line) {
        return line == null ? "" : line.replaceAll("\\s+expires\\s+\\S+", "").trim();
    }

    /** The text cut to at most {@code max} characters ("..." at the end if cut). */
    public static String clip(String text, int max) {
        if (text == null) {
            return "";
        }
        String oneLine = text.replace('\n', ' ').replace('\r', ' ');
        if (oneLine.length() <= max) {
            return oneLine;
        }
        return max <= "...".length() ? oneLine.substring(0, Math.max(0, max)) : oneLine.substring(0, max - "...".length()) + "...";
    }

    /** "Exception: message" (class name only) for logs; the message may be null. */
    public static String describe(Throwable t) {
        if (t == null) {
            return "";
        }
        return t.getClass().getSimpleName() + (t.getMessage() == null ? "" : ": " + t.getMessage());
    }
}
