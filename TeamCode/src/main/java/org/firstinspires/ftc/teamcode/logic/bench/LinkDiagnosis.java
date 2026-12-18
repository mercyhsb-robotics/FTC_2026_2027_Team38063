package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.Locale;

/**
 * Why a camera could not be read, in the first step that failed: "no interface" (no second USB network interface came up),
 * "no address" (it is there but has no address on the camera's subnet), "no route" (no route to the camera's subnet),
 * "route but no reply" (the way is there, the camera does not answer) or "reply but bad data" (it answers, but not with a
 * /results JSON reply). A good reply means nothing failed (""). Plain Java.
 */
public final class LinkDiagnosis {
    public static final String NO_INTERFACE = "no interface";
    public static final String NO_ADDRESS = "no address";
    public static final String NO_ROUTE = "no route";
    public static final String NO_REPLY = "route but no reply";
    public static final String BAD_DATA = "reply but bad data";

    /** Reply outcomes, worst first (a bigger number is a better outcome). */
    public static final int REPLY_NONE = 0;
    public static final int REPLY_BAD = 1;
    public static final int REPLY_GOOD = 2;

    /** HTTP status of a good reply. */
    private static final int HTTP_OK = 200;
    /**
     * Name starts of a USB network interface a camera may bring up on Android ("eth1", "usb0", "rndis0", "enx..."). A guess from
     * the usual Linux names; the log lists every interface, so a camera on another name is still visible there.
     */
    private static final String[] CAMERA_IFACE_STARTS = {"eth", "usb", "rndis", "enx"};

    private LinkDiagnosis() {
    }

    /** Outcome of one GET: no reply (HTTP code below 0), a good reply (HTTP 200 with a JSON object) or a bad one. */
    public static int reply(int httpCode, boolean jsonObject) {
        if (httpCode < 0) {
            return REPLY_NONE;
        }
        return httpCode == HTTP_OK && jsonObject ? REPLY_GOOD : REPLY_BAD;
    }

    /** True if the name looks like a USB network interface (see CAMERA_IFACE_STARTS). */
    public static boolean cameraLike(String iface) {
        if (iface == null) {
            return false;
        }
        String lower = iface.toLowerCase(Locale.ROOT);
        for (String start : CAMERA_IFACE_STARTS) {
            if (lower.startsWith(start)) {
                return true;
            }
        }
        return false;
    }

    /**
     * The reason, or "" if the reply was good. {@code iface}: a camera-like interface other than LL #1's is up; {@code address}: we
     * have an address on the camera's subnet (implies an interface); {@code route}: a non-default route covers the camera;
     * {@code reply}: the best REPLY_ outcome. A reply proves the way works even when no route was visible, so it is checked first.
     */
    public static String classify(boolean iface, boolean address, boolean route, int reply) {
        if (reply >= REPLY_GOOD) {
            return "";
        }
        if (reply == REPLY_BAD) {
            return BAD_DATA;
        }
        if (!address) {
            return iface ? NO_ADDRESS : NO_INTERFACE;
        }
        return route ? NO_REPLY : NO_ROUTE;
    }

    /** "none", "bad" or "good" for the log. */
    public static String replyText(int reply) {
        return reply >= REPLY_GOOD ? "good" : reply == REPLY_BAD ? "bad" : "none";
    }
}
