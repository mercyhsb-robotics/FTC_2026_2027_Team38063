package org.firstinspires.ftc.teamcode.logic.position;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * Decides if one odometry reading may be used, before Pedro acts on it. Pure Java (no FTC SDK).
 * <p>
 * Why: on Pinpoint firmware 3 or newer the SDK 12.0 driver (default LOCAL_TEST check) saves a failed I2C read, which the hub returns
 * as all zero bytes, as the pose (0, 0, 0). A Pinpoint that restarts (static, a loose cable, a low battery) also comes back at
 * (0, 0, 0). Pedro reads the pose and drives on it in the same {@code follower.update()}, so one such reading is a full-power turn
 * toward heading 0. This guard keeps the last good reading instead.
 * <p>
 * A reading is refused if it is not a number, the Pinpoint is not READY, it is exactly (0, 0, 0), or it is farther from the last good
 * reading than the robot can move in the time since: {@code maxSpeed x dt + slack} inches, {@code maxTurnRate x dt + slack} radians.
 */
public final class PoseGuard {
    /** The time since the last good reading counts at most this much (s). */
    static final double MAX_DT_SEC = 1.0;

    private final double maxSpeedInS;
    private final double maxTurnRadS;
    private final double slackIn;
    private final double slackRad;

    private boolean haveGood;
    private double goodX;
    private double goodY;
    private double goodHeading;
    private double goodSec;
    private String rejection = "";
    private int rejectedInARow;

    /**
     * @param maxSpeedInS fastest the robot can drive (in/s), with a margin
     * @param maxTurnDegS fastest the robot can turn (deg/s), with a margin
     * @param slackIn     extra distance allowed per reading (in)
     * @param slackDeg    extra turn allowed per reading (deg)
     */
    public PoseGuard(double maxSpeedInS, double maxTurnDegS, double slackIn, double slackDeg) {
        if (!(maxSpeedInS > 0) || !(maxTurnDegS > 0) || slackIn < 0 || slackDeg < 0) {
            throw new IllegalArgumentException("PoseGuard: speeds above 0, slack 0 or more");
        }
        this.maxSpeedInS = maxSpeedInS;
        this.maxTurnRadS = Math.toRadians(maxTurnDegS);
        this.slackIn = slackIn;
        this.slackRad = Math.toRadians(slackDeg);
    }

    /**
     * @param x       inches
     * @param y       inches
     * @param heading radians (any range)
     * @param ready   true if the Pinpoint status is READY for this reading
     * @param nowSec  a steady clock (s)
     * @return true if the reading may be used (it becomes the last good one); false to keep the last good one
     */
    public boolean check(double x, double y, double heading, boolean ready, double nowSec) {
        String why = why(x, y, heading, ready, nowSec);
        if (why == null) {
            haveGood = true;
            goodX = x;
            goodY = y;
            goodHeading = heading;
            goodSec = nowSec;
            rejection = "";
            rejectedInARow = 0;
            return true;
        }
        rejection = why;
        rejectedInARow++;
        return false;
    }

    /** The robot was told it stands here (setPose): this is the last good reading from now on. */
    public void reset(double x, double y, double heading, double nowSec) {
        haveGood = true;
        goodX = x;
        goodY = y;
        goodHeading = heading;
        goodSec = nowSec;
        rejection = "";
        rejectedInARow = 0;
    }

    /** Why the last reading was refused; "" if it was used. */
    public String rejection() {
        return rejection;
    }

    /** Readings refused in a row (0 = the last one was used). */
    public int rejectedInARow() {
        return rejectedInARow;
    }

    private String why(double x, double y, double heading, boolean ready, double nowSec) {
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(heading) || Double.isInfinite(x) || Double.isInfinite(y)
                || Double.isInfinite(heading)) {
            return "pose is not a number";
        }
        if (!ready) {
            return "Pinpoint not READY";
        }
        if (x == 0.0 && y == 0.0 && heading == 0.0) {
            return "pose is exactly (0, 0, 0): a failed read or a Pinpoint restart";
        }
        if (!haveGood) {
            return null;
        }
        double dt = Math.min(MAX_DT_SEC, Math.max(0.0, nowSec - goodSec));
        double moved = Math.hypot(x - goodX, y - goodY);
        double allowedIn = maxSpeedInS * dt + slackIn;
        if (moved > allowedIn) {
            return String.format(Locale.ROOT, "pose jumped %.1f in (at most %.1f in)", moved, allowedIn);
        }
        double turned = Math.abs(Angles.error(goodHeading, heading));
        double allowedRad = maxTurnRadS * dt + slackRad;
        if (turned > allowedRad) {
            return String.format(Locale.ROOT, "heading jumped %.0f deg (at most %.0f deg)", Math.toDegrees(turned), Math.toDegrees(allowedRad));
        }
        return null;
    }
}
