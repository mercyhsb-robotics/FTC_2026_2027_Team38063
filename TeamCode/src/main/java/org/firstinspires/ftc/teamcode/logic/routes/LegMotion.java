package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.List;
import java.util.Locale;

/**
 * Speed limits of one AUTO move. Loose POLLEN roll toward the flywheel (at the BACK) on a push
 * toward the FRONT, so while POLLEN are held that push is gentle. The plan, the runner, the drive
 * and the test robot share these numbers.
 */
public final class LegMotion {
    /** A front share (0-1) below this counts as sideways. */
    private static final double SOME_SHARE = 0.05;
    /**
     * Speed (in/s) a gentle stop slows to at the end point; Pedro's end brake stops the robot from
     * there.
     */
    public static final double STOP_FLOOR_IN_S = 4.0;
    private static final int ZONE_SAMPLES = 400;
    private static final int SHARE_SAMPLES = 10;
    /** Top speed (in/s). */
    public final double cruiseInS;
    /** Most speeding up at the start (in/s^2). */
    public final double startAccelInS2;
    /** Most slowing down at the end (in/s^2). */
    public final double endDecelInS2;
    /** True if the drive is held to the start or stop limit. */
    public final boolean gentleStart;
    public final boolean gentleStop;
    // speed zones: start and end along the leg (in) and top speed (in/s)
    private final double[] zoneFromIn;
    private final double[] zoneToIn;
    private final double[] zoneCapInS;

    public LegMotion(double cruiseInS, double startAccelInS2, double endDecelInS2, boolean gentleStart, boolean gentleStop) {
        this(cruiseInS, startAccelInS2, endDecelInS2, gentleStart, gentleStop, new double[0], new double[0], new double[0]);
    }

    private LegMotion(double cruiseInS, double startAccelInS2, double endDecelInS2, boolean gentleStart, boolean gentleStop,
                      double[] zoneFromIn, double[] zoneToIn, double[] zoneCapInS) {
        this.zoneFromIn = zoneFromIn;
        this.zoneToIn = zoneToIn;
        this.zoneCapInS = zoneCapInS;
        this.cruiseInS = cruiseInS;
        this.startAccelInS2 = startAccelInS2;
        this.endDecelInS2 = endDecelInS2;
        this.gentleStart = gentleStart;
        this.gentleStop = gentleStop;
    }

    /**
     * Limits of one leg: speeds in in/s, accelerations in in/s^2, {@code turnAlongRad} is the turn
     * while driving (not the pre-turn).
     */
    public static LegMotion of(DrivePath leg, boolean pollenHeld, double cruiseInS, double accelInS2, double gentleStartInS2,
                               double gentleStopInS2, double turnRateDegS, double turnAlongRad) {
        double soft = gentleStartInS2 > 0.0 ? Math.min(accelInS2, gentleStartInS2) : accelInS2;
        double brake = gentleStopInS2 > 0.0 ? Math.min(accelInS2, gentleStopInS2) : accelInS2;
        double cruise = cruiseInS;
        double turnDeg = Math.toDegrees(Math.abs(turnAlongRad));
        if (turnDeg > 1e-6 && leg.length() > 1e-6 && turnRateDegS > 0.0) {
            cruise = Math.min(cruise, leg.length() * turnRateDegS / turnDeg);
        }
        double rampIn = Math.min(leg.length(), cruise * cruise / (2.0 * soft));
        double stopIn = Math.min(leg.length(), cruise * cruise / (2.0 * brake));
        double frontAtStart = mostFront(leg, 0.0, rampIn, 1.0);
        double frontAtEnd = -mostFront(leg, leg.length() - stopIn, leg.length(), -1.0);
        double start = accelInS2;
        double end = accelInS2;
        boolean gentleStart = pollenHeld && frontAtStart > SOME_SHARE;
        boolean gentleStop = pollenHeld && frontAtEnd < -SOME_SHARE && leg.stop() != LegStop.QUICK;
        if (gentleStart) {
            start = Math.min(accelInS2, soft / frontAtStart);       // speeding up front first
        }
        if (gentleStop) {
            end = Math.min(accelInS2, brake / -frontAtEnd);         // stopping while backing
        }
        if (leg.stop() == LegStop.GENTLE) {
            end = Math.min(end, brake);                             // a GENTLE leg stops on the spot
            gentleStop = true;
        }
        List<PathPlan.SpeedZone> zones = leg.plan().speedZones();
        double[] from = new double[zones.size()];
        double[] to = new double[zones.size()];
        double[] cap = new double[zones.size()];
        for (int i = 0; i < zones.size(); i++) {
            from[i] = zones.get(i).from * leg.length();
            to[i] = zones.get(i).to * leg.length();
            cap[i] = Math.min(cruise, cruiseInS * zones.get(i).speedFraction);
        }
        return new LegMotion(cruise, start, end, gentleStart, gentleStop, from, to, cap);
    }

    public boolean hasZones() {
        return zoneCapInS.length > 0;
    }

    /**
     * Speed-zone limit (in/s) at {@code alongIn}, with the slow-down before each zone; infinity if
     * none.
     */
    public double zoneCapInS(double alongIn) {
        double cap = Double.POSITIVE_INFINITY;
        for (int i = 0; i < zoneCapInS.length; i++) {
            if (alongIn >= zoneFromIn[i] && alongIn <= zoneToIn[i]) {
                cap = Math.min(cap, zoneCapInS[i]);
            } else if (alongIn < zoneFromIn[i]) {
                double v = zoneCapInS[i];
                cap = Math.min(cap, Math.sqrt(v * v + 2.0 * endDecelInS2 * (zoneFromIn[i] - alongIn)));
            }
        }
        return cap;
    }

    /** Extra time (s) the speed zones add. */
    private double zoneSeconds(double distanceIn, double peak) {
        double extra = 0.0;
        for (int i = 0; i < zoneCapInS.length; i++) {
            double v = zoneCapInS[i];
            double len = Math.max(0.0, Math.min(zoneToIn[i], distanceIn) - zoneFromIn[i]);
            if (v >= peak - 1e-9 || len <= 0.0) {
                continue;
            }
            extra += len * (1.0 / v - 1.0 / peak);
            extra += (peak - v) * (peak - v) / (2.0 * peak) * (1.0 / endDecelInS2 + 1.0 / startAccelInS2);
        }
        return extra;
    }

    /** Largest {@code sign} x front share between two arc lengths (in). */
    private static double mostFront(DrivePath leg, double fromIn, double toIn, double sign) {
        double best = Double.NEGATIVE_INFINITY;
        for (int i = 0; i <= SHARE_SAMPLES; i++) {
            best = Math.max(best, sign * frontShare(leg, fromIn + (toIn - fromIn) * i / (double) SHARE_SAMPLES));
        }
        return best;
    }

    /**
     * Share of the move toward the FRONT at arc length {@code s}: +1 front first, -1 backing, 0
     * sideways.
     */
    public static double frontShare(DrivePath leg, double s) {
        if (leg.length() < 1e-6) {
            return 0.0;
        }
        return Math.cos(leg.directionAt(s) - leg.headingAt(s));
    }

    /** Speed limit (in/s) {@code elapsedSec} after starting at {@code startSpeedInS}. */
    public double rampCapInS(double elapsedSec, double startSpeedInS) {
        return Math.min(cruiseInS, Math.max(0.0, startSpeedInS) + startAccelInS2 * Math.max(0.0, elapsedSec));
    }

    /** Speed limit (in/s) of a gentle stop with {@code remainingIn} to go. */
    public double stopCapInS(double remainingIn) {
        double end = endSpeedInS();
        return Math.sqrt(end * end + 2.0 * endDecelInS2 * Math.max(0.0, remainingIn));
    }

    /** Speed (in/s) at the end point before the end brake. */
    public double endSpeedInS() {
        return gentleStop ? Math.min(STOP_FLOOR_IN_S, cruiseInS) : 0.0;
    }

    /** Time (s) to drive {@code distanceIn} from rest; the end brake counts as no time. */
    public double seconds(double distanceIn) {
        if (distanceIn <= 1e-9) {
            return 0.0;
        }
        return plainSeconds(distanceIn) + zoneSeconds(distanceIn, peakSpeed(distanceIn));
    }

    private double plainSeconds(double distanceIn) {
        double peak = peakSpeed(distanceIn);
        double end = Math.min(endSpeedInS(), peak);
        double up = peak * peak / (2.0 * startAccelInS2);
        double down = (peak * peak - end * end) / (2.0 * endDecelInS2);
        return peak / startAccelInS2 + (peak - end) / endDecelInS2 + Math.max(0.0, distanceIn - up - down) / peak;
    }

    /** Distance (in) covered {@code sec} seconds into a move of {@code distanceIn}. */
    public double distanceAfter(double distanceIn, double sec) {
        if (sec <= 0.0 || distanceIn <= 1e-9) {
            return 0.0;
        }
        double total = seconds(distanceIn);
        if (sec >= total) {
            return distanceIn;
        }
        if (hasZones()) {
            return zonedDistanceAfter(distanceIn, sec, total);
        }
        sec *= plainSeconds(distanceIn) / total;
        total = plainSeconds(distanceIn);
        double peak = peakSpeed(distanceIn);
        double end = Math.min(endSpeedInS(), peak);
        double upSec = peak / startAccelInS2;
        double downSec = (peak - end) / endDecelInS2;
        if (sec <= upSec) {
            return 0.5 * startAccelInS2 * sec * sec;
        }
        double left = total - sec;
        if (left <= downSec) {
            return distanceIn - (end * left + 0.5 * endDecelInS2 * left * left);
        }
        return 0.5 * startAccelInS2 * upSec * upSec + peak * (sec - upSec);
    }

    /**
     * With speed zones: step through the speed limit along the leg, then scale to {@link #seconds}
     * (a plain stretch would slow the whole leg).
     */
    private double zonedDistanceAfter(double distanceIn, double sec, double total) {
        double ds = distanceIn / ZONE_SAMPLES;
        double[] dt = new double[ZONE_SAMPLES];
        double sum = 0.0;
        for (int i = 0; i < ZONE_SAMPLES; i++) {
            double at = (i + 0.5) * ds;
            double v = Math.min(Math.min(cruiseInS, Math.sqrt(2.0 * startAccelInS2 * at)), Math.min(zoneCapInS(at), stopCapInS(distanceIn - at)));
            for (int k = 0; k < zoneCapInS.length; k++) {
                if (at > zoneToIn[k]) {
                    v = Math.min(v, Math.sqrt(zoneCapInS[k] * zoneCapInS[k] + 2.0 * startAccelInS2 * (at - zoneToIn[k])));
                }
            }
            dt[i] = ds / Math.max(v, 1e-6);
            sum += dt[i];
        }
        double want = sec * sum / total;
        double t = 0.0;
        for (int i = 0; i < ZONE_SAMPLES; i++) {
            if (t + dt[i] >= want) {
                return (i + (want - t) / dt[i]) * ds;
            }
            t += dt[i];
        }
        return distanceIn;
    }

    /** Top speed (in/s): the cruise speed, or less if the move is too short. */
    private double peakSpeed(double distanceIn) {
        double a1 = startAccelInS2;
        double a2 = endDecelInS2;
        double end = endSpeedInS();
        double v = cruiseInS;
        if (distanceIn >= v * v / (2.0 * a1) + (v * v - end * end) / (2.0 * a2)) {
            return v;
        }
        double peak = Math.sqrt((distanceIn + end * end / (2.0 * a2)) * 2.0 * a1 * a2 / (a1 + a2));
        // never faster than the end speed: speed up all the way
        return peak >= end ? peak : Math.sqrt(2.0 * a1 * distanceIn);
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "cruise %.1f in/s, start %.0f in/s^2%s, stop %.0f in/s^2%s%s", cruiseInS, startAccelInS2,
                gentleStart ? " (gentle)" : "", endDecelInS2, gentleStop ? " (gentle)" : "",
                hasZones() ? ", " + zoneCapInS.length + " speed zone(s)" : "");
    }
}
