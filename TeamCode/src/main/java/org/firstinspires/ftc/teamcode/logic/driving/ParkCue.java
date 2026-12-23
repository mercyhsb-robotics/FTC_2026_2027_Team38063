package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * TeleOp end game: when to leave for PARK. It times {@link ParkAssist}'s road and shows "PARK: leave in X s", with one rumble at 0. It
 * only informs: the driver still parks.
 */
public final class ParkCue {

    /** Every number the cue uses. Units: s, in. */
    public static final class Config {
        /** TeleOp time the cue starts and the match ends (s after PLAY). */
        public double fromSec;
        public double matchEndSec;
        /** Extra time for the driver to react (s). */
        public double leadSec;
        /** Time to settle in the zone after the drive (s). */
        public double settleSec;
        /** The road is searched again at most this often (s), and only after moving this far (in). */
        public double replanSec;
        public double replanIn;
        /** At least this much of the robot (in) inside the LOADING ZONE = already parked: no rumble. */
        public double minOverlapIn;

        public static Config fromConstants() {
            Config c = new Config();
            c.fromSec = BioBuzzConstants.Light.END_GAME_FROM_SEC;
            c.matchEndSec = GameRules.TELEOP_DURATION_SEC;
            c.leadSec = AutoAimSettings.Park.PARK_CUE_LEAD_SEC;
            c.settleSec = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
            c.replanSec = AutoAimSettings.Park.PARK_CUE_REPLAN_SEC;
            c.replanIn = AutoAimSettings.Park.PARK_CUE_REPLAN_IN;
            c.minOverlapIn = AutoAimSettings.Park.MIN_OVERLAP_IN;
            return c;
        }
    }

    /** Most park spots the cue's road search checks. MEASURED: 20 give the same drive time as park assist's 150, 3-4 times faster. */
    public static final int ROUTE_CHECKS = 20;

    /** Park assist's settings with the cue's smaller road search. */
    public static ParkAssist.Config assistConfig() {
        ParkAssist.Config c = ParkAssist.Config.fromConstants();
        c.maxRouteChecks = Math.min(c.maxRouteChecks, ROUTE_CHECKS);
        return c;
    }

    private final Config cfg;
    private final TimingModel timing;
    /** Time (s) of the last road found; NaN before the first one. */
    private double driveSec = Double.NaN;
    /** When (s) and where the road was last searched, and the last road found (null = none yet). */
    private double plannedAtSec = Double.NEGATIVE_INFINITY;
    private ParkAssist.Plan lastPlan;
    private Pose2 plannedFrom;
    /** True once the rumble was given (one per match). */
    private boolean cued;
    private boolean rumbleNow;

    public ParkCue(Config cfg, TimingModel timing) {
        this.cfg = cfg;
        this.timing = timing;
    }

    /** Time (s) to drive the plan's road from {@code robot}, plus {@code settleSec}. The last leg also turns to the park heading. */
    public static double driveSeconds(Pose2 robot, ParkAssist.Plan plan, TimingModel timing, double settleSec) {
        double sec = 0.0;
        Pose2 at = robot;
        for (int i = 0; i < plan.waypoints.size(); i++) {
            double[] w = plan.waypoints.get(i);
            boolean last = i == plan.waypoints.size() - 1;
            Pose2 next = new Pose2(w[0], w[1], last ? plan.pose.heading : robot.heading);
            sec += timing.moveSeconds(at, next);
            at = next;
        }
        sec += timing.moveSeconds(at, plan.pose);      // 0 s if the road already ends there
        return sec + settleSec;
    }

    /**
     * Call every loop. {@code nowSec} = s since TeleOp PLAY; {@code pose} = field pose (null = unknown); {@code busy} = an assist drives
     * the robot: no slow road search then, the last road is timed. Returns the Driver Hub line, or "" before the end game.
     */

    public String update(double nowSec, Pose2 pose, ParkAssist assist, boolean busy) {
        rumbleNow = false;
        if (nowSec < cfg.fromSec) {
            return "";
        }
        if (pose != null) {
            if (assist.overlapIn(pose) >= cfg.minOverlapIn) {
                return "PARK: in the LOADING ZONE, stay";
            }
            boolean moved = plannedFrom == null || pose.distanceTo(plannedFrom) > cfg.replanIn;
            if (!busy && moved && nowSec - plannedAtSec >= cfg.replanSec) {
                plannedAtSec = nowSec;
                plannedFrom = pose;             // also after no road: the same place gives the same answer
                ParkAssist.Plan plan = assist.choose(pose);       // slow (tens of ms)
                if (plan != null) {
                    lastPlan = plan;
                }   // no road now: keep the last one
            }
            if (lastPlan != null) {
                driveSec = driveSeconds(pose, lastPlan, timing, cfg.settleSec);
            }
        }
        if (Double.isNaN(driveSec)) {
            return pose == null ? "PARK: no time yet (needs position)"
                    : busy ? "PARK: no time yet (an assist is driving)" : "PARK: no safe road from here yet";
        }
        double leaveIn = leaveInSec(nowSec);
        if (leaveIn <= 0.0 && !cued) {
            cued = true;
            rumbleNow = true;
        }
        return leaveIn > 0.0 ? String.format(Locale.ROOT, "PARK: leave in %.1f s (drive %.1f s)", leaveIn, driveSec)
                : String.format(Locale.ROOT, "PARK: leave NOW (drive %.1f s)", driveSec);
    }

    /** Time (s) until the robot must leave; NaN before a road was found. */
    public double leaveInSec(double nowSec) {
        return cfg.matchEndSec - nowSec - driveSec - cfg.leadSec;
    }

    /** Drive time (s) of the last road found; NaN before the first one. */
    double driveSec() {
        return driveSec;
    }

    /** True on the one loop the cue reached 0 (once per match). */
    public boolean rumbleNow() {
        return rumbleNow;
    }
}
