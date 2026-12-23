package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Where the shovel may be after a FLOWER collect (still out or swinging in), checked against walls,
 * HIVE and FLOWER plates. Shared by the checker, the plan and the wall guard.
 */
public final class ShovelClearance {
    public static final int FIELD_WALL = -1;
    /** The HIVE frame; 0 and up is that FLOWER's plate. */
    public static final int HIVE = -2;
    /** Sample steps at the start of a leg. */
    static final double TURN_STEP_DEG = 2.0;
    static final double STEP_IN = 0.25;
    /** Longest stay-down the plan works out (s): Kinetic's max of Shovel.AUTO_STOW_DELAY_SEC. */
    public static final double STAY_DOWN_CAP_SEC = 2.0;
    private static final double EPS = 1e-9;

    private ShovelClearance() {
    }

    /** Gap (in) from the shovel's swing envelope to one obstacle; negative = into it. */
    public static final class Gap {
        public final double gapIn;
        public final int obstacle;

        Gap(double gapIn, int obstacle) {
            this.gapIn = gapIn;
            this.obstacle = obstacle;
        }

        public String what() {
            return name(obstacle);
        }
    }

    public static String name(int obstacle) {
        return obstacle == FIELD_WALL ? "the field wall" : obstacle == HIVE ? "the HIVE" : "FLOWER " + (obstacle + 1);
    }

    public static Gap gapAt(AllianceField f, Pose2 p, int obstacle) {
        return new Gap(gap(f, Footprint.shovelSwing(p), obstacle), obstacle);
    }

    private static double gap(AllianceField f, Footprint swing, int obstacle) {
        if (obstacle == FIELD_WALL) {
            return -swing.signedOvershoot(f.fieldRect());
        }
        if (obstacle == HIVE) {
            return swing.signedGap(f.hiveFrame());
        }
        return swing.signedGap(f.flowerPlate(obstacle));
    }

    /** Nearest obstacle at {@code p}, leaving out FLOWER {@code skipFlower} (-1 = none). */
    public static Gap nearest(AllianceField f, Pose2 p, int skipFlower) {
        Footprint swing = Footprint.shovelSwing(p);
        Gap best = new Gap(gap(f, swing, FIELD_WALL), FIELD_WALL);
        double hive = gap(f, swing, HIVE);
        if (hive < best.gapIn) {
            best = new Gap(hive, HIVE);
        }
        for (int i = 0; i < f.flowerPlates().size(); i++) {
            if (i == skipFlower) {
                continue;
            }
            double g = gap(f, swing, i);
            if (g < best.gapIn) {
                best = new Gap(g, i);
            }
        }
        return best;
    }

    /**
     * What the swinging shovel at {@code p} comes within {@code Shovel.WALL_GUARD_MARGIN_IN} of,
     * except FLOWER {@code skipFlower}; empty = clear.
     */
    public static List<String> swingHits(AllianceField f, int skipFlower, Pose2 p) {
        double margin = BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN;
        Footprint swing = Footprint.shovelSwing(p);
        List<String> hits = new ArrayList<String>();
        if (-swing.signedOvershoot(f.fieldRect()) < margin - EPS) {
            hits.add("the field wall");
        }
        if (swing.signedGap(f.hiveKeepOut()) < -EPS || swing.signedGap(f.hiveFrame()) < margin - EPS) {
            hits.add("the HIVE keep-out");
        }
        for (int i = 0; i < f.flowerPlates().size(); i++) {
            if (i != skipFlower && (swing.signedGap(f.flowerKeepOut(i)) < -EPS || swing.signedGap(f.flowerPlate(i)) < margin - EPS)) {
                hits.add("FLOWER " + (i + 1));
            }
        }
        return hits;
    }

    /** Poses the robot may reach in the first {@code sec} of a leg from rest. */
    public static List<Pose2> legStartPoses(DrivePath leg, double sec) {
        List<Pose2> out = new ArrayList<Pose2>(leg.turnInPlaceSamples(Math.toRadians(TURN_STEP_DEG)));
        double firstIn = Math.min(leg.length(), reachedIn(sec));
        for (double s = 0.0; s <= firstIn + EPS; s += STEP_IN) {
            out.add(leg.poseAt(Math.min(s, firstIn)));
        }
        return out;
    }

    static double reachedIn(double sec) {
        return 0.5 * BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2 * sec * sec;
    }

    /**
     * True if the shovel must swing in standing at the clear pose: doing it while the next leg
     * starts would hit something. The runner does the same.
     */
    public static boolean stowFirst(AllianceField f, int flower, DrivePath next) {
        if (next == null) {
            return false;
        }
        for (Pose2 p : legStartPoses(next, BioBuzzConstants.Shovel.extendSec())) {
            if (!swingHits(f, flower, p).isEmpty()) {
                return true;
            }
        }
        return false;
    }

    /**
     * Longest stay-down (s) after backing clear that keeps {@code marginIn} while the next leg
     * starts and the shovel swings in.
     */
    public static double stayDownMaxSec(AllianceField f, Pose2 clear, DrivePath next, double capSec, double marginIn) {
        if (capSec <= 0.0 || nearest(f, clear, -1).gapIn < marginIn) {
            return 0.0;
        }
        if (next == null) {
            return capSec;
        }
        double stowSec = BioBuzzConstants.Shovel.extendSec();
        for (Pose2 p : next.turnInPlaceSamples(Math.toRadians(TURN_STEP_DEG))) {
            if (nearest(f, p, -1).gapIn < marginIn) {
                return 0.0;
            }
        }
        // okIn: how far along the leg (in) every sample keeps the margin
        double lastIn = Math.min(next.length(), reachedIn(capSec + stowSec));
        double okIn = lastIn;
        for (double s = 0.0; s <= lastIn + EPS; s += STEP_IN) {
            if (nearest(f, next.poseAt(Math.min(s, lastIn)), -1).gapIn < marginIn) {
                okIn = Math.max(0.0, s - STEP_IN);
                break;
            }
        }
        return Math.max(0.0, Math.min(capSec, Math.sqrt(2.0 * okIn / BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2) - stowSec));
    }

    /** The side wiggle poses: {@code clear} moved {@code sideIn} left and right. */
    public static List<Pose2> sideWigglePoses(Pose2 clear, double sideIn) {
        List<Pose2> out = new ArrayList<Pose2>();
        if (sideIn <= 0.0) {
            return out;
        }
        for (double s = -sideIn; s <= sideIn + EPS; s += Math.min(STEP_IN, sideIn)) {
            out.add(new Pose2(clear.fieldX(0.0, s), clear.fieldY(0.0, s), clear.heading));
        }
        return out;
    }
}
