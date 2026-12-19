package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Where the shovel may be after a FLOWER collect: still out (the side-to-side wiggle, the AUTO stay-down) or swinging in. Its
 * envelope is {@link Footprint#shovelSwing} (Shovel.swingReachIn() ahead of the robot center, Shovel.halfWidthIn() each side): it
 * holds the extended shovel too (the same width, a longer reach). The obstacles are the ones the route checker already has: the
 * field walls ({@code AllianceField.fieldRect}), the HIVE frame and the FLOWER plates. The route checker, the AUTO plan
 * ({@link RouteAnalysis}) and the wall guard ({@code logic.driving.ShovelWallGuard}) share these.
 */
public final class ShovelClearance {
    /** Obstacle code: the field walls. */
    public static final int FIELD_WALL = -1;
    /** Obstacle code: the HIVE frame (the gap under it counts as solid). 0 and up: that FLOWER's plate. */
    public static final int HIVE = -2;
    /** Sample steps (deg, in) at the start of a leg; the swing reach is 1.3 in past the robot. */
    static final double TURN_STEP_DEG = 2.0;
    static final double STEP_IN = 0.25;
    /** The longest stay-down the plan works out (s): Kinetic's max of Shovel.AUTO_STOW_DELAY_SEC. */
    public static final double STAY_DOWN_CAP_SEC = 2.0;
    private static final double EPS = 1e-9;

    private ShovelClearance() {
    }

    /** The gap (in) from the shovel's swing envelope to one obstacle; negative = that deep into it. */
    public static final class Gap {
        public final double gapIn;
        public final int obstacle;

        Gap(double gapIn, int obstacle) {
            this.gapIn = gapIn;
            this.obstacle = obstacle;
        }

        /** "the field wall", "the HIVE" or "FLOWER 2". */
        public String what() {
            return name(obstacle);
        }
    }

    /** The name of an obstacle code. */
    public static String name(int obstacle) {
        return obstacle == FIELD_WALL ? "the field wall" : obstacle == HIVE ? "the HIVE" : "FLOWER " + (obstacle + 1);
    }

    /** Gap (in) from the swing envelope at {@code p} to one obstacle ({@link #FIELD_WALL}, {@link #HIVE} or a FLOWER index). */
    public static double gapTo(AllianceField f, Pose2 p, int obstacle) {
        return gap(f, Footprint.shovelSwing(p), obstacle);
    }

    /** As {@link #gapTo}, as a {@link Gap}. */
    public static Gap gapAt(AllianceField f, Pose2 p, int obstacle) {
        return new Gap(gapTo(f, p, obstacle), obstacle);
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

    /** The nearest obstacle to the swing envelope at {@code p}, leaving out FLOWER {@code skipFlower} (-1 = none left out). */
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
     * What the swinging shovel at {@code p} reaches into or comes within {@code Shovel.WALL_GUARD_MARGIN_IN} of (user 2026-12-19: the
     * same 2.0 in as the wall guard): the field wall, the HIVE (its keep-out too) or a FLOWER plate (its keep-out too) other than
     * {@code skipFlower}. The route checker's swing rule and the stow-first plan ({@link #stowFirst}) both use it, empty = clear.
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

    /**
     * Where the robot may be in the first {@code sec} (s) of a leg it starts from rest: its whole turn on the spot, then the first
     * 0.5 x Auto.ACCEL_IN_PER_SEC2 x sec^2 inches (the most it can drive in that time), every {@link #STEP_IN}.
     */
    public static List<Pose2> legStartPoses(DrivePath leg, double sec) {
        List<Pose2> out = new ArrayList<Pose2>(leg.turnInPlaceSamples(Math.toRadians(TURN_STEP_DEG)));
        double firstIn = Math.min(leg.length(), reachedIn(sec));
        for (double s = 0.0; s <= firstIn + EPS; s += STEP_IN) {
            out.add(leg.poseAt(Math.min(s, firstIn)));
        }
        return out;
    }

    /** The farthest (in) a robot gets from rest in {@code sec} (s) at Auto.ACCEL_IN_PER_SEC2. */
    static double reachedIn(double sec) {
        return 0.5 * BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2 * sec * sec;
    }

    /**
     * True if the shovel must stow standing at the clear pose of the collect at FLOWER {@code flower} before the next leg starts:
     * swinging in (Shovel.extendSec()) while that leg starts would reach into a wall, the HIVE or another FLOWER, or within
     * Shovel.WALL_GUARD_MARGIN_IN of one ({@link #swingHits}).
     * The AUTO plan then waits that long at the clear pose (TimingModel.collectSeconds) and the runner does too. Null leg = false.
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
     * The longest stay-down (s, at most {@code capSec}) after backing clear to {@code clear}: the shovel out at the start of the next
     * leg, then swinging in (Shovel.extendSec()), keeps {@code marginIn} from every wall, the HIVE and every FLOWER plate (the collected
     * one too: the robot is clear of it). On the safe side: the whole turn on the spot counts from 0 s and the robot drives at
     * Auto.ACCEL_IN_PER_SEC2 from rest. 0 if the clear pose itself is within the margin; {@code capSec} with no next leg.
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
        // okIn: how far along the leg (in) every sample keeps the margin; a leg clear to its end but shorter than the cap still
        // ends the swing-in on it (the step after it is not checked here)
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

    /** The side-to-side wiggle poses after the back-out: {@code clear} moved {@code sideIn} (in) to its left and to its right. */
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
