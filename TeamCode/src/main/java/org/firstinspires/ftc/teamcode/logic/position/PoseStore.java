package org.firstinspires.ftc.teamcode.logic.position;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Keeps the robot's pose, alliance and HIVE belief from AUTO to TeleOp in static fields (while the app runs). An old pose is never
 * returned.
 */
public final class PoseStore {

    public static final class Snapshot {
        /** Robot pose when saved (field frame, in, rad). */
        public final Pose2 pose;
        public final Alliance alliance;
        /** The cell of our HIVE the robot believed was UP, and if the camera confirmed it. */
        public final Side hiveUpSide;
        public final boolean hiveConfirmed;
        /** NECTAR and our POLLEN in the UP cell (-1 = not known). */
        public final int hiveNectar;
        public final int hivePollenOurs;

        Snapshot(Pose2 pose, Alliance alliance, Side hiveUpSide, boolean hiveConfirmed, int hiveNectar, int hivePollenOurs) {
            this.pose = pose;
            this.alliance = alliance;
            this.hiveUpSide = hiveUpSide;
            this.hiveConfirmed = hiveConfirmed;
            this.hiveNectar = hiveNectar;
            this.hivePollenOurs = hivePollenOurs;
        }

        public boolean hasHiveFill() {
            return hiveNectar >= 0 && hivePollenOurs >= 0;
        }
    }

    // Null = nothing saved. Times are System.nanoTime().
    private static Snapshot saved;
    private static long savedAtNanos;
    // A TeleOp has started since the save: the pose is no longer offered as a start pose.
    private static boolean startUsed;
    // AUTO stopped with the shovel OUT (it may be inside a FLOWER).
    private static boolean shovelOut;
    private static long shovelSavedAtNanos;

    private PoseStore() {
    }

    public static synchronized void save(Pose2 pose, Alliance alliance, Side hiveUpSide, boolean hiveConfirmed,
                                         long nowNanos) {
        save(pose, alliance, hiveUpSide, hiveConfirmed, -1, -1, nowNanos);
    }

    /** Saves a snapshot (replaces the old one). {@code nowNanos} = {@code System.nanoTime()}. */
    public static synchronized void save(Pose2 pose, Alliance alliance, Side hiveUpSide, boolean hiveConfirmed,
                                         int hiveNectar, int hivePollenOurs, long nowNanos) {
        saved = new Snapshot(pose, alliance, hiveUpSide, hiveConfirmed, hiveNectar, hivePollenOurs);
        savedAtNanos = nowNanos;
        startUsed = false;
    }

    /** The saved snapshot if it is no older than {@code maxAgeSec} (s), otherwise null. */
    public static synchronized Snapshot load(long nowNanos, double maxAgeSec) {
        if (saved == null) {
            return null;
        }
        double ageSec = (nowNanos - savedAtNanos) / 1.0e9;
        return ageSec >= 0.0 && ageSec <= maxAgeSec ? saved : null;
    }

    /** As {@link #load}, but null once a TeleOp has started since the save. */
    public static synchronized Snapshot loadStart(long nowNanos, double maxAgeSec) {
        return startUsed ? null : load(nowNanos, maxAgeSec);
    }

    /** A TeleOp started and may move the robot: a restarted TeleOp must not start from the saved pose. */
    public static synchronized void markStartUsed() {
        startUsed = true;
    }

    /** AUTO stopped: was the shovel left OUT? */
    public static synchronized void saveShovelOut(boolean out, long nowNanos) {
        shovelOut = out;
        shovelSavedAtNanos = nowNanos;
    }

    /** True if AUTO left the shovel out at most {@code maxAgeSec} (s) ago and no TeleOp has stowed it since. */
    public static synchronized boolean shovelLeftOut(long nowNanos, double maxAgeSec) {
        double ageSec = (nowNanos - shovelSavedAtNanos) / 1.0e9;
        return shovelOut && ageSec >= 0.0 && ageSec <= maxAgeSec;
    }

    /** A TeleOp stowed the shovel. */
    public static synchronized void clearShovelOut() {
        shovelOut = false;
    }

    /** Forgets everything (for tests). */
    public static synchronized void clear() {
        saved = null;
        startUsed = false;
        shovelOut = false;
    }
}
