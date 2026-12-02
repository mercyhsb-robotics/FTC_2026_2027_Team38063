package org.firstinspires.ftc.teamcode.logic.position;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Keeps the robot's pose, alliance and HIVE belief between OpModes in static fields (while the app runs). An old pose is never returned.
 * The Auto Route Picker saves ({@code RouteExecutor.saveForTeleOp}). {@code BioBuzzRobot} only loads: the alliance in {@code init()},
 * and the AUTO start pose ({@link StartChoice}) in {@code init()}, every INIT loop and {@code start()}.
 */
public final class PoseStore {

    /** A saved snapshot. */
    public static final class Snapshot {
        /** Robot pose when saved (field frame: inches, radians). */
        public final Pose2 pose;
        /** The alliance the driver chose. */
        public final Alliance alliance;
        /** The cell of this alliance's HIVE the robot believed was UP. */
        public final Side hiveUpSide;
        /** True if the camera or the driver confirmed that belief (see {@code HiveTracker}). */
        public final boolean hiveConfirmed;

        Snapshot(Pose2 pose, Alliance alliance, Side hiveUpSide, boolean hiveConfirmed) {
            this.pose = pose;
            this.alliance = alliance;
            this.hiveUpSide = hiveUpSide;
            this.hiveConfirmed = hiveConfirmed;
        }
    }

    // The saved snapshot (null = nothing saved) and its System.nanoTime() reading.
    private static Snapshot saved;
    private static long savedAtNanos;
    // True once a TeleOp has started since the save: the pose is then no longer offered as a start pose.
    private static boolean startUsed;

    private PoseStore() {
    }

    /** Saves a snapshot (replaces the old one). {@code nowNanos} is {@code System.nanoTime()} in ns. */
    public static synchronized void save(Pose2 pose, Alliance alliance, Side hiveUpSide, boolean hiveConfirmed,
                                         long nowNanos) {
        saved = new Snapshot(pose, alliance, hiveUpSide, hiveConfirmed);
        savedAtNanos = nowNanos;
        startUsed = false;
    }

    /** The saved snapshot if it is no older than {@code maxAgeSec} (s), otherwise null. */
    public static synchronized Snapshot load(long nowNanos, double maxAgeSec) {
        if (saved == null) {
            return null;
        }
        double ageSec = (nowNanos - savedAtNanos) / 1.0e9;
        // Too old, or saved "in the future", is rejected.
        return ageSec >= 0.0 && ageSec <= maxAgeSec ? saved : null;
    }

    /** Like {@link #load}, for a TeleOp START pose: also null once a TeleOp has started since the save ({@link #markStartUsed}). */
    public static synchronized Snapshot loadStart(long nowNanos, double maxAgeSec) {
        return startUsed ? null : load(nowNanos, maxAgeSec);
    }

    /**
     * A TeleOp started: it may move the robot, so the saved pose is never offered as a start pose again (a restarted TeleOp would
     * start from a held-over pose). The next {@link #save} offers a new one. {@link #load} (the alliance) is not affected.
     */
    public static synchronized void markStartUsed() {
        startUsed = true;
    }

    /** Forgets the saved snapshot (for tests). */
    public static synchronized void clear() {
        saved = null;
        startUsed = false;
    }
}
