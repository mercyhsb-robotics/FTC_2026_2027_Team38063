package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Keeps the robot's pose, alliance and HIVE belief between OpModes in static fields (while the app runs). An old pose is never returned.
 * {@code BioBuzzRobot} saves in {@code stop()} and loads in {@code init()}, {@code init_loop()}, {@code start()}.
 * The Auto Route Picker also saves ({@code RouteExecutor.saveForTeleOp}); the old RedAlliance_* OpModes do not.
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

    private PoseStore() {
    }

    /** Saves a snapshot (replaces the old one). {@code nowNanos} is {@code System.nanoTime()} in ns. */
    public static synchronized void save(Pose2 pose, Alliance alliance, Side hiveUpSide, boolean hiveConfirmed,
                                         long nowNanos) {
        saved = new Snapshot(pose, alliance, hiveUpSide, hiveConfirmed);
        savedAtNanos = nowNanos;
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

    /** Forgets the saved snapshot (for tests). */
    public static synchronized void clear() {
        saved = null;
    }
}
