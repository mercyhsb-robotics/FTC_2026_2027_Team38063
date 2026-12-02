package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * Camera-only check that a HIVE has fully tipped and the target cell is UP. Safety: never shoot on a clock; a DOWN cell is a foul (G417).
 * CONFIRMED needs: tags in view, read UP, {@link HiveTracker#cameraConfirmed()} true, steady for the settle time. No camera: NO_CAMERA.
 */
public final class TipConfirmation {

    /** Tuning for the confirmation. */
    public static final class Config {
        /** Seconds the target cluster must be seen UP, with full geometry, in every new frame before the tip counts. */
        public double settleSec;

        /** The values in {@code AutoAimSettings.Tags}. */
        public static Config fromConstants() {
            Config c = new Config();
            c.settleSec = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
            return c;
        }
    }

    /** What the camera has proved so far. */
    public enum State {
        /** The camera works but has not yet shown the target cell UP and steady for the settle time. */
        WAITING,
        /** The HIVE has fully tipped: the target cell is UP and has been steady for the settle time. */
        CONFIRMED,
        /** The camera cannot be used now (missing, stalled, stale or wrong pipeline): nothing can be confirmed. */
        NO_CAMERA
    }

    private final HiveTracker tracker;
    private final Side target;
    private final Config cfg;

    private State state = State.WAITING;
    /** Route time (s) since which every new frame has shown the target cluster UP with full geometry; NaN = none now. */
    private double seenSince = Double.NaN;
    private double confirmedAtSec = Double.NaN;
    private boolean everSawCamera;
    private boolean everSawCluster;

    /**
     * @param tracker the tracker fed the same frames (update it before this class, every loop)
     * @param target  the cell of our alliance's HIVE the robot wants to shoot at once it is UP
     */
    public TipConfirmation(HiveTracker tracker, Side target, Config cfg) {
        this.tracker = tracker;
        this.target = target;
        this.cfg = cfg;
    }

    public State state() {
        return state;
    }

    /** True once the HIVE has fully tipped (latched). */
    public boolean confirmed() {
        return state == State.CONFIRMED;
    }

    /** Time (s, on the clock the caller passes in) when the tip was confirmed; NaN until then. */
    public double confirmedAtSec() {
        return confirmedAtSec;
    }

    /**
     * Time (s) before which the robot must stay out of the tipped cell's spill zone (G409): the confirmation time plus
     * {@code GameRules.TIP_SPILL_CLEAR_SEC}. NaN until confirmed (then stay out).
     */
    public double spillClearAtSec() {
        return Double.isNaN(confirmedAtSec) ? Double.NaN : confirmedAtSec + GameRules.TIP_SPILL_CLEAR_SEC;
    }

    /** Seconds the cluster has been seen UP without a break as of {@code nowSec}; 0 if not seen like that now. */
    public double seenSteadySec(double nowSec) {
        return Double.isNaN(seenSince) ? 0.0 : Math.max(0.0, nowSec - seenSince);
    }

    /**
     * Call once per loop, after {@link HiveTracker#update} with the same frame and the {@link ClusterAnalyzer} views.
     * @param nowSec the logic clock, s
     */
    public State update(double nowSec, VisionFrame frame, List<ClusterView> views) {
        if (state == State.CONFIRMED) {
            return state;
        }
        if (!frame.usable()) {
            // No working camera: nothing can be confirmed and the steady run is lost.
            seenSince = Double.NaN;
            state = State.NO_CAMERA;
            return state;
        }
        everSawCamera = true;
        if (state == State.NO_CAMERA) {
            state = State.WAITING;
        }
        // Only a NEW frame tells whether the cluster is still there.
        if (frame.newFrame) {
            if (targetClusterIsUp(views)) {
                everSawCluster = true;
                if (Double.isNaN(seenSince)) {
                    seenSince = nowSec;
                }
            } else {
                seenSince = Double.NaN;          // a missing cluster breaks the run (the HIVE may still be rocking)
            }
        }
        if (trackerSaysTargetUp() && !Double.isNaN(seenSince) && nowSec - seenSince >= cfg.settleSec) {
            state = State.CONFIRMED;
            confirmedAtSec = nowSec;
        }
        return state;
    }

    /** True if the tracker believes, from the camera, that the target cell is UP. */
    private boolean trackerSaysTargetUp() {
        return tracker.upSide() == target && tracker.confirmed() && tracker.cameraConfirmed();
    }

    /** True if a view is the target cell's cluster, reads UP and has full geometry. */
    private boolean targetClusterIsUp(List<ClusterView> views) {
        for (ClusterView v : views) {
            if (v.cell.side == target && v.orientation == ClusterView.Orientation.UP && v.hasGeometry) {
                return true;
            }
        }
        return false;
    }

    /** Why the tip is not confirmed yet, in plain words for the driver screen and log; empty once confirmed. */
    public String why(double nowSec) {
        if (state == State.CONFIRMED) {
            return "";
        }
        if (state == State.NO_CAMERA) {
            return everSawCamera ? "the camera stopped delivering frames, so nothing can be confirmed" : "no camera, so nothing can be confirmed";
        }
        if (!everSawCluster) {
            return "the camera has not yet seen the " + target + " cell's tags UP";
        }
        if (Double.isNaN(seenSince)) {
            return "the " + target + " cell's tags are not in view steadily (the HIVE may still be rocking)";
        }
        if (!trackerSaysTargetUp()) {
            return "the tracker does not yet believe, from the camera, that the " + target + " cell is UP";
        }
        return String.format(Locale.ROOT, "the %s cell's tags have been steady for %.2f of %.2f s", target, seenSteadySec(nowSec), cfg.settleSec);
    }
}
