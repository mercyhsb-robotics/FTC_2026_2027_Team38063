package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * Camera-only check that a HIVE has fully tipped and the target cell is UP: its tags read UP and steady for the settle time, and the
 * tracker agrees. Never on a clock: shooting at a DOWN cell is a foul (G417).
 */
public final class TipConfirmation {

    public static final class Config {
        /** The target cell must be seen UP in every new frame for this long (s). */
        public double settleSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.settleSec = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
            return c;
        }
    }

    /** NO_CAMERA: missing, stalled, stale or on the wrong pipeline. */
    public enum State {
        WAITING,
        CONFIRMED,
        NO_CAMERA
    }

    private final HiveTracker tracker;
    private final Side target;
    private final Config cfg;

    private State state = State.WAITING;
    /** Since when (s) every new frame has shown the target cell UP; NaN = not now. */
    private double seenSince = Double.NaN;
    private double confirmedAtSec = Double.NaN;
    private boolean everSawCamera;
    private boolean everSawCluster;

    /** {@code tracker}: fed the same frames, before this class; {@code target}: the cell to shoot at once it is UP. */
    public TipConfirmation(HiveTracker tracker, Side target, Config cfg) {
        this.tracker = tracker;
        this.target = target;
        this.cfg = cfg;
    }

    public State state() {
        return state;
    }

    public boolean confirmed() {
        return state == State.CONFIRMED;
    }

    /** When (s) the tip was confirmed; NaN until then. */
    public double confirmedAtSec() {
        return confirmedAtSec;
    }

    /** How long (s) the cell has been seen UP without a break. */
    public double seenSteadySec(double nowSec) {
        return Double.isNaN(seenSince) ? 0.0 : Math.max(0.0, nowSec - seenSince);
    }

    /** Call once per loop, after {@link HiveTracker#update} with the same frame. */
    public State update(double nowSec, VisionFrame frame, List<ClusterView> views) {
        if (state == State.CONFIRMED) {
            return state;
        }
        if (!frame.usable()) {
            seenSince = Double.NaN;
            state = State.NO_CAMERA;
            return state;
        }
        everSawCamera = true;
        if (state == State.NO_CAMERA) {
            state = State.WAITING;
        }
        if (frame.newFrame) {
            if (targetClusterIsUp(views)) {
                everSawCluster = true;
                if (Double.isNaN(seenSince)) {
                    seenSince = nowSec;
                }
            } else {
                seenSince = Double.NaN;          // the HIVE may still be rocking
            }
        }
        if (trackerSaysTargetUp() && !Double.isNaN(seenSince) && nowSec - seenSince >= cfg.settleSec) {
            state = State.CONFIRMED;
            confirmedAtSec = nowSec;
        }
        return state;
    }

    private boolean trackerSaysTargetUp() {
        return tracker.upSide() == target && tracker.confirmed() && tracker.cameraConfirmed();
    }

    private boolean targetClusterIsUp(List<ClusterView> views) {
        for (ClusterView v : views) {
            if (v.cell.side == target && v.orientation == ClusterView.Orientation.UP && v.hasGeometry) {
                return true;
            }
        }
        return false;
    }

    /** Why the tip is not confirmed yet, for the driver screen and log; empty once confirmed. */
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
