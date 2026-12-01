package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Uses the Limelight to pull the odometry (Pinpoint) position toward the truth and cancel drift. Position only; the gyro keeps heading.
 * Off unless {@code BioBuzzConstants.Vision.POSE_CORRECTION_ENABLED} is true; check the camera mount constants first (docs/START_HERE.md).
 */
public final class PoseCorrector {

    /** The settings; defaults come from {@link BioBuzzConstants}. */
    public static final class Config {
        /** Master switch. When false {@link #update} always returns null. */
        public boolean enabled;
        /** Fraction (0-1) of the disagreement corrected each time. */
        public double gain;
        /** Largest single correction (in). */
        public double maxStepIn;
        /** Sightings off from odometry by more than this (in) are ignored as wrong. */
        public double gateIn;
        /** The same gate (in) until the first correction of the run, so the first sighting can fix a wrong start position. */
        public double firstGateIn;
        /** Correct only while the robot moves slower than this (in/s)... */
        public double maxSpeedInS;
        /** ... and turns slower than this (deg/s). */
        public double maxOmegaDegS;
        /** ... and the camera image is no older than this (s). */
        public double maxFrameAgeSec;
        /** At least this many of the cluster's four tags must be in view. */
        public int minTags;
        /** At least this long (s) between two corrections. */
        public double minIntervalSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.enabled = BioBuzzConstants.Vision.POSE_CORRECTION_ENABLED;
            c.gain = BioBuzzConstants.Vision.POSE_CORRECTION_GAIN;
            c.maxStepIn = BioBuzzConstants.Vision.POSE_CORRECTION_MAX_STEP_IN;
            c.gateIn = BioBuzzConstants.Vision.POSE_CORRECTION_GATE_IN;
            c.firstGateIn = BioBuzzConstants.Vision.POSE_CORRECTION_FIRST_GATE_IN;
            c.maxSpeedInS = BioBuzzConstants.Vision.POSE_CORRECTION_MAX_SPEED_IN_S;
            c.maxOmegaDegS = BioBuzzConstants.Vision.POSE_CORRECTION_MAX_OMEGA_DEG_S;
            c.maxFrameAgeSec = BioBuzzConstants.Vision.POSE_CORRECTION_MAX_FRAME_AGE_SEC;
            c.minTags = BioBuzzConstants.Vision.POSE_CORRECTION_MIN_TAGS;
            c.minIntervalSec = BioBuzzConstants.Vision.POSE_CORRECTION_MIN_INTERVAL_SEC;
            return c;
        }
    }

    /** A step to add to the odometry position (in). */
    public static final class Correction {
        /** Amount to ADD to odometry x (in; +x toward the blue wall). */
        public final double dx;
        /** Amount to ADD to odometry y (in; +y away from the audience). */
        public final double dy;
        /** Disagreement between odometry and camera before this step (in). */
        public final double disagreementIn;

        Correction(double dx, double dy, double disagreementIn) {
            this.dx = dx;
            this.dy = dy;
            this.disagreementIn = disagreementIn;
        }
    }

    private final Config cfg;
    // Logic-clock time (s) of the last correction; -infinity so the first is never blocked.
    private double lastAppliedSec = Double.NEGATIVE_INFINITY;
    // Counters and last reason, only for the driver's screen.
    private int applied;
    private int rejectedTooFar;
    private double lastDisagreementIn = Double.NaN;
    private String lastReason = "no sighting yet";

    public PoseCorrector(Config cfg) {
        this.cfg = cfg;
    }

    /**
     * Call once per loop, but not while a ball is being fed (the position must not jump mid-shot). Units: {@code nowSec} s, {@code pose}
     * field frame (in, rad), {@code speedInS} in/s, {@code omegaRadS} rad/s (sign ignored). Returns the step to add to odometry, or null.
     */
    public Correction update(double nowSec, Pose2 pose, double speedInS, double omegaRadS,
                             VisionFrame frame, List<ClusterView> views) {
        // Each check below is a reason to do nothing; the reason is shown on the driver's screen.
        if (!cfg.enabled) {
            lastReason = "off (POSE_CORRECTION_ENABLED is false)";
            return null;
        }
        if (!frame.usable()) {
            lastReason = "camera is not delivering images";
            return null;
        }
        if (!frame.newFrame) {
            return null;                                   // same image as last loop
        }
        // The image is a little old, so trust it only when it is fresh and the robot is slow.
        if (frame.ageSec > cfg.maxFrameAgeSec) {
            lastReason = "image too old";
            return null;
        }
        if (speedInS > cfg.maxSpeedInS || Math.toDegrees(Math.abs(omegaRadS)) > cfg.maxOmegaDegS) {
            lastReason = "robot moving";
            return null;
        }
        // Writing the odometry position costs an I2C transaction, so not every loop.
        if (nowSec - lastAppliedSec < cfg.minIntervalSec) {
            return null;
        }
        ClusterView best = bestView(views);
        if (best == null) {
            lastReason = "no usable cluster in view";
            return null;
        }

        double ex = best.impliedX - pose.x;
        double ey = best.impliedY - pose.y;
        double disagreement = Math.hypot(ex, ey);
        lastDisagreementIn = disagreement;
        // A big disagreement is more likely a bad reading or camera mount than drift: ignore it.
        double gate = applied == 0 ? Math.max(cfg.gateIn, cfg.firstGateIn) : cfg.gateIn;
        if (disagreement > gate) {
            rejectedTooFar++;
            lastReason = "ignored: camera disagrees by " + Math.round(disagreement) + " in";
            return null;
        }
        // Move only a fraction (gain) of the way, capped at maxStepIn.
        double step = Math.min(cfg.maxStepIn, cfg.gain * disagreement);
        double scale = disagreement > 1e-9 ? step / disagreement : 0.0;
        lastAppliedSec = nowSec;
        applied++;
        lastReason = "applied";
        return new Correction(ex * scale, ey * scale, disagreement);
    }

    /** The UP cluster with the most tags and a full position estimate, or null. */
    private ClusterView bestView(List<ClusterView> views) {
        ClusterView best = null;
        for (ClusterView v : views) {
            if (v.orientation == ClusterView.Orientation.UP && v.hasGeometry && v.tagCount >= cfg.minTags
                    && (best == null || v.tagCount > best.tagCount)) {
                best = v;
            }
        }
        return best;
    }

    public int appliedCount() {
        return applied;
    }

    /** Sightings thrown away for disagreeing by more than the gate. */
    public int rejectedCount() {
        return rejectedTooFar;
    }

    public String status() {
        return lastReason + "  (applied " + applied + ", last disagreement "
                + (Double.isNaN(lastDisagreementIn) ? "-" : String.format("%.1f in", lastDisagreementIn)) + ")";
    }
}
