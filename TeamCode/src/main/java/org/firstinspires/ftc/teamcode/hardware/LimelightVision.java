package org.firstinspires.ftc.teamcode.hardware;

import java.util.ArrayList;
import java.util.List;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.CameraSignFix;
import org.firstinspires.ftc.teamcode.logic.vision.NewFrameDetector;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The only class that knows the Limelight SDK. Each loop it turns the latest result into a {@link VisionFrame} (in, deg, robot frame).
 * SDK: poses are in METERS and DEGREES; a missing pose is all zeros. {@code pipelineSwitch} and {@code getStatus} block: not in the loop.
 */
public final class LimelightVision {
    private final Limelight3A limelight;
    private final CameraModel camera;

    // Decides "is this a new frame?" and "has the camera stopped sending frames?" (plain Java).
    private final NewFrameDetector frameDetector = new NewFrameDetector(
            AutoAimSettings.Tags.FRAME_STALL_MS / 1000.0, AutoAimSettings.Tags.TS_DISTRUST_AFTER_REPLIES);
    // What the detector said about the last result (null if none was read this loop), for the diagnostic OpMode.
    private NewFrameDetector.Verdict lastVerdict;
    // For the telemetry screens: tags dropped for range (once per new frame), frames seen, last caught error.
    private int rejectedRange;
    private int framesSeen;
    private String lastProblem = "";
    // Raw 3D numbers of the last frame, as text, for the diagnostic OpMode.
    private final StringBuilder rawSummary = new StringBuilder();
    // Tag family of each tag in the last frame, and whether any was not the expected one (diagnostic OpMode).
    private final StringBuilder familySummary = new StringBuilder();
    private boolean wrongFamily;
    // True once the camera runs the AprilTag pipeline; if not, maintainPipeline() asks again during INIT.
    private boolean pipelineSelected;
    private long lastPipelineTryNanos;

    /**
     * @param camera where the lens is mounted on the robot (to convert tag positions to the robot frame)
     * @throws IllegalArgumentException if the Limelight is not in the robot configuration
     */
    public LimelightVision(HardwareMap hardwareMap, CameraModel camera) {
        this.limelight = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
        this.camera = camera;
    }

    /** Selects the AprilTag pipeline and starts polling. Blocking HTTP: call from init/start, not from the loop. */
    public void start() {
        limelight.setPollRateHz(HardwareNames.POLL_RATE_HZ);    // Hz, 1-250
        // Select the AprilTag pipeline, not the last one used.
        pipelineSelected = limelight.pipelineSwitch(HardwareNames.PIPELINE_INDEX);
        lastPipelineTryNanos = System.nanoTime();
        limelight.start();
    }

    /**
     * Asks again for the AprilTag pipeline if the camera has not accepted it yet (for example it was still booting).
     * Blocking HTTP: call from init_loop only. Asks at most every {@code HardwareNames.PIPELINE_RETRY_SEC} seconds.
     */
    public void maintainPipeline() {
        if (pipelineSelected) {
            return;
        }
        long now = System.nanoTime();
        if ((now - lastPipelineTryNanos) / 1.0e9 < HardwareNames.PIPELINE_RETRY_SEC) {
            return;
        }
        lastPipelineTryNanos = now;
        if (limelight.isConnected()) {
            pipelineSelected = limelight.pipelineSwitch(HardwareNames.PIPELINE_INDEX);
        }
    }

    /** True once the camera has accepted the AprilTag pipeline (or has been seen running it). */
    public boolean pipelineSelected() {
        return pipelineSelected;
    }

    /** Stops polling the camera (call when the OpMode ends). */
    public void stop() {
        try {
            limelight.stop();
        } catch (RuntimeException ignored) {
            // shutting down; nothing useful to do
        }
    }

    /** True if the Control Hub can talk to the Limelight (USB cable and power are fine). */
    public boolean connected() {
        return limelight.isConnected();
    }

    /** Builds this loop's snapshot. Never throws; a problem becomes a status. */
    public VisionFrame read(double nowSec) {
        VisionFrame frame;
        try {
            frame = readInternal(nowSec);
        } catch (RuntimeException e) {
            lastProblem = e.getClass().getSimpleName() + ": " + e.getMessage();
            frame = VisionFrame.unavailable(VisionFrame.Status.NO_RESULT, nowSec);
        }
        DashboardHooks.vision(frame, framesSeen);      // tx, ty, tags, and range on the laptop dashboard
        return frame;
    }

    /** The work of {@link #read}: health checks (each failure becomes a {@link VisionFrame.Status}), then convert every tag. */
    private VisionFrame readInternal(double nowSec) {
        // Clear the last frame's text so an unavailable frame shows no old numbers.
        rawSummary.setLength(0);
        familySummary.setLength(0);
        wrongFamily = false;
        lastVerdict = null;
        if (!limelight.isConnected()) {
            return VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, nowSec);
        }
        LLResult r = limelight.getLatestResult();
        if (r == null) {
            return VisionFrame.unavailable(VisionFrame.Status.NO_RESULT, nowSec);
        }

        // New frame? The SDK returns the same result until the next poll, so NewFrameDetector decides from the timestamps.
        NewFrameDetector.Verdict verdict = frameDetector.check(nowSec, r.getTimestamp(), r.getControlHubTimeStamp(),
                r.getCaptureLatency(), r.getTargetingLatency());
        lastVerdict = verdict;
        if (!verdict.hasData) {
            return VisionFrame.unavailable(VisionFrame.Status.NO_RESULT, nowSec);     // nothing received yet
        }
        boolean newFrame = verdict.newFrame;
        if (newFrame) {
            framesSeen++;
        } else if (verdict.stalled) {
            // Connected but no new frames: do not trust the last one.
            return VisionFrame.unavailable(VisionFrame.Status.STALLED, nowSec);
        }

        // The AprilTag pipeline must be running, or the results mean something else.
        if (r.getPipelineIndex() != HardwareNames.PIPELINE_INDEX) {
            pipelineSelected = false;        // let maintainPipeline() ask again during INIT
            return VisionFrame.unavailable(VisionFrame.Status.WRONG_PIPELINE, nowSec);
        }
        pipelineSelected = true;

        // Image age (ms) = staleness + capture latency + targeting latency. Too old = STALE.
        double ageMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
        if (ageMs > AutoAimSettings.Tags.MAX_FRAME_AGE_MS) {
            return VisionFrame.unavailable(VisionFrame.Status.STALE, nowSec);
        }

        // Convert each tag ("fiducial" is the SDK's word for an AprilTag).
        List<TagObservation> tags = new ArrayList<TagObservation>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            TagObservation t = convert(f);
            if (t != null) {
                tags.add(t);
            } else if (newFrame) {
                rejectedRange++;         // count once per camera frame, not once per loop
            }
        }
        lastProblem = "";                // healthy frame: clear any old problem
        return new VisionFrame(VisionFrame.Status.OK, newFrame, ageMs / 1000.0, nowSec, tags);
    }

    /** One Limelight tag as a {@link TagObservation} (in, deg, robot frame), or null if its distance is out of range. */
    private TagObservation convert(LLResultTypes.FiducialResult f) {
        // tx / ty: degrees from the image center. After the sign fix: tx positive = right, ty positive = up.
        // The camera hangs upside down: CAMERA_RESULTS_ROLLED_180 turns tx, ty and the 3D position around.
        double[] angles = CameraSignFix.angles(f.getTargetXDegrees(), f.getTargetYDegrees(),
                BioBuzzConstants.Vision.TX_POSITIVE_IS_RIGHT, BioBuzzConstants.Vision.TY_POSITIVE_IS_UP,
                BioBuzzConstants.Vision.CAMERA_RESULTS_ROLLED_180);
        double tx = angles[0];
        double ty = angles[1];
        // Bearing works from tx/ty alone, so it exists even without a 3D position.
        double azimuth = camera.azimuthOf(tx, ty);
        double area = f.getTargetArea();
        // Tag family (diagnostic OpMode: a wrong family in the pipeline shows up here).
        String family = f.getFamily();
        if (family != null && !family.isEmpty()) {
            familySummary.append(String.format("id%d=%s ", f.getFiducialId(), family));
            if (!HardwareNames.EXPECTED_TAG_FAMILY.equalsIgnoreCase(family)) {
                wrongFamily = true;
            }
        }

        // 3D position in camera space (needs "Full 3D" ON in the pipeline); missing or all zero means bearing only.
        Pose3D pose = f.getTargetPoseCameraSpace();
        if (pose == null || pose.getPosition() == null) {
            return TagObservation.bearingOnly(f.getFiducialId(), tx, ty, area, azimuth);
        }
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        rawSummary.append(String.format("id%d raw=(%.1f, %.1f, %.1f) in; ", f.getFiducialId(), p.x, p.y, p.z));
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) {
            return TagObservation.bearingOnly(f.getFiducialId(), tx, ty, area, azimuth);   // "Full 3D" is off
        }

        // Rename the Limelight's axes to (right, down, forward). The docs disagree on the convention, so a constant picks it.
        double right;
        double down;
        double forward;
        if (BioBuzzConstants.Vision.CAMERA_SPACE_CONVENTION
                == BioBuzzConstants.Vision.CameraSpaceConvention.OPENCV_RIGHT_DOWN_FORWARD) {
            right = p.x;
            down = p.y;
            forward = p.z;
        } else {
            right = -p.y;         // x forward, y left, z up
            down = -p.z;
            forward = p.x;
        }
        // Undo the sensor roll (an upside-down sensor reports right and down backwards).
        double[] upright = CameraSignFix.space(right, down, forward, BioBuzzConstants.Vision.CAMERA_RESULTS_ROLLED_180);
        // Scale the Limelight's 3D point by Vision.CAMERA_DISTANCE_SCALE (1.0 = as reported; this camera reads about 4% long, so 0.96)
        right = upright[0] * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE;
        down = upright[1] * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE;
        forward = upright[2] * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE;
        // Straight-line distance from the lens. Tags outside TAG_MIN_RANGE_IN..TAG_MAX_RANGE_IN are dropped.
        double distance = Math.sqrt(right * right + down * down + forward * forward);
        if (distance < AutoAimSettings.Tags.TAG_MIN_RANGE_IN || distance > AutoAimSettings.Tags.TAG_MAX_RANGE_IN) {
            return null;
        }
        // Lens frame to robot-center frame, using the camera mount numbers.
        double[] robot = camera.cameraToRobot(right, down, forward);
        return TagObservation.withPosition(f.getFiducialId(), tx, ty, area, azimuth, robot[0], robot[1], robot[2]);
    }

    // ------------------------------------------------------------------------------ diagnostics

    /** New camera frames seen since this object was made. */
    public int framesSeen() {
        return framesSeen;
    }

    /** Tags dropped (counted once per new camera frame) for being closer than TAG_MIN_RANGE_IN or farther than TAG_MAX_RANGE_IN. */
    public int rejectedForRange() {
        return rejectedRange;
    }

    /** The last error {@link #read} caught (empty if none). */
    public String lastProblem() {
        return lastProblem;
    }

    /** Camera-space positions as the Limelight reported them for the last frame (in, before any axis conversion). */
    public String rawSummary() {
        return rawSummary.toString();
    }

    /** Tag family of each tag in the last frame (for example "id30=36H11C "). */
    public String familySummary() {
        return familySummary.toString();
    }

    /** What decided "new frame" for the last result: camera timestamp, hub clock, latencies and the rule used. */
    public String frameClockSummary() {
        return lastVerdict == null ? "no camera result was read this loop" : lastVerdict.describe();
    }

    /** True if any tag in the last frame had a family other than {@code HardwareNames.EXPECTED_TAG_FAMILY}. */
    public boolean wrongTagFamily() {
        return wrongFamily;
    }

    /** Human-readable device status. BLOCKING HTTP call: use only in init_loop or a diagnostic OpMode. */
    public String statusText() {
        try {
            LLStatus s = limelight.getStatus();
            if (s.getPipelineType() == null) {
                // An all-zero status means the camera did not answer.
                return "status unavailable: the camera did not answer (connected=" + limelight.isConnected() + ")";
            }
            return String.format("connected=%s pipeline=%d type=%s fps=%.0f temp=%.0fC cpu=%.0f%%",
                    limelight.isConnected(), s.getPipelineIndex(), s.getPipelineType(), s.getFps(), s.getTemp(),
                    s.getCpu());
        } catch (RuntimeException e) {
            return "status unavailable: " + e.getMessage();
        }
    }
}
