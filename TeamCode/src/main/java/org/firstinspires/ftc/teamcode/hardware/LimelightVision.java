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
 * The only class that knows the Limelight SDK: turns the latest result into a {@link VisionFrame} (in, deg, robot frame).
 * SDK poses are in METERS and DEGREES; a missing pose is all zeros. {@code pipelineSwitch} and {@code getStatus} block.
 */
public final class LimelightVision {
    private final Limelight3A limelight;
    private final CameraModel camera;

    private final NewFrameDetector frameDetector = new NewFrameDetector(
            AutoAimSettings.Tags.FRAME_STALL_MS / 1000.0, AutoAimSettings.Tags.TS_DISTRUST_AFTER_REPLIES);
    private int framesSeen;
    private String lastProblem = "";
    // Any tag in the last frame was not the expected tag family (diagnostic OpMode).
    private boolean wrongFamily;
    // True once the camera runs the AprilTag pipeline; if not, maintainPipeline() asks again during INIT.
    private boolean pipelineSelected;
    private long lastPipelineTryNanos;

    /** @throws IllegalArgumentException if the Limelight is not in the robot configuration */
    public LimelightVision(HardwareMap hardwareMap, CameraModel camera) {
        this.limelight = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
        this.camera = camera;
    }

    /** Selects the AprilTag pipeline and starts polling. Blocking HTTP: call from init/start, not from the loop. */
    public void start() {
        limelight.setPollRateHz(HardwareNames.POLL_RATE_HZ);    // Hz, 1-250
        pipelineSelected = limelight.pipelineSwitch(HardwareNames.PIPELINE_INDEX);
        lastPipelineTryNanos = System.nanoTime();
        limelight.start();
    }

    /** INIT only (blocking): asks again for the AprilTag pipeline, e.g. if the camera was still booting. */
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

    private VisionFrame readInternal(double nowSec) {
        wrongFamily = false;
        if (!limelight.isConnected()) {
            return VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, nowSec);
        }
        LLResult r = limelight.getLatestResult();
        if (r == null) {
            return VisionFrame.unavailable(VisionFrame.Status.NO_RESULT, nowSec);
        }

        // The SDK returns the same result until the next poll, so the timestamps decide if it is new.
        NewFrameDetector.Verdict verdict = frameDetector.check(nowSec, r.getTimestamp(), r.getControlHubTimeStamp(),
                r.getCaptureLatency(), r.getTargetingLatency());
        if (!verdict.hasData) {
            return VisionFrame.unavailable(VisionFrame.Status.NO_RESULT, nowSec);
        }
        boolean newFrame = verdict.newFrame;
        if (newFrame) {
            framesSeen++;
        } else if (verdict.stalled) {
            // Connected but no new frames: do not trust the last one.
            return VisionFrame.unavailable(VisionFrame.Status.STALLED, nowSec);
        }

        if (r.getPipelineIndex() != HardwareNames.PIPELINE_INDEX) {
            pipelineSelected = false;        // let maintainPipeline() ask again during INIT
            return VisionFrame.unavailable(VisionFrame.Status.WRONG_PIPELINE, nowSec);
        }
        pipelineSelected = true;

        // image age (ms)
        double ageMs = r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency();
        if (ageMs > AutoAimSettings.Tags.MAX_FRAME_AGE_MS) {
            return VisionFrame.unavailable(VisionFrame.Status.STALE, nowSec);
        }

        List<TagObservation> tags = new ArrayList<TagObservation>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            TagObservation t = convert(f);
            if (t != null) {
                tags.add(t);
            }
        }
        lastProblem = "";
        return new VisionFrame(VisionFrame.Status.OK, newFrame, ageMs / 1000.0, nowSec, tags);
    }

    /** One Limelight tag as a {@link TagObservation} (in, deg, robot frame), or null if its distance is out of range. */
    private TagObservation convert(LLResultTypes.FiducialResult f) {
        // tx, ty: deg from the image center (right, up positive after the fix; the camera hangs upside down).
        double[] angles = CameraSignFix.angles(f.getTargetXDegrees(), f.getTargetYDegrees(),
                BioBuzzConstants.Vision.TX_POSITIVE_IS_RIGHT, BioBuzzConstants.Vision.TY_POSITIVE_IS_UP,
                BioBuzzConstants.Vision.CAMERA_RESULTS_ROLLED_180);
        double tx = angles[0];
        double ty = angles[1];
        double azimuth = camera.azimuthOf(tx, ty);
        double area = f.getTargetArea();
        String family = f.getFamily();
        if (family != null && !family.isEmpty() && !HardwareNames.EXPECTED_TAG_FAMILY.equalsIgnoreCase(family)) {
            wrongFamily = true;
        }

        // needs "Full 3D" ON in the pipeline; missing or all zero means bearing only
        Pose3D pose = f.getTargetPoseCameraSpace();
        if (pose == null || pose.getPosition() == null) {
            return TagObservation.bearingOnly(f.getFiducialId(), tx, ty, area, azimuth);
        }
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) {
            return TagObservation.bearingOnly(f.getFiducialId(), tx, ty, area, azimuth);
        }

        // to (right, down, forward); the Limelight docs disagree on the axes, so a constant picks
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
        double[] upright = CameraSignFix.space(right, down, forward, BioBuzzConstants.Vision.CAMERA_RESULTS_ROLLED_180);
        // this camera reads about 4% long
        right = upright[0] * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE;
        down = upright[1] * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE;
        forward = upright[2] * BioBuzzConstants.Vision.CAMERA_DISTANCE_SCALE;
        double distance = Math.sqrt(right * right + down * down + forward * forward);
        if (distance < AutoAimSettings.Tags.TAG_MIN_RANGE_IN || distance > AutoAimSettings.Tags.TAG_MAX_RANGE_IN) {
            return null;
        }
        double[] robot = camera.cameraToRobot(right, down, forward);
        return TagObservation.withPosition(f.getFiducialId(), tx, ty, area, azimuth, robot[0], robot[1], robot[2]);
    }

    // ------------------------------------------------------------------------------ diagnostics

    /** New camera frames seen since this object was made. */
    public int framesSeen() {
        return framesSeen;
    }

    /** The last error {@link #read} caught (empty if none). */
    public String lastProblem() {
        return lastProblem;
    }

    /** True if any tag in the last frame had a family other than {@code HardwareNames.EXPECTED_TAG_FAMILY}. */
    public boolean wrongTagFamily() {
        return wrongFamily;
    }

    /** Device status text. BLOCKING HTTP call: init_loop only. */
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
