package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * One loop's camera snapshot: a status and the AprilTags seen. Immutable. {@link #newFrame} is false in most loops
 * (the loop is faster than the camera). Read by {@link ClusterAnalyzer}, {@link HiveTracker} and {@code FieldPoseEstimator}.
 */
public final class VisionFrame {
    /** Why the frame has no usable tags. OK means it may carry tags (possibly none). */
    public enum Status {
        /** The camera is connected and the result is fresh and from the right pipeline. The tag list may be empty. */
        OK,
        /** The Control Hub cannot reach the Limelight (cable, power, or no Limelight in the TeleOp). */
        NOT_CONNECTED,
        /** Connected but no result yet (or reading it threw an error). */
        NO_RESULT,
        /** The newest result is older than {@code AutoAimSettings.Tags.MAX_FRAME_AGE_MS}: too old to use. */
        STALE,
        /** The link looks alive but no NEW frame arrived for {@code AutoAimSettings.Tags.FRAME_STALL_MS}: vision is frozen. */
        STALLED,
        /** The camera runs a pipeline other than the AprilTag one ({@code HardwareNames.PIPELINE_INDEX}). */
        WRONG_PIPELINE
    }

    /** Anything other than OK means the tag list is empty. */
    public final Status status;
    /** True only on the loop in which a new camera frame arrived. */
    public final boolean newFrame;
    /** Estimated age of the image when it was read, in seconds. */
    public final double ageSec;
    /** The logic clock when this snapshot was taken, in seconds. */
    public final double nowSec;
    /** The AprilTags seen, in the robot frame. Unmodifiable. Empty if none are in view or {@link #usable} is false. */
    public final List<TagObservation> tags;

    public VisionFrame(Status status, boolean newFrame, double ageSec, double nowSec, List<TagObservation> tags) {
        this.status = status;
        this.newFrame = newFrame;
        this.ageSec = ageSec;
        this.nowSec = nowSec;
        // Copy, then wrap read-only so a frame cannot change after it is made.
        this.tags = Collections.unmodifiableList(new ArrayList<TagObservation>(tags));
    }

    /** A frame with a problem status and no tags. {@code newFrame} is false and {@code ageSec} is a meaningless 0. */
    public static VisionFrame unavailable(Status status, double nowSec) {
        return new VisionFrame(status, false, 0.0, nowSec, Collections.<TagObservation>emptyList());
    }

    /** True if the tags may be trusted (link healthy and data fresh). */
    public boolean usable() {
        return status == Status.OK;
    }
}
