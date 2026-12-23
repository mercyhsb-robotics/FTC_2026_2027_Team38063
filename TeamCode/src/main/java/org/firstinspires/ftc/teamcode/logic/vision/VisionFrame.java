package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * One loop's camera snapshot: a status and the AprilTags seen. Immutable. {@link #newFrame} is false in most loops (the loop is faster
 * than the camera).
 */
public final class VisionFrame {
    public enum Status {
        /** Fresh and from the right pipeline; there may be no tags. */
        OK,
        NOT_CONNECTED,
        NO_RESULT,
        /** Older than {@code AutoAimSettings.Tags.MAX_FRAME_AGE_MS}. */
        STALE,
        /** No NEW frame for {@code AutoAimSettings.Tags.FRAME_STALL_MS}. */
        STALLED,
        /** Not the AprilTag pipeline ({@code HardwareNames.PIPELINE_INDEX}). */
        WRONG_PIPELINE
    }

    public final Status status;
    public final boolean newFrame;
    /** Age of the image when it was read (s). */
    public final double ageSec;
    /** When this snapshot was taken (logic clock, s). */
    public final double nowSec;
    /** In the robot frame, unmodifiable. */
    public final List<TagObservation> tags;

    public VisionFrame(Status status, boolean newFrame, double ageSec, double nowSec, List<TagObservation> tags) {
        this.status = status;
        this.newFrame = newFrame;
        this.ageSec = ageSec;
        this.nowSec = nowSec;
        this.tags = Collections.unmodifiableList(new ArrayList<TagObservation>(tags));
    }

    /** A frame with a problem status and no tags. */
    public static VisionFrame unavailable(Status status, double nowSec) {
        return new VisionFrame(status, false, 0.0, nowSec, Collections.<TagObservation>emptyList());
    }

    public boolean usable() {
        return status == Status.OK;
    }
}
