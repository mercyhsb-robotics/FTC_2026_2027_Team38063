package org.firstinspires.ftc.teamcode.logic.position;

/**
 * The filter inside {@link KineticShadow}: odometry plus camera fixes in, one fused pose out. The robot uses Kinetic's
 * (dashboard/KineticFusedPose). Inches, radians, System.nanoTime.
 */
public interface FusedPoseFilter {
    /** This loop's odometry pose, read at {@code nanos}. */
    void addOdometry(double x, double y, double heading, long nanos);

    /** A camera pose taken at {@code captureNanos}; returns "accepted" or why it was refused ("jump", "moving", ...). */
    String addVision(double x, double y, double heading, long captureNanos, int tagCount, double rangeIn);

    /** True if the last addVision moved the pose, by correctionX/Y/Heading (see KineticShadow's takeCorrection). */
    boolean correctedThisLoop();

    double correctionX();

    double correctionY();

    double correctionHeading();

    /** Sets the fused pose; the next odometry pose counts as this pose. */
    void reset(double x, double y, double heading);

    double x();

    double y();

    double heading();

    /** Sends the pose to the laptop dashboard. Never throws. */
    void send();
}
