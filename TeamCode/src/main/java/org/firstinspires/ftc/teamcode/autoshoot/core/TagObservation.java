package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * One AprilTag seen in one camera frame, in inches, degrees and the robot frame (built by {@code LimelightVision}).
 * Every tag has a direction ({@link #txDeg}, {@link #tyDeg}, {@link #azimuthRad}); a 3D position only if {@link #hasPosition} is true.
 */
public final class TagObservation {
    /** The AprilTag ID number (36h11 family). HIVE tags are 30 to 45. */
    public final int id;
    /** Degrees; positive = the tag is RIGHT of the image center. */
    public final double txDeg;
    /** Degrees; positive = the tag is ABOVE the image center. */
    public final double tyDeg;
    /** Share of the camera image the tag covers, in percent (bigger = closer). */
    public final double areaPct;
    /** Direction to the tag, radians counter-clockwise from forward. Always valid. */
    public final double azimuthRad;
    /** True if the 3D position fields are valid. */
    public final boolean hasPosition;
    /** Inches forward of the robot's center of rotation. NaN if {@link #hasPosition} is false. */
    public final double forwardIn;
    /** Inches to the left of the robot's center line (negative = right). NaN if {@link #hasPosition} is false. */
    public final double leftIn;
    /** Height of the tag center above the floor, inches. NaN if {@link #hasPosition} is false. */
    public final double heightIn;

    private TagObservation(int id, double txDeg, double tyDeg, double areaPct, double azimuthRad,
                           boolean hasPosition, double forwardIn, double leftIn, double heightIn) {
        this.id = id;
        this.txDeg = txDeg;
        this.tyDeg = tyDeg;
        this.areaPct = areaPct;
        this.azimuthRad = azimuthRad;
        this.hasPosition = hasPosition;
        this.forwardIn = forwardIn;
        this.leftIn = leftIn;
        this.heightIn = heightIn;
    }

    /** A tag with a full 3D position (robot-frame inches, from the center of rotation). */
    public static TagObservation withPosition(int id, double txDeg, double tyDeg, double areaPct,
                                              double azimuthRad, double forwardIn, double leftIn, double heightIn) {
        return new TagObservation(id, txDeg, tyDeg, areaPct, azimuthRad, true, forwardIn, leftIn, heightIn);
    }

    /** A tag with a direction only. The position fields are NaN. */
    public static TagObservation bearingOnly(int id, double txDeg, double tyDeg, double areaPct, double azimuthRad) {
        return new TagObservation(id, txDeg, tyDeg, areaPct, azimuthRad, false,
                Double.NaN, Double.NaN, Double.NaN);
    }

    /** Floor distance from the robot center to the tag, inches. NaN if there is no 3D position. */
    public double horizontalRangeIn() {
        return hasPosition ? Math.hypot(forwardIn, leftIn) : Double.NaN;
    }
}
