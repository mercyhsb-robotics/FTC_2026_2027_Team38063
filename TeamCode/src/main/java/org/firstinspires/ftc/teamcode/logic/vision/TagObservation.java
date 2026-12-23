package org.firstinspires.ftc.teamcode.logic.vision;

/** One AprilTag in one camera frame. The direction is always valid, the 3D position only if {@link #hasPosition} (else NaN). */
public final class TagObservation {
    /** HIVE tags are 30 to 45. */
    public final int id;
    /** Degrees from the image center; tx + = right, ty + = up. */
    public final double txDeg;
    public final double tyDeg;
    /** Share of the image the tag covers (%). */
    public final double areaPct;
    /** Direction to the tag (rad counter-clockwise from robot forward). */
    public final double azimuthRad;
    public final boolean hasPosition;
    /** Inches forward and left of the center of rotation, and above the floor. */
    public final double forwardIn;
    public final double leftIn;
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

    public static TagObservation withPosition(int id, double txDeg, double tyDeg, double areaPct,
                                              double azimuthRad, double forwardIn, double leftIn, double heightIn) {
        return new TagObservation(id, txDeg, tyDeg, areaPct, azimuthRad, true, forwardIn, leftIn, heightIn);
    }

    public static TagObservation bearingOnly(int id, double txDeg, double tyDeg, double areaPct, double azimuthRad) {
        return new TagObservation(id, txDeg, tyDeg, areaPct, azimuthRad, false,
                Double.NaN, Double.NaN, Double.NaN);
    }

    /** Floor distance from the robot center to the tag (in); NaN without a position. */
    public double horizontalRangeIn() {
        return hasPosition ? Math.hypot(forwardIn, leftIn) : Double.NaN;
    }
}
