package org.firstinspires.ftc.teamcode.logic.vision;

import org.firstinspires.ftc.teamcode.logic.field.CellSpec;

/**
 * One HIVE cell's AprilTag cluster (up to four tags) in one frame. Built by {@link ClusterAnalyzer}.
 * Fields are NaN unless {@link #hasGeometry} or {@link #hasBearing} says they are valid.
 */
public final class ClusterView {
    /** Whether the cell looks UP (scorable) or DOWN as seen from the robot. */
    public enum Orientation {
        /** Tipped up toward the robot: its opening can be shot into. */
        UP,
        /** Tipped down: do not shoot at it (the other cell of the HIVE is up). */
        DOWN,
        /** No clear answer: too few tags, too close together in the image, or conflicting clues. */
        UNKNOWN
    }

    /** Which cell (alliance, side, tag IDs, field position) these tags belong to. */
    public final CellSpec cell;
    /** How many of the cell's four tags were seen in this frame (1 to 4). */
    public final int tagCount;
    /** The UP/DOWN verdict for this cell from this one frame. */
    public final Orientation orientation;

    /** True if the tag-row center, range and implied position are valid (UP cluster with 3D positions). */
    public final boolean hasGeometry;
    /** Tag-row center in the robot frame, inches: forward (+ = where the intake faces) and left (+ = left). */
    public final double centerForwardIn;
    public final double centerLeftIn;
    /** Horizontal range from the ball exit to the aim point, inches (NaN without geometry). */
    public final double rangeIn;
    /** Turn that points the shooter at the aim point, radians: positive = counter-clockwise (left), 0 = aimed (NaN without a bearing). */
    public final double aimErrorRad;
    /** Robot rotation center implied by this cluster and the heading, in field inches (NaN without geometry). */
    public final double impliedX;
    public final double impliedY;
    /** True if {@link #aimErrorRad} is valid: needs an UP verdict, not 3D positions. */
    public final boolean hasBearing;

    ClusterView(CellSpec cell, int tagCount, Orientation orientation, boolean hasGeometry,
                double centerForwardIn, double centerLeftIn, double rangeIn,
                double aimErrorRad, boolean hasBearing, double impliedX, double impliedY) {
        this.cell = cell;
        this.tagCount = tagCount;
        this.orientation = orientation;
        this.hasGeometry = hasGeometry;
        this.centerForwardIn = centerForwardIn;
        this.centerLeftIn = centerLeftIn;
        this.rangeIn = rangeIn;
        this.aimErrorRad = aimErrorRad;
        this.hasBearing = hasBearing;
        this.impliedX = impliedX;
        this.impliedY = impliedY;
    }

    // One-line summary for telemetry (aim error in degrees, range and position in inches).
    @Override
    public String toString() {
        return cell + " " + orientation + " tags=" + tagCount
                + (hasGeometry ? String.format(" range=%.1f aimErr=%.1fdeg implied=(%.1f,%.1f)", rangeIn,
                Math.toDegrees(aimErrorRad), impliedX, impliedY) : (hasBearing
                ? String.format(" aimErr=%.1fdeg", Math.toDegrees(aimErrorRad)) : ""));
    }
}
