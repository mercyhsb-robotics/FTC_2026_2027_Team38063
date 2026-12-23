package org.firstinspires.ftc.teamcode.logic.vision;

import org.firstinspires.ftc.teamcode.logic.field.CellSpec;

/**
 * One HIVE cell's AprilTags (up to four) in one frame, from {@link ClusterAnalyzer}. Fields are NaN unless hasGeometry or hasBearing says
 * they are valid.
 */
public final class ClusterView {
    public enum Orientation {
        /** Tipped up toward the robot: can be shot into. */
        UP,
        /** Do not shoot at it (the other cell is up). */
        DOWN,
        /** Too few tags, too close together, or conflicting clues. */
        UNKNOWN
    }

    public final CellSpec cell;
    public final int tagCount;
    public final Orientation orientation;

    /** True if the tag-row center, range and implied position are valid (UP, with 3D positions). */
    public final boolean hasGeometry;
    /** Tag-row center in the robot frame (in). */
    public final double centerForwardIn;
    public final double centerLeftIn;
    /** Horizontal range from the ball exit to the aim point (in). */
    public final double rangeIn;
    /** Turn that points the shooter at the aim point (rad, + = counter-clockwise). */
    public final double aimErrorRad;
    /** Robot center implied by this cluster and the heading (field, in). */
    public final double impliedX;
    public final double impliedY;
    /** True if {@link #aimErrorRad} is valid: needs UP, not 3D positions. */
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

    @Override
    public String toString() {
        return cell + " " + orientation + " tags=" + tagCount
                + (hasGeometry ? String.format(" range=%.1f aimErr=%.1fdeg implied=(%.1f,%.1f)", rangeIn,
                Math.toDegrees(aimErrorRad), impliedX, impliedY) : (hasBearing
                ? String.format(" aimErr=%.1fdeg", Math.toDegrees(aimErrorRad)) : ""));
    }
}
