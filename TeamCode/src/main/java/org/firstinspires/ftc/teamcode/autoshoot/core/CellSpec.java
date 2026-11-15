package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * One HIVE CELL's aim point and AprilTag layout while the cell is UP (the only cell POLLEN goes into). Built by {@link FieldModel}.
 * Aim point = middle of the opening; the sticker has four consecutive AprilTags. Field frame, in: +x toward blue, +y away from audience.
 */
public final class CellSpec {
    public final Alliance alliance;
    public final Side side;

    /** First of the four consecutive AprilTag IDs on this cell's sticker. */
    public final int baseTagId;

    /** Field x of the HIVE center line this cell hangs from, in inches. */
    public final double axisX;

    /** Field position of the aim point when this cell is UP, in inches. */
    public final double originX;
    public final double originY;
    /** Aim point height above the floor, in inches (the floor-plan logic does not use it). */
    public final double originZ;

    /** Field y and height of the AprilTag row when this cell is UP, in inches. */
    public final double tagRowY;
    public final double tagRowZ;

    /** Field y and height of the AprilTag row when this cell is DOWN, in inches (the UP row turned 60 degrees about the pivot axle). */
    public final double downTagRowY;
    public final double downTagRowZ;

    /** +1 if tag IDs run toward +x on the field, -1 if toward -x (+1 for AUDIENCE cells, -1 for REAR cells). */
    public final int tagXSign;

    /** Direction the opening faces, in radians: -y for the audience side, +y for the rear. */
    public final double facingHeading;

    /** Tag centers along the sticker, in inches from its centerline, in tag-ID order. */
    private final double[] tagXOffsets;

    /** Normally called only by {@link FieldModel}. The tag offsets are copied. */
    public CellSpec(Alliance alliance, Side side, int baseTagId, double axisX,
                    double originX, double originY, double originZ,
                    double tagRowY, double tagRowZ, double downTagRowY, double downTagRowZ, double[] tagXOffsets) {
        this.alliance = alliance;
        this.side = side;
        this.baseTagId = baseTagId;
        this.axisX = axisX;
        this.originX = originX;
        this.originY = originY;
        this.originZ = originZ;
        this.tagRowY = tagRowY;
        this.tagRowZ = tagRowZ;
        this.downTagRowY = downTagRowY;
        this.downTagRowZ = downTagRowZ;
        this.tagXSign = side == Side.AUDIENCE ? 1 : -1;
        this.facingHeading = side.openingFacingHeading();
        this.tagXOffsets = tagXOffsets.clone();
    }

    /** How many tags the sticker has (four). */
    public int tagCount() {
        return tagXOffsets.length;
    }

    /** True if this AprilTag ID is one of this cell's tags. */
    public boolean ownsTag(int id) {
        return id >= baseTagId && id < baseTagId + tagXOffsets.length;
    }

    /** Index 0..3 of a tag in ID order, or -1 if it is not on this cell. */
    public int tagIndex(int id) {
        return ownsTag(id) ? id - baseTagId : -1;
    }

    /** Field x of the center of tag number {@code index} (0-3) when this cell is UP. */
    public double tagFieldX(int index) {
        return axisX + tagXSign * tagXOffsets[index];
    }

    /** Offset of tag {@code index} from the sticker centerline, in inches. */
    public double tagOffsetAlongSticker(int index) {
        return tagXOffsets[index];
    }

    @Override
    public String toString() {
        return alliance + " " + side + " cell (tags " + baseTagId + "-" + (baseTagId + tagCount() - 1) + ")";
    }
}
