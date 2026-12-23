package org.firstinspires.ftc.teamcode.logic.field;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * The BIOBUZZ field for the auto-shoot logic: four HIVE cells, the HIVE frame, the FLOWER keep-outs and which cell starts UP.
 * Numbers from {@link FieldGeometry}; inches, origin at the audience/red wall corner, +x toward blue, +y away from the audience.
 */
public final class FieldModel {

    /** The numbers a test may change (to block every park spot), in inches. */
    public static final class Params {
        /** Length of a FLOWER keep-out along its wall, centered on the FLOWER. */
        public double flowerAlongWall = FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN;
        /** How far a FLOWER keep-out reaches out from its wall (the plate's field-side edge). */
        public double flowerDepth = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
    }

    private final Params p;
    private final CellSpec[][] cells = new CellSpec[2][2];   // [alliance][side]
    private final Rect fieldRect;
    private final Rect hiveFrame;
    private final HiveSolid hiveSolid;
    private final List<Rect> flowerKeepOuts;

    /** The model with the real field numbers. */
    public FieldModel() {
        this(new Params());
    }

    /** A model with custom FLOWER keep-outs (unit tests). */
    public FieldModel(Params params) {
        this.p = params;
        double c = center();

        CellSpec redAudience = redCell(Side.AUDIENCE, FieldGeometry.RED_AUDIENCE_BASE_TAG_ID);
        CellSpec redRear = redCell(Side.REAR, FieldGeometry.RED_REAR_BASE_TAG_ID);
        // A blue cell on side S is the half-turn image of the red cell on the OPPOSITE side.
        CellSpec blueAudience = rotated(redRear, Alliance.BLUE, Side.AUDIENCE, FieldGeometry.BLUE_AUDIENCE_BASE_TAG_ID);
        CellSpec blueRear = rotated(redAudience, Alliance.BLUE, Side.REAR, FieldGeometry.BLUE_REAR_BASE_TAG_ID);

        cells[Alliance.RED.ordinal()][Side.AUDIENCE.ordinal()] = redAudience;
        cells[Alliance.RED.ordinal()][Side.REAR.ordinal()] = redRear;
        cells[Alliance.BLUE.ordinal()][Side.AUDIENCE.ordinal()] = blueAudience;
        cells[Alliance.BLUE.ordinal()][Side.REAR.ordinal()] = blueRear;

        fieldRect = new Rect(0, size(), 0, size());
        hiveFrame = Rect.centered(c, c, FieldGeometry.HIVE_FRAME_WIDTH_X_IN, FieldGeometry.HIVE_FRAME_DEPTH_Y_IN);
        hiveSolid = HiveSolid.of(c, AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN);

        List<Rect> flowers = new ArrayList<Rect>();
        for (double[] f : FieldGeometry.FLOWER_CENTERS_IN) {
            flowers.add(flowerRect(f[0], f[1]));
        }
        flowerKeepOuts = Collections.unmodifiableList(flowers);
    }

    /** Builds a RED cell: y = center - out on the AUDIENCE side, center + out on the REAR side. */
    private CellSpec redCell(Side side, int baseTagId) {
        double c = center();
        int s = side.ySign();
        double axisX = FieldGeometry.RED_HIVE_AXIS_X_IN;
        return new CellSpec(Alliance.RED, side, baseTagId, axisX,
                axisX, c + s * FieldGeometry.UP_CELL_ORIGIN_OUT_IN, FieldGeometry.UP_CELL_ORIGIN_Z_IN,
                c + s * FieldGeometry.UP_CELL_TAG_ROW_OUT_IN, FieldGeometry.UP_CELL_TAG_ROW_Z_IN,
                c + s * FieldGeometry.DOWN_CELL_TAG_ROW_OUT_IN, FieldGeometry.DOWN_CELL_TAG_ROW_Z_IN,
                FieldGeometry.TAG_X_OFFSETS_IN);
    }

    /** The BLUE cell that is the half-turn image of a RED cell (x and y become size - value, heights stay). */
    private CellSpec rotated(CellSpec red, Alliance alliance, Side side, int baseTagId) {
        double s = size();
        return new CellSpec(alliance, side, baseTagId,
                alliance.fromRedX(red.axisX, s),
                alliance.fromRedX(red.originX, s), alliance.fromRedY(red.originY, s), red.originZ,
                alliance.fromRedY(red.tagRowY, s), red.tagRowZ, alliance.fromRedY(red.downTagRowY, s), red.downTagRowZ,
                FieldGeometry.TAG_X_OFFSETS_IN);
    }

    /** A FLOWER keep-out box: from its wall out to {@code flowerDepth}, long side along the wall, centered on the FLOWER. */
    private Rect flowerRect(double cx, double cy) {
        double half = p.flowerAlongWall / 2.0;
        // The nearest of the four walls is the one the FLOWER is mounted on.
        double toRed = cx;
        double toBlue = size() - cx;
        double toAudience = cy;
        double toRear = size() - cy;
        double nearest = Math.min(Math.min(toRed, toBlue), Math.min(toAudience, toRear));
        if (nearest == toRed) {
            return new Rect(0, p.flowerDepth, cy - half, cy + half);
        }
        if (nearest == toBlue) {
            return new Rect(size() - p.flowerDepth, size(), cy - half, cy + half);
        }
        if (nearest == toAudience) {
            return new Rect(cx - half, cx + half, 0, p.flowerDepth);
        }
        return new Rect(cx - half, cx + half, size() - p.flowerDepth, size());
    }

    /** Side length of the square field, in inches. */
    public double size() {
        return FieldGeometry.SIZE_IN;
    }

    /** The field's middle on each axis, in inches; the HIVE sits here and y = center splits the two sides. */
    public double center() {
        return size() / 2.0;
    }

    /** The cell of the given alliance's HIVE on the given side (never null). */
    public CellSpec cell(Alliance alliance, Side side) {
        return cells[alliance.ordinal()][side.ordinal()];
    }

    /** Which cell of this alliance's HIVE is UP when the match starts. */
    public Side initialUpSide(Alliance alliance) {
        return alliance == Alliance.RED ? FieldGeometry.RED_UP_SIDE_AT_MATCH_START : FieldGeometry.BLUE_UP_SIDE_AT_MATCH_START;
    }

    /** The whole field as a box (0..size on both axes). */
    public Rect fieldRect() {
        return fieldRect;
    }

    /** The HIVE frame footprint (feet and base rails). */
    public Rect hiveFrame() {
        return hiveFrame;
    }

    /** The four FLOWER keep-out boxes (unmodifiable), in the same order as the flower centers in the constants. */
    public List<Rect> flowerKeepOuts() {
        return flowerKeepOuts;
    }

    /** The exact HIVE solid below the robot's height: two foot bars and four leg stubs, with the open lane between them. */
    public HiveSolid hiveSolid() {
        return hiveSolid;
    }

    /** Fixed obstacles to avoid: the HIVE frame as ONE box (the lane under it is NOT open) and the four FLOWERS. New list each call. */
    public List<Rect> hardObstacles() {
        return hardObstacles(false);
    }

    /**
     * Like {@link #hardObstacles()}, but with {@code allowUnderHive} the HIVE is the boxes of its pieces, so the lane under it stays open.
     * {@link #hardPolygons} gives the exact pieces.
     */
    public List<Rect> hardObstacles(boolean allowUnderHive) {
        List<Rect> all = new ArrayList<Rect>();
        if (allowUnderHive) {
            for (ConvexPolygon piece : hiveSolid.pieces()) {
                all.add(piece.bounds());
            }
        } else {
            all.add(hiveFrame);
        }
        all.addAll(flowerKeepOuts);
        return all;
    }

    /** The exact HIVE pieces as polygons (two foot bars, four leg stubs). No FLOWER keep-outs: see {@link #flowerKeepOuts()}. */
    public List<ConvexPolygon> hardPolygons() {
        return hiveSolid.pieces();
    }

    /**
     * The cell an AprilTag ID belongs to, or null if it is not a HIVE tag.
     * Default IDs: 30-33 red rear, 34-37 red audience, 38-41 blue audience, 42-45 blue rear.
     */
    public CellSpec cellForTag(int tagId) {
        for (Alliance a : Alliance.values()) {
            for (Side s : Side.values()) {
                CellSpec cell = cell(a, s);
                if (cell.ownsTag(tagId)) {
                    return cell;
                }
            }
        }
        return null;
    }
}
