package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * The BIOBUZZ field for the auto-shoot logic: four HIVE cells, the HIVE frame, FLOWER keep-outs (no-go boxes) and which cell starts UP.
 * Pedro field frame (in): origin = audience/red wall corner, +x toward blue, +y away from audience. AUDIENCE = small y, REAR = large y.
 */
public final class FieldModel {

    /** All inputs of the model, in inches. Defaults come from {@link BioBuzzConstants.Field}; public so a test can change one number. */
    public static final class Params {
        /** Side length of the square field. */
        public double size = BioBuzzConstants.Field.SIZE_IN;
        /** Robot height for the HIVE solid: parts of the HIVE higher than this are ignored (see {@link HiveSolid}). */
        public double hiveSolidHeight = BioBuzzConstants.Auto.HIVE_SOLID_HEIGHT_IN;
        /** Width of the HIVE frame along x. */
        public double frameWidthX = BioBuzzConstants.Field.HIVE_FRAME_WIDTH_X_IN;
        /** Depth of the HIVE frame along y. */
        public double frameDepthY = BioBuzzConstants.Field.HIVE_FRAME_DEPTH_Y_IN;
        /** x of the RED alliance's HIVE center line. */
        public double redHiveAxisX = BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN;
        /** Distance along y from the HIVE pivot plane (y = field center) to the aim point of an UP cell. */
        public double upOriginOut = BioBuzzConstants.Field.UP_CELL_ORIGIN_OUT_IN;
        /** Height of that aim point above the floor. */
        public double upOriginZ = BioBuzzConstants.Field.UP_CELL_ORIGIN_Z_IN;
        /** How far out from the pivot plane the AprilTag row of an UP cell is, along y. */
        public double tagRowOut = BioBuzzConstants.Field.UP_CELL_TAG_ROW_OUT_IN;
        /** Height of the AprilTag row of an UP cell. */
        public double tagRowZ = BioBuzzConstants.Field.UP_CELL_TAG_ROW_Z_IN;
        /** Height of the AprilTag row of a DOWN cell (tells UP from DOWN by height). */
        public double downTagRowZ = BioBuzzConstants.Field.DOWN_CELL_TAG_ROW_Z_IN;
        /** Distance along y from the pivot plane to the AprilTag row of a DOWN cell (it swings toward the pivot as it tips). */
        public double downTagRowOut = BioBuzzConstants.Field.DOWN_CELL_TAG_ROW_OUT_IN;
        /** Tag centers along the sticker, measured from its centerline, in tag-ID order. */
        public double[] tagXOffsets = BioBuzzConstants.Field.TAG_X_OFFSETS_IN;
        /** First AprilTag ID of each cell's four consecutive IDs. */
        public int redRearBaseId = BioBuzzConstants.Field.RED_REAR_BASE_TAG_ID;
        public int redAudienceBaseId = BioBuzzConstants.Field.RED_AUDIENCE_BASE_TAG_ID;
        public int blueAudienceBaseId = BioBuzzConstants.Field.BLUE_AUDIENCE_BASE_TAG_ID;
        public int blueRearBaseId = BioBuzzConstants.Field.BLUE_REAR_BASE_TAG_ID;
        /** Which cell of each alliance's HIVE is UP when the match starts. */
        public Side redUpAtStart = BioBuzzConstants.Field.RED_UP_SIDE_AT_MATCH_START;
        public Side blueUpAtStart = BioBuzzConstants.Field.BLUE_UP_SIDE_AT_MATCH_START;
        /** The {x, y} centers of the four FLOWER plates in the RED frame, in field inches. */
        public double[][] flowerCenters = BioBuzzConstants.Field.FLOWER_CENTERS_IN;
        /** Length of a FLOWER keep-out along its wall, centered on the FLOWER's center line, in inches. */
        public double flowerAlongWall = BioBuzzConstants.Field.FLOWER_KEEPOUT_ALONG_WALL_IN;
        /** How far a FLOWER keep-out reaches out from its wall (the plate's field-side edge), in inches. */
        public double flowerDepth = BioBuzzConstants.Field.FLOWER_KEEPOUT_DEPTH_IN;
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

    /** A model with custom numbers (used by unit tests). */
    public FieldModel(Params params) {
        this.p = params;
        double c = p.size / 2.0;

        // RED cells: audience at y = c - out, rear at y = c + out (c = field center).
        CellSpec redAudience = new CellSpec(Alliance.RED, Side.AUDIENCE, p.redAudienceBaseId, p.redHiveAxisX,
                p.redHiveAxisX, c - p.upOriginOut, p.upOriginZ, c - p.tagRowOut, p.tagRowZ, c - p.downTagRowOut,
                p.downTagRowZ, p.tagXOffsets);
        CellSpec redRear = new CellSpec(Alliance.RED, Side.REAR, p.redRearBaseId, p.redHiveAxisX,
                p.redHiveAxisX, c + p.upOriginOut, p.upOriginZ, c + p.tagRowOut, p.tagRowZ, c + p.downTagRowOut,
                p.downTagRowZ, p.tagXOffsets);
        // A blue cell on side S is the half-turn image of the red cell on the OPPOSITE side.
        CellSpec blueAudience = rotated(redRear, Alliance.BLUE, Side.AUDIENCE, p.blueAudienceBaseId);
        CellSpec blueRear = rotated(redAudience, Alliance.BLUE, Side.REAR, p.blueRearBaseId);

        cells[Alliance.RED.ordinal()][Side.AUDIENCE.ordinal()] = redAudience;
        cells[Alliance.RED.ordinal()][Side.REAR.ordinal()] = redRear;
        cells[Alliance.BLUE.ordinal()][Side.AUDIENCE.ordinal()] = blueAudience;
        cells[Alliance.BLUE.ordinal()][Side.REAR.ordinal()] = blueRear;

        // Rect(x0, x1, y0, y1): the whole field.
        fieldRect = new Rect(0, p.size, 0, p.size);
        hiveFrame = Rect.centered(c, c, p.frameWidthX, p.frameDepthY);
        hiveSolid = HiveSolid.of(c, p.hiveSolidHeight);

        List<Rect> flowers = new ArrayList<Rect>();
        for (double[] f : p.flowerCenters) {
            flowers.add(flowerRect(f[0], f[1]));
        }
        flowerKeepOuts = Collections.unmodifiableList(flowers);
    }

    /** Builds the BLUE cell that is the half-turn image of a RED cell (x and y become size - value, heights stay). */
    private CellSpec rotated(CellSpec red, Alliance alliance, Side side, int baseTagId) {
        double s = p.size;
        return new CellSpec(alliance, side, baseTagId,
                alliance.fromRedX(red.axisX, s),
                alliance.fromRedX(red.originX, s), alliance.fromRedY(red.originY, s), red.originZ,
                alliance.fromRedY(red.tagRowY, s), red.tagRowZ, alliance.fromRedY(red.downTagRowY, s), red.downTagRowZ,
                p.tagXOffsets);
    }

    /** A FLOWER keep-out box: from its wall out to {@code flowerDepth}, long side along the wall, centered on the FLOWER. */
    private Rect flowerRect(double cx, double cy) {
        double half = p.flowerAlongWall / 2.0;
        // The nearest of the four walls is the one the FLOWER is mounted on.
        double toRed = cx;
        double toBlue = p.size - cx;
        double toAudience = cy;
        double toRear = p.size - cy;
        double nearest = Math.min(Math.min(toRed, toBlue), Math.min(toAudience, toRear));
        if (nearest == toRed) {
            return new Rect(0, p.flowerDepth, cy - half, cy + half);
        }
        if (nearest == toBlue) {
            return new Rect(p.size - p.flowerDepth, p.size, cy - half, cy + half);
        }
        if (nearest == toAudience) {
            return new Rect(cx - half, cx + half, 0, p.flowerDepth);
        }
        return new Rect(cx - half, cx + half, p.size - p.flowerDepth, p.size);
    }

    /** Side length of the square field, in inches. */
    public double size() {
        return p.size;
    }

    /** The field's middle on each axis, in inches; the HIVE sits here and y = center splits the two sides. */
    public double center() {
        return p.size / 2.0;
    }

    /** The cell of the given alliance's HIVE on the given side (never null). */
    public CellSpec cell(Alliance alliance, Side side) {
        return cells[alliance.ordinal()][side.ordinal()];
    }

    /** Which cell of this alliance's HIVE is UP when the match starts. */
    public Side initialUpSide(Alliance alliance) {
        return alliance == Alliance.RED ? p.redUpAtStart : p.blueUpAtStart;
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
