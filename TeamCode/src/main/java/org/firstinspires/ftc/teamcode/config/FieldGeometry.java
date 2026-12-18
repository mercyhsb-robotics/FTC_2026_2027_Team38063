// NOBODY changes this file: field, HIVE and FLOWER sizes from the official CAD (v26-27.2) and the manual.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * Field geometry, RED frame. Origin: inner red/audience wall corner; +x toward blue, +y away from the audience;
 * heading 0 = +x, counter-clockwise +. BLUE: x -> SIZE_IN - x, y -> SIZE_IN - y, heading + 180.
 */
@KineticTunable(exclude = true)  // hidden from Kinetic: every field is a read-only final, so it only cluttered the Tunables list
public final class FieldGeometry {
    private FieldGeometry() {
    }

    /** MEASURED (2026-12-02, = CAD): field size, wall face to wall face (in; the manual says about 144). */
    public static final double SIZE_IN = 141.348;
    /** Derived: the field middle on each axis (in). */
    public static final double CENTER_IN = SIZE_IN / 2.0;
    /** FIXED (CAD + AndyMark): tile pitch (in), not 24. */
    public static final double TILE_PITCH_IN = 23.5;
    /** FIXED (manual 9.2): 6 x 6 tiles; columns A-F along x from the red wall, rows 1-6 along y. */
    public static final int TILES_PER_SIDE = 6;
    /** FIXED (manual 9.8): POLLEN diameter (in). */
    public static final double POLLEN_DIAMETER_IN = 2.8;

    // ---- zones (RED; BLUE is the half-turn image) ----
    /**
     * FIXED (CAD): red LOADING ZONE, x and y ranges to the outer tape edge (in). It is 11.573 in deep: the 11 in tape
     * (checklist 3.2-3.4) starts 0.573 in off the wall, like the GARDEN tape.
     */
    public static final double RED_LOADING_ZONE_X_MIN_IN = 0.0;
    public static final double RED_LOADING_ZONE_X_MAX_IN = 11.573;
    public static final double RED_LOADING_ZONE_Y_MIN_IN = 94.584;
    public static final double RED_LOADING_ZONE_Y_MAX_IN = 117.274;
    /** FIXED (CAD): red GARDEN, x and y ranges to the outer tape edge (in), in the corner of tile A1. */
    public static final double RED_GARDEN_X_MIN_IN = 0.574;
    public static final double RED_GARDEN_X_MAX_IN = 23.264;
    public static final double RED_GARDEN_Y_MIN_IN = 0.574;
    public static final double RED_GARDEN_Y_MAX_IN = 2.574;
    /** FIXED (CAD): x of the 4 red GARDEN POLLEN centers (in). */
    @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
    public static final double[] RED_GARDEN_POLLEN_X_IN = {1.40, 4.29, 7.18, 10.07};
    /** FIXED (CAD): y of those centers: one POLLEN radius off the audience wall (in). */
    public static final double RED_GARDEN_POLLEN_Y_IN = 1.40;
    /** FIXED (CAD): the ALLIANCE AREA spans this y range along the side wall (in); route diagrams only. */
    public static final double RENDER_ALLIANCE_AREA_Y_MIN_IN = 22.26;
    public static final double RENDER_ALLIANCE_AREA_Y_MAX_IN = 119.08;

    // ---- HIVE frame: only the foot bars and four leaning legs are low enough to touch the robot ----
    /** FIXED (CAD): HIVE frame width along x (in); the red and blue HIVE share it. */
    public static final double HIVE_FRAME_WIDTH_X_IN = 49.466;
    /** FIXED (CAD): HIVE frame depth along y (in), centered on the field. */
    public static final double HIVE_FRAME_DEPTH_Y_IN = 38.944;
    /** FIXED (CAD): half the gap between the inner faces of the two foot bars (in). */
    public static final double HIVE_FOOT_BAR_INNER_HALF_GAP_IN = 22.75;
    /** FIXED (CAD): foot bar height (in). */
    public static final double HIVE_FOOT_BAR_HEIGHT_IN = 2.148;
    /** FIXED (CAD): leg middle on its foot bar, from the HIVE center, along x and y (in). */
    public static final double HIVE_LEG_FOOT_HALF_SPAN_X_IN = 23.811;
    public static final double HIVE_LEG_FOOT_HALF_SPAN_Y_IN = 18.561;
    /** FIXED (CAD): height where a leg starts, on top of the foot cap (in). */
    public static final double HIVE_LEG_FOOT_Z_IN = 0.533;
    /** FIXED (CAD): how far a leg leans toward the HIVE center per inch up, along x and y (in/in). */
    public static final double HIVE_LEG_LEAN_X_PER_Z = 0.2777;
    public static final double HIVE_LEG_LEAN_Y_PER_Z = 0.4452;
    /** FIXED (CAD): half a leg's width seen from above (in). */
    public static final double HIVE_LEG_HALF_WIDTH_IN = 0.55;
    /** FIXED (CAD): lowest cell point, the rim of a DOWN cell (in); the HIVE solid is valid only below it. */
    public static final double HIVE_LOWEST_CELL_POINT_IN = 30.652;

    // ---- HIVE cells ("out" = distance from the pivot plane y = CENTER_IN) ----
    /** MEASURED (2026-12-02, = manual Fig 9-10): distance between the two HIVE axes (in). */
    public static final double HIVE_AXIS_SPACING_IN = 25.5;
    /** FIXED: x of the red HIVE axis, the center line of its cell openings (in). */
    public static final double RED_HIVE_AXIS_X_IN = CENTER_IN - HIVE_AXIS_SPACING_IN / 2.0;
    /** FIXED (CAD): cell opening width (in). */
    public static final double CELL_OPENING_WIDTH_IN = 20.03;
    /** FIXED (CAD): cell top-view width along x, side walls included (in). */
    public static final double CELL_PLAN_WIDTH_X_IN = 21.06;
    /** FIXED (CAD, +/- 1 in): UP cell top-view outline, near and far end, out from the pivot line (in). */
    public static final double UP_CELL_PLAN_OUT_NEAR_IN = 1.62;
    public static final double UP_CELL_PLAN_OUT_FAR_IN = 20.06;
    /** FIXED (CAD): the same for a DOWN cell; it is 35.5 in or more up, so a robot passes under it. */
    public static final double DOWN_CELL_PLAN_OUT_NEAR_IN = 2.72;
    public static final double DOWN_CELL_PLAN_OUT_FAR_IN = 25.13;
    /** MEASURED (2026-12-02, = CAD): UP cell aim point (opening center): out (in) and height (in). */
    public static final double UP_CELL_ORIGIN_OUT_IN = 16.518;
    public static final double UP_CELL_ORIGIN_Z_IN = 58.254;
    /** FIXED (CAD): UP cell AprilTag row middle: out (in) and height (in). */
    public static final double UP_CELL_TAG_ROW_OUT_IN = 13.104;
    public static final double UP_CELL_TAG_ROW_Z_IN = 49.791;
    /** FIXED (CAD): DOWN cell AprilTag row: height (in) and out (in); the height tells UP from DOWN. */
    public static final double DOWN_CELL_TAG_ROW_Z_IN = 35.522;
    public static final double DOWN_CELL_TAG_ROW_OUT_IN = 11.611;
    /** FIXED (CAD): HIVE pivot axle height (in), on the pivot plane y = CENTER_IN. */
    public static final double HIVE_PIVOT_Z_IN = 43.95;
    /** FIXED (CAD): a tip turns a cell this far about the pivot axle (deg). */
    public static final double HIVE_TIP_ANGLE_DEG = 60.0;
    /** FIXED (CAD): cell base, opening axis and tag sticker tilt from horizontal (deg). */
    public static final double CELL_TILT_DEG = 30.0;
    /** FIXED (FTC SDK): tag row distance behind the cell front, along the tilted base (in). */
    public static final double TAG_ROW_BEHIND_CELL_FRONT_IN = 7.1874;
    /** FIXED (FTC SDK): aim point distance inside the cell from the sticker plane (in). */
    public static final double CLUSTER_ORIGIN_ABOVE_STICKER_IN = 5.622;

    // ---- AprilTags on the cells ----
    /** FIXED (manual 9.9): tag centers along the sticker from its centerline, in tag-ID order (in). */
    @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
    public static final double[] TAG_X_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
    /** FIXED (manual 9.9): tags per cell. */
    public static final int TAGS_PER_CLUSTER = 4;
    /** FIXED (manual 9.9): first tag ID of each cell: red rear, red audience, blue audience, blue rear. */
    public static final int RED_REAR_BASE_TAG_ID = 30;
    public static final int RED_AUDIENCE_BASE_TAG_ID = 34;
    public static final int BLUE_AUDIENCE_BASE_TAG_ID = 38;
    public static final int BLUE_REAR_BASE_TAG_ID = 42;
    /** FIXED (manual Fig 10-2): side of each HIVE's UP cell at the match start. */
    public static final Side RED_UP_SIDE_AT_MATCH_START = Side.AUDIENCE;
    public static final Side BLUE_UP_SIDE_AT_MATCH_START = Side.REAR;

    // ---- FLOWERS (what the robot can hit: plate, supports, rings, pipes and the wall bracket) ----
    /** FIXED (CAD): {x, y} of each FLOWER's POLLEN stack (in): red, rear, blue, audience wall. */
    @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
    public static final double[][] FLOWER_CENTERS_IN = {
            {2.634, 47.281}, {47.281, 138.714}, {138.714, 94.067}, {94.067, 2.634}};
    /** FIXED (CAD): FLOWER base plate depth from its back edge (in); the plate is what a robot hits. */
    public static final double FLOWER_PLATE_DEPTH_IN = 4.871;
    /** FIXED (CAD): gap between the plate's back edge and the wall (in). */
    public static final double FLOWER_PLATE_GAP_TO_WALL_IN = 0.162;
    /** Derived: the plate's field-side edge from the wall, gap + depth (in); the keep-out box reaches the wall. */
    public static final double FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN = FLOWER_PLATE_GAP_TO_WALL_IN + FLOWER_PLATE_DEPTH_IN;
    /** FIXED (CAD): plate length along the wall, centered on the FLOWER (in). */
    public static final double FLOWER_PLATE_ALONG_WALL_IN = 5.95;
    /** FIXED (CAD): POLLEN stack center line out from the wall (in); the FLOWER centers lie on it. */
    public static final double FLOWER_POLLEN_CENTER_FROM_WALL_IN = 2.634;
    /** FIXED (CAD): the wall bracket holding a FLOWER sticks out this far from the wall (in). */
    public static final double FLOWER_BRACKET_PROTRUSION_IN = 1.67;
    /** FIXED (CAD): bracket length along the wall (in); 0.36 in past each plate end. */
    public static final double FLOWER_BRACKET_ALONG_WALL_IN = 6.67;
    /** FIXED (CAD): bracket bottom and top above the tile (in). */
    public static final double FLOWER_BRACKET_BOTTOM_Z_IN = 11.437;
    public static final double FLOWER_BRACKET_TOP_Z_IN = 11.837;
}
