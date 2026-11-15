package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link ConstantsCheck#checkFieldNumbers}: the shipped CAD numbers pass, and numbers that cannot belong to one field
 * (for example one left over from the old 144 in frame) fail. Each test changes one shipped number.
 */
public class ConstantsCheckFieldTest {
    private static final double SIZE = BioBuzzConstants.Field.SIZE_IN;

    /** Runs the check on the shipped numbers, except the arguments given. */
    private static ConstantsCheck.Report check(double size, double pitch, int tiles, double axis, double[][] flowers, double xMin, double xMax) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkFieldNumbers(r, size, pitch, tiles, BioBuzzConstants.Field.HIVE_FRAME_WIDTH_X_IN,
                BioBuzzConstants.Field.HIVE_FRAME_DEPTH_Y_IN, axis, BioBuzzConstants.Field.CELL_OPENING_WIDTH_IN, flowers,
                BioBuzzConstants.Field.FLOWER_POLLEN_CENTER_FROM_WALL_IN, xMin, xMax, BioBuzzConstants.Auto.RED_LOADING_ZONE_Y_MIN_IN,
                BioBuzzConstants.Auto.RED_LOADING_ZONE_Y_MAX_IN);
        return r;
    }

    private static ConstantsCheck.Report shipped() {
        return check(SIZE, BioBuzzConstants.Field.TILE_PITCH_IN, BioBuzzConstants.Field.TILES_PER_SIDE, BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN,
                BioBuzzConstants.Field.FLOWER_CENTERS_IN, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MIN_IN, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN);
    }

    /** Situation: the shipped CAD numbers. Expected: no finding at all. */
    @Test
    public void theShippedFieldNumbersFitEachOther() {
        assertTrue(shipped().errors.toString(), shipped().errors.isEmpty());
    }

    /**
     * Situation: the old 144 in size with the CAD FLOWER centers (2.634 in from walls 141.348 in apart).
     * Expected: an ERROR naming a FLOWER, because the blue-wall and rear-wall FLOWERS are now 5.3 in from the walls.
     */
    @Test
    public void aFieldSizeLeftOverFromTheOldFrameBreaksTheFlowers() {
        ConstantsCheck.Report r = check(144.0, 24.0, 6, BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN, BioBuzzConstants.Field.FLOWER_CENTERS_IN,
                BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MIN_IN, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN);
        assertEquals(r.errors.toString(), 2, r.errors.size());
        for (String error : r.errors) {
            assertTrue(error, error.contains("FLOWER_CENTERS_IN"));
        }
    }

    /** Situation: 24 in and 20 in tiles in the 141.348 in field (they do not fit). Expected: an ERROR naming the tile pitch each time. */
    @Test
    public void tilesThatDoNotFillTheFloorAreRefused() {
        for (double pitch : new double[] {24.0, 20.0}) {
            ConstantsCheck.Report r = check(SIZE, pitch, 6, BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN, BioBuzzConstants.Field.FLOWER_CENTERS_IN,
                    BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MIN_IN, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("TILE_PITCH_IN"));
        }
    }

    /**
     * Situation: a red HIVE axis in the wrong half: 66.0 in (the 20 in opening crosses the center line).
     * Expected: an ERROR naming the axis.
     */
    @Test
    public void aHiveAxisOutsideTheRedHalfOfTheFrameIsRefused() {
        ConstantsCheck.Report r = check(SIZE, BioBuzzConstants.Field.TILE_PITCH_IN, BioBuzzConstants.Field.TILES_PER_SIDE, 66.0,
                BioBuzzConstants.Field.FLOWER_CENTERS_IN, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MIN_IN, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("RED_HIVE_AXIS_X_IN"));
    }

    /**
     * Situation: height 12.0 in (robot 13.0 in with camera) and 30.7 in (lowest cell); lane margin 12 in (robot 17.80 in, lane 40.1 in).
     * Expected: shipped values give nothing; each height is an ERROR naming Auto.HIVE_SOLID_HEIGHT_IN; the margin is a WARN about the lane.
     */
    @Test
    public void theHiveSolidHeightAndLaneMarginMustFit() {
        double tallest = Math.max(BioBuzzConstants.Robot.HEIGHT_IN, BioBuzzConstants.Vision.CAMERA_HEIGHT_IN);
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        ConstantsCheck.checkHiveSolid(ok, BioBuzzConstants.Auto.HIVE_SOLID_HEIGHT_IN, tallest, BioBuzzConstants.Field.HIVE_LOWEST_CELL_POINT_IN,
                BioBuzzConstants.Auto.HIVE_LANE_MARGIN_IN, BioBuzzConstants.Robot.WIDTH_IN);
        assertTrue(ok.errors.toString() + ok.warnings, ok.errors.isEmpty() && ok.warnings.isEmpty());
        ConstantsCheck.Report low = new ConstantsCheck.Report();
        ConstantsCheck.checkHiveSolid(low, 12.0, tallest, BioBuzzConstants.Field.HIVE_LOWEST_CELL_POINT_IN, BioBuzzConstants.Auto.HIVE_LANE_MARGIN_IN,
                BioBuzzConstants.Robot.WIDTH_IN);
        assertEquals(low.errors.toString(), 1, low.errors.size());
        assertTrue(low.errors.get(0), low.errors.get(0).contains("HIVE_SOLID_HEIGHT_IN"));
        ConstantsCheck.Report high = new ConstantsCheck.Report();
        ConstantsCheck.checkHiveSolid(high, 30.7, tallest, BioBuzzConstants.Field.HIVE_LOWEST_CELL_POINT_IN, BioBuzzConstants.Auto.HIVE_LANE_MARGIN_IN,
                BioBuzzConstants.Robot.WIDTH_IN);
        assertEquals(high.errors.toString(), 1, high.errors.size());
        ConstantsCheck.Report tight = new ConstantsCheck.Report();
        ConstantsCheck.checkHiveSolid(tight, BioBuzzConstants.Auto.HIVE_SOLID_HEIGHT_IN, tallest, BioBuzzConstants.Field.HIVE_LOWEST_CELL_POINT_IN,
                12.0, BioBuzzConstants.Robot.WIDTH_IN);
        assertTrue(tight.errors.isEmpty());
        assertEquals(tight.warnings.toString(), 1, tight.warnings.size());
        assertTrue(tight.warnings.get(0), tight.warnings.get(0).contains("allowUnderHive"));
    }

    /**
     * Situation: a FLOWER center 2.4 in from the wall (CAD: 2.634 in), a LOADING ZONE edge 0.574 in off the wall.
     * Expected: one ERROR each.
     */
    @Test
    public void aFlowerOffItsWallAndAZoneOffTheWallAreRefused() {
        double[][] flowers = {{2.4, 47.281}, {47.281, 138.714}, {138.714, 94.067}, {94.067, 2.634}};
        ConstantsCheck.Report r = check(SIZE, BioBuzzConstants.Field.TILE_PITCH_IN, BioBuzzConstants.Field.TILES_PER_SIDE,
                BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN, flowers, 0.574, BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN);
        assertEquals(r.errors.toString(), 2, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("FLOWER_CENTERS_IN[0]"));
        assertTrue(r.errors.get(1), r.errors.get(1).contains("LOADING ZONE"));
    }
}
