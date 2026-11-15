package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Checks the AprilTag centers of the field model (all 16 tags, both HIVE states) against the field CAD, and the tip and tilt geometry.
 * State A is the match start (red audience cell and blue rear cell UP); state B is after one tip.
 */
public class CadTagCentersTest {
    /** Tolerance for numbers copied from the CAD, in; the CAD itself is only symmetric to 0.017 in. */
    private static final double CAD_TOLERANCE_IN = 0.02;
    /** Tolerance for the exact mechanics (60 degree turn, 30 degree tilt), in; the constants are rounded to three decimals. */
    private static final double ROUNDING_IN = 0.002;

    /** {tag ID, x, y in A, z in A, y in B, z in B}, in inches, wall-corner frame, from field_cad_tags.csv. */
    private static final double[][] CAD_TAGS = {
            {30, 64.432, 82.285, 35.522, 83.778, 49.791},
            {31, 60.682, 82.285, 35.522, 83.778, 49.791},
            {32, 55.182, 82.285, 35.522, 83.778, 49.791},
            {33, 51.432, 82.285, 35.522, 83.778, 49.791},
            {34, 51.432, 57.570, 49.791, 59.063, 35.522},
            {35, 55.182, 57.570, 49.791, 59.063, 35.522},
            {36, 60.682, 57.570, 49.791, 59.063, 35.522},
            {37, 64.432, 57.570, 49.791, 59.063, 35.522},
            {38, 76.932, 59.063, 35.522, 57.570, 49.791},
            {39, 80.682, 59.063, 35.522, 57.570, 49.791},
            {40, 86.182, 59.063, 35.522, 57.570, 49.791},
            {41, 89.932, 59.063, 35.522, 57.570, 49.791},
            {42, 89.932, 83.778, 49.791, 82.285, 35.522},
            {43, 86.182, 83.778, 49.791, 82.285, 35.522},
            {44, 80.682, 83.778, 49.791, 82.285, 35.522},
            {45, 76.932, 83.778, 49.791, 82.285, 35.522}};

    private final FieldModel field = new FieldModel();

    /** The model's center {x, y, z} of tag {@code id} in state A (match start) or B (after one tip), in. */
    private double[] modelCenter(int id, boolean stateA) {
        CellSpec cell = field.cellForTag(id);
        assertNotNull("tag " + id + " belongs to a cell", cell);
        boolean cellIsUpInStateA = field.initialUpSide(cell.alliance) == cell.side;
        boolean up = cellIsUpInStateA == stateA;
        return new double[] {cell.tagFieldX(cell.tagIndex(id)), up ? cell.tagRowY : cell.downTagRowY, up ? cell.tagRowZ : cell.downTagRowZ};
    }

    /** Situation: all 16 tags in both HIVE states. Expected: the model's x, y and z match the CAD table within 0.02 in. */
    @Test
    public void everyTagCenterMatchesTheCadInBothStates() {
        assertEquals(16, CAD_TAGS.length);
        for (double[] t : CAD_TAGS) {
            int id = (int) t[0];
            double[] a = modelCenter(id, true);
            double[] b = modelCenter(id, false);
            assertEquals("tag " + id + " x", t[1], a[0], CAD_TOLERANCE_IN);
            assertEquals("tag " + id + " y at match start", t[2], a[1], CAD_TOLERANCE_IN);
            assertEquals("tag " + id + " z at match start", t[3], a[2], CAD_TOLERANCE_IN);
            assertEquals("tag " + id + " x after a tip", t[1], b[0], CAD_TOLERANCE_IN);
            assertEquals("tag " + id + " y after a tip", t[4], b[1], CAD_TOLERANCE_IN);
            assertEquals("tag " + id + " z after a tip", t[5], b[2], CAD_TOLERANCE_IN);
        }
    }

    /**
     * Situation: the OLD report's row heights and aim point (49.85, 35.58, 58.31 in).
     * Expected: each is off by more than the 0.02 in tolerance.
     */
    @Test
    public void theOldReportsRowHeightsWouldNotPassThePin() {
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        assertTrue(Math.abs(49.85 - aud.tagRowZ) > CAD_TOLERANCE_IN);
        assertTrue(Math.abs(35.58 - aud.downTagRowZ) > CAD_TOLERANCE_IN);
        assertTrue(Math.abs(58.31 - aud.originZ) > CAD_TOLERANCE_IN);
        assertEquals(49.791, aud.tagRowZ, ROUNDING_IN);
    }

    /**
     * Situation: the UP row turned 60 degrees about the pivot axle (height 43.95 in).
     * Expected: it lands on the DOWN row (11.611 in out, 35.522 in up); the rear cell mirrors it.
     */
    @Test
    public void aTipTurnsTheUpRowIntoTheDownRowAboutThePivotAxle() {
        double tip = Math.toRadians(BioBuzzConstants.Field.HIVE_TIP_ANGLE_DEG);
        assertEquals(60.0, BioBuzzConstants.Field.HIVE_TIP_ANGLE_DEG, 0.0);
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        // Relative to the pivot axle: distance out toward the audience (positive) and height above it.
        double out = field.center() - aud.tagRowY;
        double up = aud.tagRowZ - BioBuzzConstants.Field.HIVE_PIVOT_Z_IN;
        double downOut = out * Math.cos(tip) + up * Math.sin(tip);
        double downUp = -out * Math.sin(tip) + up * Math.cos(tip);
        assertEquals("DOWN row out from the pivot plane", field.center() - aud.downTagRowY, downOut, ROUNDING_IN);
        assertEquals("DOWN row height", aud.downTagRowZ, BioBuzzConstants.Field.HIVE_PIVOT_Z_IN + downUp, ROUNDING_IN);
        // The rotation keeps the distance to the axle (arc radius 14.35 in).
        assertEquals(Math.hypot(out, up), Math.hypot(field.center() - aud.downTagRowY, aud.downTagRowZ - BioBuzzConstants.Field.HIVE_PIVOT_Z_IN), ROUNDING_IN);
        // The rear cell mirrors the audience cell about the pivot plane.
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        assertEquals(aud.tagRowY - field.center(), field.center() - rear.tagRowY, ROUNDING_IN);
        assertEquals(aud.downTagRowY - field.center(), field.center() - rear.downTagRowY, ROUNDING_IN);
        assertEquals(aud.downTagRowZ, rear.downTagRowZ, ROUNDING_IN);
    }

    /**
     * Situation: aim point from the tag row, the 30 degree cell tilt, 7.1874 in (tag row to cell front), 5.622 in (sticker to origin).
     * Expected: 16.518 in out and 58.254 in up, equal to the constants within 0.002 in.
     */
    @Test
    public void theAimPointFollowsFromTheTagRowAndTheThirtyDegreeTilt() {
        double tilt = Math.toRadians(BioBuzzConstants.Field.CELL_TILT_DEG);
        assertEquals(30.0, BioBuzzConstants.Field.CELL_TILT_DEG, 0.0);
        double out = BioBuzzConstants.Field.UP_CELL_TAG_ROW_OUT_IN + BioBuzzConstants.Field.TAG_ROW_BEHIND_CELL_FRONT_IN * Math.cos(tilt)
                - BioBuzzConstants.Field.CLUSTER_ORIGIN_ABOVE_STICKER_IN * Math.sin(tilt);
        double z = BioBuzzConstants.Field.UP_CELL_TAG_ROW_Z_IN + BioBuzzConstants.Field.TAG_ROW_BEHIND_CELL_FRONT_IN * Math.sin(tilt)
                + BioBuzzConstants.Field.CLUSTER_ORIGIN_ABOVE_STICKER_IN * Math.cos(tilt);
        assertEquals(BioBuzzConstants.Field.UP_CELL_ORIGIN_OUT_IN, out, ROUNDING_IN);
        assertEquals(BioBuzzConstants.Field.UP_CELL_ORIGIN_Z_IN, z, ROUNDING_IN);
        // Same in the model: aim point minus tag row, as ClusterAnalyzer uses it.
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        assertEquals(3.414, aud.tagRowY - aud.originY, ROUNDING_IN);
    }

    /**
     * Situation: the tag facing (normal 0, -0.5, -0.866 for the red audience cell while UP: 60 degrees below horizontal).
     * Expected: the horizontal part faces the same way as the opening (-y for the audience cell); after a tip it flips.
     */
    @Test
    public void theTagsFaceTheSideTheOpeningFacesWhileTheCellIsUp() {
        assertEquals(60.0, 90.0 - BioBuzzConstants.Field.CELL_TILT_DEG, 1e-9);
        double normalY = -Math.sin(Math.toRadians(BioBuzzConstants.Field.CELL_TILT_DEG));
        double normalZ = -Math.cos(Math.toRadians(BioBuzzConstants.Field.CELL_TILT_DEG));
        assertEquals(-0.5, normalY, 1e-9);
        assertEquals(-0.866, normalZ, 0.001);
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        assertTrue("the audience cell's opening faces -y, like its tags while it is UP", Math.sin(aud.facingHeading) < 0 && normalY < 0);
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        assertTrue("the rear cell's opening faces +y", Math.sin(rear.facingHeading) > 0);
        // After a tip the audience cell's tags face +y, toward the pivot.
        double normalYAfterATip = -normalY;
        assertEquals(0.5, normalYAfterATip, 1e-9);
        assertTrue(normalYAfterATip > 0 && Math.sin(aud.facingHeading) < 0);
    }

    /**
     * Situation: {@link ConstantsCheck#checkClusterGeometry} gets shipped numbers, then the old aim point and DOWN row (58.31, 35.58 in).
     * Expected: the shipped numbers give no finding; each old number gives one ERROR.
     */
    @Test
    public void theConstantsCheckCatchesAClusterNumberLeftOverFromTheOldReport() {
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        check(ok, BioBuzzConstants.Field.UP_CELL_ORIGIN_Z_IN, BioBuzzConstants.Field.DOWN_CELL_TAG_ROW_Z_IN);
        assertTrue(ok.errors.toString(), ok.errors.isEmpty());
        ConstantsCheck.Report oldAim = new ConstantsCheck.Report();
        check(oldAim, 58.31, BioBuzzConstants.Field.DOWN_CELL_TAG_ROW_Z_IN);
        assertEquals(oldAim.errors.toString(), 1, oldAim.errors.size());
        assertTrue(oldAim.errors.get(0), oldAim.errors.get(0).contains("UP_CELL_ORIGIN"));
        ConstantsCheck.Report oldDown = new ConstantsCheck.Report();
        check(oldDown, BioBuzzConstants.Field.UP_CELL_ORIGIN_Z_IN, 35.58);
        assertEquals(oldDown.errors.toString(), 1, oldDown.errors.size());
        assertTrue(oldDown.errors.get(0), oldDown.errors.get(0).contains("DOWN_CELL_TAG_ROW"));
    }

    private static void check(ConstantsCheck.Report r, double originZ, double downZ) {
        ConstantsCheck.checkClusterGeometry(r, BioBuzzConstants.Field.UP_CELL_TAG_ROW_OUT_IN, BioBuzzConstants.Field.UP_CELL_TAG_ROW_Z_IN,
                BioBuzzConstants.Field.UP_CELL_ORIGIN_OUT_IN, originZ, BioBuzzConstants.Field.DOWN_CELL_TAG_ROW_OUT_IN, downZ,
                BioBuzzConstants.Field.HIVE_PIVOT_Z_IN, BioBuzzConstants.Field.HIVE_TIP_ANGLE_DEG, BioBuzzConstants.Field.CELL_TILT_DEG,
                BioBuzzConstants.Field.TAG_ROW_BEHIND_CELL_FRONT_IN, BioBuzzConstants.Field.CLUSTER_ORIGIN_ABOVE_STICKER_IN);
    }
}
