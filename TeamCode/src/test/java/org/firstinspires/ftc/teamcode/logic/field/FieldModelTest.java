package org.firstinspires.ftc.teamcode.logic.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;


/**
 * Tests {@link FieldModel} and {@link Rect}. Inches, origin at the audience/red wall corner, +x toward blue, +y away from the audience.
 * Tags: 30-33 red rear, 34-37 red audience, 38-41 blue audience, 42-45 blue rear. Aim point = center of an UP cell's opening.
 */
public class FieldModelTest {
    /** Allowed rounding error when comparing decimal numbers (in or degrees): one millionth. */
    private static final double EPS = 1e-6;
    /** The field model with the real field numbers. */
    private final FieldModel field = new FieldModel();

    /**
     * Situation: the model's two RED cells.
     * Expected: aim points on the red HIVE axis x = 57.924 in; audience y = 54.156, rear y = 87.192, both 58.254 in high; tags 34 and 30.
     */
    @Test
    public void redCellsSitOnTheRedHiveAxisAtTheSdkClusterOrigin() {
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        assertEquals(57.924, aud.originX, EPS);
        assertEquals(54.156, aud.originY, EPS);
        assertEquals(58.254, aud.originZ, EPS);
        assertEquals(57.924, rear.originX, EPS);
        assertEquals(87.192, rear.originY, EPS);
        assertEquals(34, aud.baseTagId);
        assertEquals(30, rear.baseTagId);
    }

    /**
     * Situation: the model's two BLUE cells.
     * Expected: each is the half turn (about the field center, NOT a mirror) of the RED cell on the OPPOSITE side: x = 83.424, same height.
     */
    @Test
    public void blueCellsAreTheHalfTurnImagesOfTheRedCellsOnTheOppositeSide() {
        CellSpec bAud = field.cell(Alliance.BLUE, Side.AUDIENCE);
        CellSpec bRear = field.cell(Alliance.BLUE, Side.REAR);
        assertEquals(83.424, bAud.originX, EPS);
        assertEquals(54.156, bAud.originY, EPS);
        assertEquals(83.424, bRear.originX, EPS);
        assertEquals(87.192, bRear.originY, EPS);
        assertEquals(38, bAud.baseTagId);
        assertEquals(42, bRear.baseTagId);
        assertEquals(58.254, bAud.originZ, EPS);
    }

    /**
     * Situation: all four cells.
     * Expected: audience opening faces -90 deg (toward the audience wall, -y), below the center; rear faces +90 deg, above it.
     */
    @Test
    public void everyOpeningFacesAwayFromTheHiveOnItsOwnSide() {
        for (Alliance a : Alliance.values()) {
            CellSpec aud = field.cell(a, Side.AUDIENCE);
            CellSpec rear = field.cell(a, Side.REAR);
            assertEquals(-90.0, Math.toDegrees(aud.facingHeading), EPS);
            assertEquals(90.0, Math.toDegrees(rear.facingHeading), EPS);
            assertTrue(aud.originY < field.center());
            assertTrue(rear.originY > field.center());
        }
    }

    /**
     * Situation: the field x of all four tags of all four cells.
     * Expected: they match (axes 57.924 and 83.424 plus offsets -6.5, -2.75, 2.75, 6.5 in); IDs run toward +x (audience) or -x (rear).
     */
    @Test
    public void tagFieldPositionsMatchTheVerifiedClusterTable() {
        // Field x of tags 0 to 3 of each cell: the axis plus the offsets; the rear cells run the other way.
        double[] redAud = {51.424, 55.174, 60.674, 64.424};
        double[] redRear = {64.424, 60.674, 55.174, 51.424};
        double[] blueAud = {76.924, 80.674, 86.174, 89.924};
        double[] blueRear = {89.924, 86.174, 80.674, 76.924};
        for (int i = 0; i < 4; i++) {
            assertEquals(redAud[i], field.cell(Alliance.RED, Side.AUDIENCE).tagFieldX(i), EPS);
            assertEquals(redRear[i], field.cell(Alliance.RED, Side.REAR).tagFieldX(i), EPS);
            assertEquals(blueAud[i], field.cell(Alliance.BLUE, Side.AUDIENCE).tagFieldX(i), EPS);
            assertEquals(blueRear[i], field.cell(Alliance.BLUE, Side.REAR).tagFieldX(i), EPS);
        }
    }

    /**
     * Situation: tag IDs at the edges of each block of four (30, 33, 34, 41, 45) and just outside the range (29, 46).
     * Expected: cellForTag returns the same cell, or null for a non-HIVE ID; tagIndex(36) is 2; tagIndex(30) is -1 (another cell).
     */
    @Test
    public void tagIdsMapToTheRightCell() {
        assertSame(field.cell(Alliance.RED, Side.REAR), field.cellForTag(30));
        assertSame(field.cell(Alliance.RED, Side.REAR), field.cellForTag(33));
        assertSame(field.cell(Alliance.RED, Side.AUDIENCE), field.cellForTag(34));
        assertSame(field.cell(Alliance.BLUE, Side.AUDIENCE), field.cellForTag(41));
        assertSame(field.cell(Alliance.BLUE, Side.REAR), field.cellForTag(45));
        assertNull(field.cellForTag(29));
        assertNull(field.cellForTag(46));
        assertEquals(2, field.cell(Alliance.RED, Side.AUDIENCE).tagIndex(36));
        assertEquals(-1, field.cell(Alliance.RED, Side.AUDIENCE).tagIndex(30));
    }

    /** Situation: the HIVE state at match start. Expected: the RED audience cell and the BLUE rear cell are UP (manual Fig 10-2). */
    @Test
    public void initialHiveStateMatchesTheSetupFigure() {
        assertEquals(Side.AUDIENCE, field.initialUpSide(Alliance.RED));
        assertEquals(Side.REAR, field.initialUpSide(Alliance.BLUE));
    }

    /**
     * Situation: the HIVE frame (feet and base rails) as a rectangle.
     * Expected: 49.466 in wide (x) and 38.944 in deep (y), centered on the field center: x 45.941 to 95.407, y 51.202 to 90.146.
     */
    @Test
    public void hiveFrameFootprintIsCenteredOnTheField() {
        Rect f = field.hiveFrame();
        assertEquals(45.941, f.minX, EPS);
        assertEquals(95.407, f.maxX, EPS);
        assertEquals(51.202, f.minY, EPS);
        assertEquals(90.146, f.maxY, EPS);
        assertTrue(f.contains(FieldGeometry.CENTER_IN, FieldGeometry.CENTER_IN));
    }

    /**
     * Situation: the four FLOWER keep-out boxes.
     * Expected: each is the plate: FLOWER_PLATE_ALONG_WALL_IN long along its wall and FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN deep.
     */
    @Test
    public void flowerKeepOutsHugTheirWallsWithTheLongSideAlongTheWall() {
        assertEquals(4, field.flowerKeepOuts().size());
        double along = FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN;
        double depth = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
        Rect left = field.flowerKeepOuts().get(0); // on the red wall
        assertEquals(along, left.maxY - left.minY, EPS);
        assertEquals(depth, left.maxX - left.minX, EPS);
        Rect rear = field.flowerKeepOuts().get(1); // on the rear wall
        assertEquals(along, rear.maxX - rear.minX, EPS);
        assertEquals(depth, rear.maxY - rear.minY, EPS);
    }

    /**
     * Situation: a RED pose (35, 9.2) facing -90 degrees converted to BLUE (blue = 141.348 - x, 141.348 - y, heading + 180 degrees).
     * Expected: (106.348, 132.148) facing +90 degrees; converting back gives the original; RED to RED returns the same object.
     */
    @Test
    public void allianceFlipIsAHalfTurnAboutTheFieldCenter() {
        Pose2 red = Pose2.ofDegrees(35.0, 9.2, -90);
        Pose2 blue = Alliance.BLUE.fromRed(red, field.size());
        assertEquals(106.348, blue.x, EPS);
        assertEquals(132.148, blue.y, EPS);
        assertEquals(90.0, blue.headingDegrees(), EPS);
        Pose2 back = Alliance.BLUE.toRed(blue, field.size());
        assertEquals(red.x, back.x, EPS);
        assertEquals(red.y, back.y, EPS);
        // 1e-9 degrees: rounding only.
        assertEquals(red.headingDegrees(), back.headingDegrees(), 1e-9);
        assertSame(red, Alliance.RED.fromRed(red, field.size()));
    }

    /**
     * Situation: four sample poses flipped by Alliance.fromRed and by Pedro's PoseFactory.mirrorAroundPoint(center, center).
     * Expected: x, y and heading agree within EPS (headings compared with Angles.distance: +180 and -180 are the same direction).
     */
    @Test
    public void allianceFlipAgreesWithPedroMirrorAroundPoint() {
        PoseFactory half = PoseFactory.degrees().mirrorAroundPoint(FieldGeometry.CENTER_IN, FieldGeometry.CENTER_IN);
        double[][] samples = {{35.0, 9.2, -90}, {58.0, 9.2, -90}, {12.0, 90.0, 0}, {100.0, 20.0, 135}};
        for (double[] s : samples) {
            Pose pedro = half.of(s[0], s[1], s[2]);
            Pose2 mine = Alliance.BLUE.fromRed(Pose2.ofDegrees(s[0], s[1], s[2]), FieldGeometry.SIZE_IN);
            assertEquals(pedro.x(), mine.x, EPS);
            assertEquals(pedro.y(), mine.y, EPS);
            double diff = Angles.distance(pedro.heading(), mine.heading);
            assertTrue("heading differs by " + diff, diff < 1e-6);
        }
    }

    /**
     * Situation: a 10 x 10 in box (x 10 to 20, y 10 to 20) and several straight segments.
     * Expected: through, inside or ending-inside segments cross; grazing (edge, corner) or missing do not; inflate(1) holds (9.5, 9.5).
     */
    @Test
    public void rectSegmentTestIgnoresGrazingAndFindsRealCrossings() {
        Rect r = new Rect(10, 20, 10, 20);
        assertTrue(r.segmentCrossesInterior(0, 15, 30, 15));
        assertTrue(r.segmentCrossesInterior(15, 0, 15, 30));
        assertFalse(r.segmentCrossesInterior(0, 10, 30, 10));    // runs along the bottom edge
        assertFalse(r.segmentCrossesInterior(0, 0, 10, 10));     // touches a corner
        assertFalse(r.segmentCrossesInterior(0, 25, 30, 25));    // misses
        assertTrue(r.segmentCrossesInterior(12, 12, 18, 18));    // fully inside
        assertTrue(r.segmentCrossesInterior(5, 5, 15, 15));      // ends inside
        assertNotNull(r.inflate(1));
        assertTrue(r.inflate(1).contains(9.5, 9.5));
    }
}
