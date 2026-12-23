package org.firstinspires.ftc.teamcode.logic.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Tests {@link HiveSolid}, the exact HIVE solid below the robot's height (two foot bars, four leg stubs, an open lane), against the CAD.
 * A 12.13 in tall robot drives under the HIVE in a lane 40.1 in wide (x 50.61 to 90.74); the model may be narrower than CAD, never wider.
 */
public class HiveSolidTest {
    private static final double EPS = 1e-9;
    /** The CAD report's numbering is the wall-corner frame plus this much in x and y, in. */
    private static final double CAD_FRAME_SHIFT_IN = 1.326;
    private static final double CENTER = FieldGeometry.CENTER_IN;

    /** Open floor in row y as {min x, max x} between the nearest solid on each side; null outside the frame. */
    private static double[] laneAtRow(HiveSolid s, double y) {
        double left = Double.NEGATIVE_INFINITY;
        double right = Double.POSITIVE_INFINITY;
        boolean inside = false;
        for (ConvexPolygon p : s.pieces()) {
            double[] range = p.xRangeAt(y);
            if (range == null) {
                continue;
            }
            inside = true;
            if (p.bounds().maxX <= CENTER) {
                left = Math.max(left, range[1]);
            } else {
                right = Math.min(right, range[0]);
            }
        }
        return inside ? new double[] {left, right} : null;
    }

    private static HiveSolid solid(double height) {
        return HiveSolid.of(CENTER, height);
    }

    /** 6 pieces (2 bars + 4 stubs) and 2 bars. */
    @Test
    public void twoBarsAndFourStubsInsideTheFrameFootprint() {
        HiveSolid s = solid(AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN);
        assertEquals(6, s.pieces().size());
        assertEquals(2, solid(0.3).pieces().size());
        Rect frame = new FieldModel().hiveFrame();
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;
        for (ConvexPolygon p : s.pieces()) {
            Rect b = p.bounds();
            minX = Math.min(minX, b.minX);
            maxX = Math.max(maxX, b.maxX);
            minY = Math.min(minY, b.minY);
            maxY = Math.max(maxY, b.maxY);
        }
        assertEquals(frame.minX, minX, EPS);
        assertEquals(frame.maxX, maxX, EPS);
        assertEquals(frame.minY, minY, EPS);
        assertEquals(frame.maxY, maxY, EPS);
        for (int bar = 0; bar < 2; bar++) {
            Rect b = s.pieces().get(bar).bounds();
            assertEquals("bar width", 1.983, b.maxX - b.minX, 0.001);
            assertEquals("bar length", 38.944, b.maxY - b.minY, 0.001);
        }
        // The left bar's inner face is 22.75 in from the center line (47.924 in from the red wall).
        assertEquals(47.924, s.pieces().get(0).bounds().maxX, 1e-3);
        assertEquals(45.941, s.pieces().get(0).bounds().minX, 1e-3);
        assertTrue("the foot bars are taller than a 0.94 in ground clearance, so a robot cannot drive across them",
                FieldGeometry.HIVE_FOOT_BAR_HEIGHT_IN > 0.94);
        // The pieces are smaller than the footprint box: the lane is not in them.
        double area = 0.0;
        for (ConvexPolygon p : s.pieces()) {
            area += p.area();
        }
        assertTrue("pieces " + area + " in^2 against the box " + (frame.maxX - frame.minX) * (frame.maxY - frame.minY),
                area < 0.2 * (frame.maxX - frame.minX) * (frame.maxY - frame.minY));
    }

    /** X 50.61 to 90.74 at the stubs (40.1 in wide), 47.92 to 93.42 between. */
    @Test
    public void theLaneOfA12InchRobotIsTheCadLane() {
        HiveSolid s = solid(12.13);
        double[] narrow = s.narrowestLane();
        double cadLeft = 51.94 - CAD_FRAME_SHIFT_IN;
        double cadRight = 92.07 - CAD_FRAME_SHIFT_IN;
        assertTrue("left tip " + narrow[0], narrow[0] >= cadLeft - 0.001 && narrow[0] <= cadLeft + 0.04);
        assertTrue("right tip " + narrow[1], narrow[1] <= cadRight + 0.001 && narrow[1] >= cadRight - 0.04);
        assertEquals("symmetric about the field center", 2.0 * CENTER, narrow[0] + narrow[1], EPS);
        assertEquals("about 40.1 in wide", 40.1, narrow[1] - narrow[0], 0.1);
        double[] middle = laneAtRow(s, CENTER);
        assertEquals(49.25 - CAD_FRAME_SHIFT_IN, middle[0], 0.001);
        assertEquals(94.75 - CAD_FRAME_SHIFT_IN, middle[1], 0.001);
        assertEquals("45.5 in wide between the bars", 45.5, middle[1] - middle[0], 0.001);
        // A row outside the frame has no lane.
        assertNull(laneAtRow(s, CENTER + 30.0));
    }

    /** The lane narrows as the legs lean in (CAD: 37.0, 33.7, 30.9 in). */
    @Test
    public void aTallerRobotHasANarrowerLane() {
        double[][] cad = {{18, 53.53, 90.49}, {24, 55.18, 88.84}, {29, 56.54, 87.47}};
        double previousWidth = Double.POSITIVE_INFINITY;
        for (double[] row : cad) {
            double[] lane = solid(row[0]).narrowestLane();
            double left = row[1] - CAD_FRAME_SHIFT_IN;
            double right = row[2] - CAD_FRAME_SHIFT_IN;
            assertTrue(row[0] + " in, left " + lane[0], lane[0] >= left - 0.02 && lane[0] <= left + 0.12);
            assertTrue(row[0] + " in, right " + lane[1], lane[1] <= right + 0.02 && lane[1] >= right - 0.12);
            assertTrue("narrower than before", lane[1] - lane[0] < previousWidth);
            previousWidth = lane[1] - lane[0];
        }
    }

    /** Every corner of the CAD shadow is on the model's solid, within 0.06 in (the report rounds to 0.01 in). */
    @Test
    public void theModelCoversTheCadShadow() {
        double[][] outline = {{47.27, 91.46}, {49.25, 90.37}, {51.83, 85.95}, {51.94, 84.85}, {50.91, 84.85}, {49.26, 87.52},
                {49.26, 56.48}, {50.91, 59.15}, {51.94, 59.15}, {51.83, 58.05}, {49.37, 54.04}, {49.25, 52.63}, {47.26, 52.55}};
        HiveSolid s = solid(12.13);
        for (double[] c : outline) {
            for (int mirror = 0; mirror < 2; mirror++) {
                double x = c[0] - CAD_FRAME_SHIFT_IN;
                double y = c[1] - CAD_FRAME_SHIFT_IN;
                if (mirror == 1) {
                    x = 2.0 * CENTER - x;
                }
                ConvexPolygon dot = ConvexPolygon.of(x - 0.001, y - 0.001, x + 0.001, y - 0.001,
                        x + 0.001, y + 0.001, x - 0.001, y + 0.001);
                double nearest = Double.POSITIVE_INFINITY;
                for (ConvexPolygon p : s.pieces()) {
                    nearest = Math.min(nearest, p.signedGap(dot));
                }
                assertTrue("CAD corner (" + c[0] + ", " + c[1] + ") mirror " + mirror + " is " + nearest + " in off the model",
                        nearest <= 0.06);
            }
        }
    }

    /** The front stub's tip is at y 57.82 and the rear one at y 83.53. */
    @Test
    public void theStubsAreAtTheTwoEndsOfTheFrame() {
        HiveSolid s = solid(12.13);
        double frontTip = Double.NEGATIVE_INFINITY;
        double rearTip = Double.POSITIVE_INFINITY;
        for (int i = 2; i < s.pieces().size(); i++) {
            Rect b = s.pieces().get(i).bounds();
            if (b.maxY < CENTER) {
                frontTip = Math.max(frontTip, b.maxY);
            } else {
                rearTip = Math.min(rearTip, b.minY);
            }
        }
        assertEquals(59.15 - CAD_FRAME_SHIFT_IN, frontTip, 0.04);
        assertEquals(84.85 - CAD_FRAME_SHIFT_IN, rearTip, 0.04);
        assertEquals("symmetric", 2.0 * CENTER, frontTip + rearTip, EPS);
        // Between the stubs the lane is the whole gap between the bars.
        double[] between = laneAtRow(s, CENTER);
        assertEquals(CENTER - 22.75, between[0], EPS);
        assertEquals(CENTER + 22.75, between[1], EPS);
        // At a row through the front stubs it is narrower.
        double[] atStub = laneAtRow(s, frontTip - 0.1);
        assertTrue(atStub[0] > between[0] + 2.0);
    }

    /** The turned pieces are the solid's own pieces (the frame holds both HIVEs). */
    @Test
    public void theSolidIsItsOwnHalfTurnImage() {
        HiveSolid s = solid(13.0);
        for (ConvexPolygon piece : s.pieces()) {
            ConvexPolygon turned = piece.rotated180(CENTER, CENTER);
            boolean found = false;
            for (ConvexPolygon p : s.pieces()) {
                Rect a = p.bounds();
                Rect b = turned.bounds();
                found |= Math.abs(a.minX - b.minX) < 1e-9 && Math.abs(a.maxX - b.maxX) < 1e-9
                        && Math.abs(a.minY - b.minY) < 1e-9 && Math.abs(a.maxY - b.maxY) < 1e-9
                        && Math.abs(p.area() - turned.area()) < 1e-9;
            }
            assertTrue("a piece without a half-turn partner: " + turned, found);
        }
    }

    /** Centered: gap above the 3 in lane margin. */
    @Test
    public void theGapToTheSolidTellsTheLaneFromTheFeet() {
        HiveSolid s = solid(AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN);
        double margin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        for (double y : new double[] {45.0, 55.0, 60.0, CENTER, 85.0, 95.0}) {
            double gap = s.signedGap(Footprint.of(Pose2.ofDegrees(CENTER, y, 90.0)));
            assertTrue("centered at y = " + y + ": gap " + gap, gap > margin);
        }
        // The narrowest row, the front stubs: the robot's red-side edge is 9.0 in left of its center.
        double stubRow = 57.0;
        double centered = s.signedGap(Footprint.of(Pose2.ofDegrees(CENTER, stubRow, 90.0)));
        double pushed = s.signedGap(Footprint.of(Pose2.ofDegrees(CENTER - 8.0, stubRow, 90.0)));
        assertTrue(centered > margin);
        assertTrue("pushed " + pushed, pushed > 0.0 && pushed < margin);
        double onBar = s.signedGap(Footprint.of(Pose2.ofDegrees(CENTER - 22.0, CENTER, 90.0)));
        assertTrue("on the bar: " + onBar, onBar < 0.0);
        assertEquals(6, s.pieces().size());
    }
}
