package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

/**
 * Tests the plain-Java parts of the FL-CP-5 rear tag check and the FL-CP-4 frame counts of "Bench: Pipeline Switch":
 * {@link TagPixels} (tag size in the picture), the rear parts of {@link PoseRecord} (IDs seen, px, XY and FULL sigma, angle),
 * {@link PoseGrid} (range x angle table and the PASS hint) and {@link PipelineSettle}'s gap and missing frames.
 */
public class RearTagCheckTest {
    /** Rounding allowance. */
    private static final double EPS = 1e-9;
    /** PASS hint limit (mm) at the hint slant (m), as REAR_HINT_XY_SIGMA_MM and REAR_HINT_SLANT_M. */
    private static final double HINT_MM = 30.0;
    private static final double HINT_M = 2.0;
    private static final double[] SLANTS = {1.0, 1.6, 2.0, 2.6};
    private static final double[] ANGLES = {0.0, 30.0, 60.0};

    // ------------------------------------------------------------------------------------------------ TagPixels

    /** Situation: a tag 40 px wide and 20 px tall (foreshortened sideways). Expected: long 40, short 20; 3 corners = null. */
    @Test
    public void tagSidesFromTheFourCorners() {
        double[] s = TagPixels.fromCorners(new double[]{100, 140, 140, 100}, new double[]{50, 50, 70, 70});
        assertEquals(40.0, s[0], EPS);
        assertEquals(20.0, s[1], EPS);
        assertNull(TagPixels.fromCorners(new double[]{1, 2, 3}, new double[]{1, 2, 3}));
        assertNull(TagPixels.fromCorners(null, null));
    }

    /** Situation: ta 1 % of a 640 x 480 picture. Expected: sqrt(3072) px; no area = NaN. */
    @Test
    public void tagSideFromTheArea() {
        assertEquals(Math.sqrt(3072.0), TagPixels.fromArea(1.0, 640, 480), 1e-9);
        assertTrue(Double.isNaN(TagPixels.fromArea(0.0, 640, 480)));
        assertTrue(Double.isNaN(TagPixels.fromArea(Double.NaN, 640, 480)));
        assertTrue(Double.isNaN(TagPixels.fromArea(1.0, 0, 480)));
    }

    // ------------------------------------------------------------------------------------------------ PoseRecord (rear)

    /**
     * Situation: 2 frames of tag 31 at 2.0 m x 30 deg, camera at x 1.000/1.006 m, z 1.732/1.724 m in the tag's frame (y fixed),
     * tag 32 seen too, no field map. Expected: ids "31,32", XY sigma from the tag frame, FULL = XY (y did not move), angle near 30.
     */
    @Test
    public void rearRecordGivesTheSpreadInTheTagFrameWithoutAFieldMap() {
        PoseRecord r = new PoseRecord(2.0, 30.0);
        assertEquals("none", r.idsSeen());
        assertEquals("none", r.xySource());
        assertTrue(Double.isNaN(r.xySigmaMm()));
        r.sawTag(32);
        r.sawTag(31);
        r.sawTag(31);
        assertTrue(r.add(31, 2.0, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN));
        r.addTagSpace(1.000, -0.3, 1.732);
        r.addPixels(27, 22, true);
        assertTrue(Double.isNaN(r.xySigmaMm()));   // one frame: no spread yet
        assertTrue(r.add(31, 2.004, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN));
        r.addTagSpace(1.006, -0.3, 1.724);
        r.addPixels(25, 20, false);
        assertEquals("31,32", r.idsSeen());
        double sx = Math.sqrt(0.000018);   // sd of 1.000, 1.006 (m)
        double sz = Math.sqrt(0.000032);   // sd of 1.732, 1.724 (m)
        assertEquals(Math.hypot(sx, sz) * 1000.0, r.tagXySigmaMm(), 1e-6);
        assertEquals(r.tagXySigmaMm(), r.tagFullSigmaMm(), 1e-6);
        assertEquals(r.tagXySigmaMm(), r.xySigmaMm(), EPS);
        assertEquals("tag", r.xySource());
        assertTrue(Double.isNaN(r.fieldXySigmaMm(true)));
        assertEquals(26.0, r.pxLong(), EPS);
        assertEquals(21.0, r.pxShort(), EPS);
        assertEquals("corners+ta", r.pxSource());
        assertEquals(30.0, r.angleMeasuredDeg(), 0.2);
        assertEquals(30.0, r.angleDeg, EPS);
        assertTrue(r.describeMark().startsWith("mark 2.0 m x 30 deg: 2 frames tag 31, ids 31,32 | px 26.0/21.0 (corners+ta) | slant 2.002 m err +2 mm"));
        assertTrue(r.describeMark().contains("(tag)"));
        assertTrue(r.describeMark().endsWith("| MT1 none | MT2 none"));
    }

    /** Situation: MegaTag2 robot poses 4 mm apart in x and 6 mm in y. Expected: XY sigma from MT2 (heading held), not the tag frame. */
    @Test
    public void rearRecordPrefersMegaTag2WhenAFieldMapGivesIt() {
        PoseRecord r = new PoseRecord(2.0, 0.0);
        r.add(40, 2.0, 1.0, 1.0, 90.0, 1.000, 2.000);
        r.addTagSpace(0, 0, 2.0);
        r.add(40, 2.0, 1.0, 1.0, 90.0, 1.004, 2.006);
        r.addTagSpace(0, 0, 2.1);
        double sdX = 0.004 / Math.sqrt(2.0);
        double sdY = 0.006 / Math.sqrt(2.0);
        assertEquals(Math.hypot(sdX, sdY) * 1000.0, r.xySigmaMm(), 1e-6);
        assertEquals("MT2", r.xySource());
        assertEquals(0.0, r.fieldXySigmaMm(false), EPS);
        assertEquals(0.0, r.angleMeasuredDeg(), EPS);
        assertEquals("none", r.pxSource());
        assertTrue(r.describeMark(), r.describeMark().contains("| MT2 x 1.002 y 2.003 m XY sigma"));
    }

    /** Situation: a mark recorded with no frames. Expected: "no frames", no px, no sigma. */
    @Test
    public void anEmptyMarkSaysNoFrames() {
        PoseRecord r = new PoseRecord(2.6, 60.0);
        assertEquals("mark 2.6 m x 60 deg: 0 frames tag -1, ids none | no frames", r.describeMark());
        assertTrue(Double.isNaN(r.pxLong()));
    }

    // ------------------------------------------------------------------------------------------------ PoseGrid

    /** A record with 2 frames whose tag-frame XY spread is {@code dxMm} (x only). */
    private static PoseRecord mark(double slant, double angle, double dxMm) {
        PoseRecord r = new PoseRecord(slant, angle);
        r.sawTag(31);
        r.add(31, slant, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        r.addTagSpace(0, 0, slant);
        r.addPixels(30, 25, true);
        r.add(31, slant, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        r.addTagSpace(dxMm / 1000.0, 0, slant);
        r.addPixels(30, 25, true);
        return r;
    }

    /** Situation: an empty 4 x 3 grid. Expected: 12 marks, none recorded, all "-", and a hint that waits. */
    @Test
    public void anEmptyGridWaits() {
        PoseGrid g = new PoseGrid(SLANTS, ANGLES);
        assertEquals(4, g.rows());
        assertEquals(3, g.columns());
        assertEquals(12, g.size());
        assertEquals(0, g.recorded());
        List<String> t = g.table();
        assertEquals(5, t.size());
        assertEquals("1.6 m | - | - | -", t.get(2));
        assertEquals("hint: no 2.0 m mark with an XY sigma yet", g.hint(HINT_M, HINT_MM));
        assertEquals("hint: 1.2 m is not on the grid", g.hint(1.2, HINT_MM));
    }

    /**
     * Situation: 2.0 m marks at 0 and 30 deg with XY spreads 10 and 20 mm (sd = dx / sqrt 2), then 60 deg at 60 mm.
     * Expected: PASS hint naming the worst (30 deg), then FAIL at 60 deg; off-grid marks refused; a re-record replaces.
     */
    @Test
    public void theHintLooksAtEveryAngleOfTheHintSlant() {
        PoseGrid g = new PoseGrid(SLANTS, ANGLES);
        assertTrue(g.put(mark(2.0, 0.0, 10.0 * Math.sqrt(2.0))));
        assertTrue(g.put(mark(2.0, 30.0, 20.0 * Math.sqrt(2.0))));
        assertFalse(g.put(mark(1.5, 0.0, 1.0)));
        assertFalse(g.put(mark(2.0, 45.0, 1.0)));
        assertEquals(2, g.recorded());
        assertEquals("PASS hint: XY sigma <= 30 mm at 2.0 m (worst 20 mm at 30 deg, 2 of 3 angles)", g.hint(HINT_M, HINT_MM));
        assertEquals("2.0 m | 10 mm tag, 30/25 px, +0 mm, ids 31 | 20 mm tag, 30/25 px, +0 mm, ids 31 | -", g.table().get(3));
        g.put(mark(2.0, 60.0, 60.0 * Math.sqrt(2.0)));
        assertEquals("FAIL hint: XY sigma > 30 mm at 2.0 m (worst 60 mm at 60 deg, 3 of 3 angles)", g.hint(HINT_M, HINT_MM));
        g.put(mark(2.0, 60.0, 5.0 * Math.sqrt(2.0)));   // recorded again: the latest wins
        assertEquals(3, g.recorded());
        assertTrue(g.hint(HINT_M, HINT_MM).startsWith("PASS hint"));
        g.put(new PoseRecord(1.0, 0.0));
        assertEquals("1.0 m | no tag | - | -", g.table().get(1));
        assertEquals(3, g.recorded());   // a mark without frames is not counted
    }

    /** Situation: the straight-on 1/2/3 m check as a grid with one 0 deg column. Expected: one column, header names 0 deg. */
    @Test
    public void theStraightOnCheckIsAOneColumnGrid() {
        PoseGrid g = new PoseGrid(new double[]{1.0, 2.0, 3.0}, new double[]{0.0});
        assertTrue(g.put(new PoseRecord(2.0)));
        assertEquals(1, g.columns());
        assertEquals("slant | 0 deg: XY sigma, px long/short, slant err, ids", g.table().get(0));
    }

    // ------------------------------------------------------------------------------------------------ PipelineSettle gap (FL-CP-4)

    /**
     * Situation: the frame before the request came 10 ms before it, one old-pipeline frame at 23 ms, then the new pipeline at
     * 123 ms with a 33 ms frame period. Expected: gap 100 ms = 2 frames that never came; 1 old-pipeline frame.
     */
    @Test
    public void theGapBeforeTheSettlingFrameGivesTheMissingFrames() {
        PipelineSettle w = new PipelineSettle(1, 5.0, -10.0);
        assertTrue(Double.isNaN(w.gapMs()));
        assertFalse(w.sample(23, 6.0, 0));
        assertTrue(w.sample(123, 7.0, 1));
        assertEquals(100.0, w.gapMs(), EPS);
        assertEquals(1, w.oldPipelineFrames());
        assertEquals(2.0, PipelineSettle.missingFrames(w.gapMs(), 33.3), EPS);
        assertEquals(0.0, PipelineSettle.missingFrames(30.0, 33.3), EPS);   // a normal gap
        assertEquals(0.0, PipelineSettle.missingFrames(5.0, 33.3), EPS);    // never below 0
        assertTrue(Double.isNaN(PipelineSettle.missingFrames(Double.NaN, 33.3)));
        assertTrue(Double.isNaN(PipelineSettle.missingFrames(100.0, Double.NaN)));
        assertTrue(Double.isNaN(PipelineSettle.missingFrames(100.0, 0.0)));
    }

    /** Situation: no baseline time and the first new frame already settles. Expected: the gap is unknown (NaN). */
    @Test
    public void anUnknownBaselineGivesAnUnknownGap() {
        PipelineSettle w = new PipelineSettle(1, 5.0);
        assertTrue(w.sample(40, 6.0, 1));
        assertTrue(Double.isNaN(w.gapMs()));
    }
}
