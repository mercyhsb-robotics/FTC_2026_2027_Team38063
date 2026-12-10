package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link ConstantsCheck#checkStartPlacementMargin}: how far off a hand-placed start may be (in along the wall, degrees of heading).
 * Shipped numbers pass; negative is an error; a huge margin is a warning; exactly 0 is allowed.
 */
public class ConstantsCheckStartPlacementTest {
    private static ConstantsCheck.Report check(double marginIn, double marginDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPlacementMargin(r, marginIn, marginDeg);
        return r;
    }

    /** Situation: the shipped margin (1 in, 3 degrees) and a margin of 0. Expected: nothing to say. */
    @Test
    public void theShippedMarginAndNoMarginAreAccepted() {
        ConstantsCheck.Report shipped = check(AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN,
                AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG);
        assertTrue(shipped.errors.toString() + shipped.warnings, shipped.errors.isEmpty() && shipped.warnings.isEmpty());
        ConstantsCheck.Report none = check(0.0, 0.0);
        assertTrue(none.errors.isEmpty() && none.warnings.isEmpty());
    }

    /** Situation: a negative margin in either number, or not a number. Expected: an ERROR naming the constants. */
    @Test
    public void aNegativeMarginIsAnError() {
        for (double[] m : new double[][] {{-1.0, 3.0}, {1.0, -3.0}, {Double.NaN, 3.0}}) {
            ConstantsCheck.Report r = check(m[0], m[1]);
            assertEquals(r.errors.toString(), 1, r.errors.size());
            String e = r.errors.get(0);
            assertTrue(e, e.contains("START_PLACEMENT_MARGIN_IN") && e.contains("START_PLACEMENT_MARGIN_DEG"));
        }
    }

    /** Situation: a margin of 5 in, and one of 20 degrees. Expected: a warning, not an error. */
    @Test
    public void aHugeMarginIsAWarning() {
        for (double[] m : new double[][] {{5.0, 3.0}, {1.0, 20.0}}) {
            ConstantsCheck.Report r = check(m[0], m[1]);
            assertTrue(r.errors.toString(), r.errors.isEmpty());
            assertEquals(r.warnings.toString(), 1, r.warnings.size());
        }
    }

    private static ConstantsCheck.Report words(double toleranceDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkPlacementWords(r, toleranceDeg);
        return r;
    }

    /** Situation: the shipped placement-words tolerance (1 degree), none (0) and 10 degrees. Expected: accepted. */
    @Test
    public void theShippedToleranceOfThePlacementWordsIsAccepted() {
        assertTrue(words(AutoPlanning.Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG).errors.isEmpty());
        assertTrue(words(0.0).errors.isEmpty());
        assertTrue(words(10.0).errors.isEmpty());
    }

    /**
     * Situation: a negative tolerance, 45 or 60 degrees, or not a number.
     * Expected: an ERROR naming the constant (at 45, a heading 40 degrees off would count as straight).
     */
    @Test
    public void aToleranceThatCallsEveryHeadingStraightIsAnError() {
        for (double bad : new double[] {-1.0, 45.0, 60.0, Double.NaN}) {
            ConstantsCheck.Report r = words(bad);
            assertEquals(bad + ": " + r.errors, 1, r.errors.size());
            assertTrue(r.errors.get(0), r.errors.get(0).contains("PLACEMENT_ALIGNED_TOLERANCE_DEG"));
        }
    }

    private static ConstantsCheck.Report bands(double thicknessIn, double opacity) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkRenderStartBands(r, thicknessIn, opacity);
        return r;
    }

    /** Situation: the shipped look of the start strips. Expected: accepted. */
    @Test
    public void theShippedLookOfTheStartStripsIsAccepted() {
        ConstantsCheck.Report r = bands(AutoPlanning.Diagram.RENDER_START_BAND_THICKNESS_IN, AutoPlanning.Diagram.RENDER_START_BAND_OPACITY);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
    }

    /** Situation: no thickness, a strip as thick as a robot, an invisible tint, a tint above 1. Expected: an ERROR naming the constant. */
    @Test
    public void aStripThatCannotBeSeenOrCoversTheFieldIsAnError() {
        assertEquals(1, bands(0.0, 0.35).errors.size());
        assertEquals(1, bands(18.0, 0.35).errors.size());
        assertEquals(1, bands(2.5, 0.0).errors.size());
        assertEquals(1, bands(2.5, 1.5).errors.size());
        assertTrue(bands(0.0, 0.35).errors.get(0).contains("RENDER_START_BAND_THICKNESS_IN"));
        assertTrue(bands(2.5, 1.5).errors.get(0).contains("RENDER_START_BAND_OPACITY"));
    }
}
