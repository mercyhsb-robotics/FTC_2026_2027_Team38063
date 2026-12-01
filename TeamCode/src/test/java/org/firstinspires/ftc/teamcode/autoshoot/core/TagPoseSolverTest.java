package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests {@link TagPoseSolver}: one camera image's HIVE tags turned into the robot's pose on the field.
 * A virtual camera reports each tag's position in the robot frame as seen from a TRUE pose; the solver must find that pose again.
 */
public class TagPoseSolverTest {
    /** The real field map and camera mount. */
    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();

    /** The solver's settings, reloaded from BioBuzzConstants before every test. */
    private TagPoseSolver.Config cfg;

    /** Robot poses spread over the field (x, y in inches, heading in degrees), both sides of the HIVE, headings near the 180 wrap. */
    private static final Pose2[] TRUTHS = {
            Pose2.ofDegrees(55.0, 14.0, -97.0),      // audience side, back toward the HIVE
            Pose2.ofDegrees(100.0, 30.0, 170.0),
            Pose2.ofDegrees(30.0, 110.0, 45.0),      // rear side
            Pose2.ofDegrees(120.0, 125.0, -179.5),   // heading just past -180 / +180
            Pose2.ofDegrees(15.0, 70.0, 90.0),       // beside the HIVE
    };

    /** Rounding only (in and rad): a noise-free image must give the pose back exactly. */
    private static final double EXACT = 1e-6;

    @Before
    public void setUp() {
        cfg = TagPoseSolver.Config.fromConstants();
    }

    // ---- helpers ----

    private TagPoseSolver solver() {
        return new TagPoseSolver(field, cfg);
    }

    /** Where tag {@code index} (0-3) of a cell is on the field: {x, y, height} in inches, UP or DOWN row. */
    private static double[] tagSpot(CellSpec cell, boolean down, int index) {
        return new double[]{cell.tagFieldX(index), down ? cell.downTagRowY : cell.tagRowY, down ? cell.downTagRowZ : cell.tagRowZ};
    }

    /** A tag at field point (x, y, z) as a perfect camera on a robot at {@code truth} reports it. */
    private TagObservation seen(int id, Pose2 truth, double x, double y, double z) {
        double f = truth.forwardOf(x, y);
        double l = truth.leftOf(x, y);
        return reported(id, f, l, z);
    }

    /** A tag report with a robot-frame position (in); tx, ty and azimuth come from the camera model. */
    private TagObservation reported(int id, double f, double l, double z) {
        double[] tt = camera.txTyOf(f, l, z);
        return TagObservation.withPosition(id, tt[0], tt[1], 0.5, camera.azimuthOf(tt[0], tt[1]), f, l, z);
    }

    /** What a perfect camera reports for the chosen tags (indexes 0-3) of a cell seen from {@code truth}. */
    private List<TagObservation> observe(Pose2 truth, CellSpec cell, boolean down, int... indexes) {
        List<TagObservation> out = new ArrayList<TagObservation>();
        for (int i : indexes) {
            double[] p = tagSpot(cell, down, i);
            out.add(seen(cell.baseTagId + i, truth, p[0], p[1], p[2]));
        }
        return out;
    }

    /** Like {@link #observe} with random noise: {@code sigmaIn} on forward and left, {@code sigmaZIn} on height (inches, 1 sigma). */
    private List<TagObservation> observeNoisy(Pose2 truth, CellSpec cell, boolean down, Random rng, double sigmaIn,
                                              double sigmaZIn, int... indexes) {
        List<TagObservation> out = new ArrayList<TagObservation>();
        for (TagObservation t : observe(truth, cell, down, indexes)) {
            out.add(reported(t.id, t.forwardIn + rng.nextGaussian() * sigmaIn, t.leftIn + rng.nextGaussian() * sigmaIn,
                    t.heightIn + rng.nextGaussian() * sigmaZIn));
        }
        return out;
    }

    /** Joins observation lists into one camera image. */
    @SafeVarargs
    private static List<TagObservation> image(List<TagObservation>... parts) {
        List<TagObservation> out = new ArrayList<TagObservation>();
        for (List<TagObservation> p : parts) {
            out.addAll(p);
        }
        return out;
    }

    /** The tag indexes (0-3) whose bit is set in {@code mask}. */
    private static int[] indexesOf(int mask) {
        int[] out = new int[Integer.bitCount(mask)];
        int k = 0;
        for (int i = 0; i < 4; i++) {
            if ((mask & (1 << i)) != 0) {
                out[k++] = i;
            }
        }
        return out;
    }

    /** The four cells: red audience, red rear, blue audience, blue rear. */
    private List<CellSpec> allCells() {
        List<CellSpec> cells = new ArrayList<CellSpec>();
        for (Alliance a : Alliance.values()) {
            for (Side s : Side.values()) {
                cells.add(field.cell(a, s));
            }
        }
        return cells;
    }

    /** Horizontal distance (in) from the robot center to the nearest of these tags. */
    private static double nearest(List<TagObservation> tags) {
        double best = Double.POSITIVE_INFINITY;
        for (TagObservation t : tags) {
            best = Math.min(best, Math.hypot(t.forwardIn, t.leftIn));
        }
        return best;
    }

    /** The only fix of a solve; fails if there is not exactly one. */
    private static TagPoseSolver.Fix only(List<TagPoseSolver.Fix> fixes) {
        assertEquals("fixes: " + fixes, 1, fixes.size());
        return fixes.get(0);
    }

    /** True if the tags of this cell row face a robot at {@code truth}: its camera is on the open side of the tag row. */
    private boolean facesRobot(CellSpec cell, boolean down, Pose2 truth) {
        double rowY = down ? cell.downTagRowY : cell.tagRowY;
        double camY = truth.fieldY(cfg.cameraForwardIn, cfg.cameraLeftIn);
        return (camY - rowY) * cell.side.ySign() > 0.0;
    }

    /** Position error (in) of a fix against the truth. */
    private static double positionError(Pose2 got, Pose2 truth) {
        return got.distanceTo(truth);
    }

    /** Heading error (deg) of a fix against the truth, the short way round. */
    private static double headingErrorDeg(Pose2 got, Pose2 truth) {
        return Math.toDegrees(Angles.distance(got.heading, truth.heading));
    }

    // ---- exact recovery ----

    /**
     * Situation: every cell of both alliances, UP and DOWN rows, every set of 2, 3 or 4 tags, seen from five poses; no noise.
     * Expected: one fix for that cell with the right row, tag count and range; pose found exactly (heading measured); fit error 0.
     */
    @Test
    public void everyCellRowAndTagSetGivesTheTruePoseExactly() {
        int checked = 0;
        for (Pose2 truth : TRUTHS) {
            for (CellSpec cell : allCells()) {
                for (boolean down : new boolean[]{false, true}) {
                    for (int mask = 1; mask < 16; mask++) {
                        if (Integer.bitCount(mask) < 2) {
                            continue;
                        }
                        List<TagObservation> tags = observe(truth, cell, down, indexesOf(mask));
                        // NaN hint: the heading must come from the tags themselves.
                        TagPoseSolver.Fix fix = only(solver().solve(tags, Double.NaN));
                        String what = cell + (down ? " DOWN" : " UP") + " tags " + Arrays.toString(indexesOf(mask)) + " from " + truth;
                        assertSame(what, cell, fix.cell);
                        assertEquals(what, down, fix.down);
                        assertEquals(what, tags.size(), fix.tagCount);
                        assertTrue(what, fix.hasHeading);
                        assertEquals(what, truth.x, fix.robot.x, EXACT);
                        assertEquals(what, truth.y, fix.robot.y, EXACT);
                        assertEquals(what, 0.0, Angles.distance(fix.robot.heading, truth.heading), EXACT);
                        assertEquals(what, 0.0, fix.residualIn, EXACT);
                        assertEquals(what, nearest(tags), fix.rangeIn, EXACT);
                        checked++;
                    }
                }
            }
        }
        // 5 poses x 4 cells x 2 rows x 11 tag sets
        assertEquals(440, checked);
    }

    /**
     * Situation: from the audience side the robot sees 4 tags of the RED audience cell and 2 of the BLUE audience cell at once.
     * Expected: two fixes (one per cell, alliance does not matter), both exact; best() picks the one with more tags.
     */
    @Test
    public void tagsOfBothAlliancesGiveOneFixPerCell() {
        Pose2 truth = Pose2.ofDegrees(70.0, 20.0, -90.0);
        CellSpec red = field.cell(Alliance.RED, Side.AUDIENCE);
        CellSpec blue = field.cell(Alliance.BLUE, Side.AUDIENCE);
        List<TagPoseSolver.Fix> fixes = solver().solve(
                image(observe(truth, blue, false, 0, 1), observe(truth, red, false, 0, 1, 2, 3)), Double.NaN);
        assertEquals(fixes.toString(), 2, fixes.size());
        for (TagPoseSolver.Fix f : fixes) {
            assertEquals(f.toString(), 0.0, positionError(f.robot, truth), EXACT);
            assertEquals(f.toString(), 0.0, headingErrorDeg(f.robot, truth), EXACT);
        }
        assertSame(red, TagPoseSolver.best(fixes).cell);
    }

    /**
     * Situation: a fix's atHeading() asked for the true heading and for a heading 10 degrees off.
     * Expected: true heading = true pose; 10 deg off = the robot swung around the tags' middle (distance kept, heading as asked).
     */
    @Test
    public void atHeadingPlacesTheRobotAroundTheTagsForAnyHeading() {
        Pose2 truth = TRUTHS[0];
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        TagPoseSolver.Fix fix = only(solver().solve(observe(truth, cell, false, 0, 1, 2, 3), Double.NaN));
        Pose2 same = fix.atHeading(truth.heading);
        assertEquals(0.0, positionError(same, truth), EXACT);

        double off = truth.heading + Math.toRadians(10.0);
        Pose2 swung = fix.atHeading(off);
        assertEquals(0.0, Angles.distance(swung.heading, off), EXACT);
        // The tags' middle on the map (all on the UP row) stays the same distance from the robot.
        double midX = (cell.tagFieldX(0) + cell.tagFieldX(1) + cell.tagFieldX(2) + cell.tagFieldX(3)) / 4.0;
        assertEquals(truth.distanceTo(midX, cell.tagRowY), swung.distanceTo(midX, cell.tagRowY), EXACT);
        assertTrue("a wrong heading must move the position", positionError(swung, truth) > 1.0);
    }

    // ---- noise ----

    /** Error numbers of many noisy images: degrees and inches, worst and RMS (root mean square = typical size). */
    private static final class NoiseStats {
        double worstHeadingDeg;
        double rmsHeadingDeg;
        double worstPosIn;
        double rmsPosIn;
        /** Position error if the TRUE heading were known (Fix.atHeading). */
        double worstPosAtTrueHeadingIn;
        double rmsPosAtTrueHeadingIn;

        @Override
        public String toString() {
            return String.format("heading worst %.2f RMS %.2f deg; position worst %.3f RMS %.3f in; at true heading worst %.3f RMS %.3f in",
                    worstHeadingDeg, rmsHeadingDeg, worstPosIn, rmsPosIn, worstPosAtTrueHeadingIn, rmsPosAtTrueHeadingIn);
        }
    }

    /**
     * 400 images of all 4 tags: every cell, UP and DOWN, 50 robot poses each 25-45 in out from the tag row (within 40 deg of
     * straight out), back toward the cell within 20 deg. Noise {@code sigmaIn} on forward and left, 0.5 in on height.
     */
    private NoiseStats runNoisy(double sigmaIn, long seed) {
        Random rng = new Random(seed);
        NoiseStats st = new NoiseStats();
        double sumSqHeading = 0.0;
        double sumSqPos = 0.0;
        double sumSqPosTrue = 0.0;
        int n = 0;
        for (CellSpec cell : allCells()) {
            for (boolean down : new boolean[]{false, true}) {
                for (int k = 0; k < 50; k++) {
                    double rowY = down ? cell.downTagRowY : cell.tagRowY;
                    double range = 25.0 + 20.0 * rng.nextDouble();
                    double out = cell.facingHeading + Math.toRadians(-40.0 + 80.0 * rng.nextDouble());
                    // Facing away from the cell: the camera looks out the back.
                    Pose2 truth = new Pose2(cell.axisX + range * Math.cos(out), rowY + range * Math.sin(out),
                            out + Math.toRadians(-20.0 + 40.0 * rng.nextDouble()));

                    List<TagObservation> tags = observeNoisy(truth, cell, down, rng, sigmaIn, 0.5, 0, 1, 2, 3);
                    TagPoseSolver.Fix fix = only(solver().solve(tags, Double.NaN));
                    assertEquals(down, fix.down);
                    assertTrue(fix.hasHeading);
                    double h = headingErrorDeg(fix.robot, truth);
                    double e = positionError(fix.robot, truth);
                    double eTrue = positionError(fix.atHeading(truth.heading), truth);
                    st.worstHeadingDeg = Math.max(st.worstHeadingDeg, h);
                    st.worstPosIn = Math.max(st.worstPosIn, e);
                    st.worstPosAtTrueHeadingIn = Math.max(st.worstPosAtTrueHeadingIn, eTrue);
                    sumSqHeading += h * h;
                    sumSqPos += e * e;
                    sumSqPosTrue += eTrue * eTrue;
                    n++;
                }
            }
        }
        st.rmsHeadingDeg = Math.sqrt(sumSqHeading / n);
        st.rmsPosIn = Math.sqrt(sumSqPos / n);
        st.rmsPosAtTrueHeadingIn = Math.sqrt(sumSqPosTrue / n);
        return st;
    }

    /**
     * Situation: 400 noisy images (see runNoisy) with small noise: 0.03 in on each tag's forward and left.
     * Expected: every fix within 1 deg and 0.75 in; typical (RMS) position error under 0.3 in.
     */
    @Test
    public void smallNoiseGivesASmallError() {
        NoiseStats st = runNoisy(0.03, 38063);
        assertTrue(st.toString(), st.worstHeadingDeg < 1.0);
        assertTrue(st.toString(), st.rmsPosIn < 0.3);
        assertTrue(st.toString(), st.worstPosIn < 0.75);
    }

    /**
     * Situation: 400 noisy images with a Limelight-like 0.25 in of noise on each tag's forward and left.
     * Expected: typical heading error under 2 deg and position under 1.5 in. With the TRUE heading (atHeading) the typical position
     * error is under 0.3 in: most of the position error is the heading error times the range, so a smoothed heading helps a lot.
     */
    @Test
    public void realisticNoiseErrorIsMostlyTheHeadingTimesTheRange() {
        NoiseStats st = runNoisy(0.25, 9143);
        assertTrue(st.toString(), st.rmsHeadingDeg < 2.0);
        assertTrue(st.toString(), st.rmsPosIn < 1.5);
        assertTrue(st.toString(), st.rmsPosAtTrueHeadingIn < 0.3);
        assertTrue(st.toString(), st.rmsPosAtTrueHeadingIn < st.rmsPosIn / 2.0);
    }

    // ---- one tag ----

    /**
     * Situation: each single tag of every cell that faces the robot (a camera sees a tag only from the front), UP and DOWN, with the true
     * heading as the hint.
     * Expected: a fix with the heading NOT measured (it is the hint), 1 tag, fit error 0, and the exact position.
     */
    @Test
    public void oneTagGivesThePositionWhenTheHeadingIsKnown() {
        int checked = 0;
        for (Pose2 truth : TRUTHS) {
            for (CellSpec cell : allCells()) {
                for (boolean down : new boolean[]{false, true}) {
                    if (!facesRobot(cell, down, truth)) {
                        continue;
                    }
                    for (int i = 0; i < 4; i++) {
                        checked++;
                        TagPoseSolver.Fix fix = only(solver().solve(observe(truth, cell, down, i), truth.heading));
                        String what = cell + " tag " + i + (down ? " DOWN" : " UP") + " from " + truth;
                        assertFalse(what, fix.hasHeading);
                        assertEquals(what, 1, fix.tagCount);
                        assertEquals(what, down, fix.down);
                        assertEquals(what, 0.0, fix.residualIn, 0.0);
                        assertEquals(what, 0.0, positionError(fix.robot, truth), EXACT);
                        assertEquals(what, 0.0, Angles.distance(fix.robot.heading, truth.heading), EXACT);
                    }
                }
            }
        }
        assertTrue("cases " + checked, checked >= 40);
    }

    /**
     * Situation: one tag, hint 3 degrees off the true heading.
     * Expected: the heading is the hint; the position is off by the arc the robot swings around the tag: 2 x range x sin(1.5 deg).
     */
    @Test
    public void aWrongHintSwingsTheOneTagPositionAroundTheTag() {
        Pose2 truth = TRUTHS[0];
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        List<TagObservation> tags = observe(truth, cell, false, 2);
        double hint = truth.heading + Math.toRadians(3.0);
        TagPoseSolver.Fix fix = only(solver().solve(tags, hint));
        assertEquals(0.0, Angles.distance(fix.robot.heading, hint), EXACT);
        double range = nearest(tags);
        assertEquals(2.0 * range * Math.sin(Math.toRadians(1.5)), positionError(fix.robot, truth), EXACT);
    }

    /**
     * Situation: one tag of a cell that faces the robot, with the hint half a turn (180 deg) wrong, from every test pose.
     * Expected: no fix. The mirrored robot lands behind the tag row (reason "seen from behind") or off the field; most cases hit the
     * behind-the-row rule.
     */
    @Test
    public void aOneTagHintHalfATurnWrongGivesNoFix() {
        int checked = 0;
        int behind = 0;
        for (Pose2 truth : TRUTHS) {
            for (CellSpec cell : allCells()) {
                for (boolean down : new boolean[]{false, true}) {
                    if (!facesRobot(cell, down, truth)) {
                        continue;
                    }
                    for (int i = 0; i < 4; i++) {
                        TagPoseSolver s = solver();
                        List<TagPoseSolver.Fix> fixes = s.solve(observe(truth, cell, down, i), truth.heading + Math.PI);
                        String what = cell + " tag " + i + (down ? " DOWN" : " UP") + " from " + truth;
                        assertTrue(what + ": " + fixes, fixes.isEmpty());
                        boolean fromBehind = s.lastSkipReason().contains("from behind");
                        assertTrue(what + ": " + s.lastSkipReason(), fromBehind || s.lastSkipReason().contains("outside the field"));
                        behind += fromBehind ? 1 : 0;
                        checked++;
                    }
                }
            }
        }
        assertTrue("cases " + checked, checked >= 40);
        assertTrue("behind-the-row drops " + behind, behind >= 20);
    }

    /**
     * Situation: only one tag in view and no heading hint (NaN).
     * Expected: no fix (one point cannot give a heading), and the skip reason says so.
     */
    @Test
    public void oneTagWithoutAHintIsSkipped() {
        TagPoseSolver s = solver();
        List<TagPoseSolver.Fix> fixes = s.solve(observe(TRUTHS[0], field.cell(Alliance.RED, Side.AUDIENCE), false, 1), Double.NaN);
        assertTrue(fixes.toString(), fixes.isEmpty());
        assertTrue(s.lastSkipReason(), s.lastSkipReason().contains("heading unknown"));
    }

    /**
     * Situation: minTagsForHeading = 3; the RED audience cell shows 2 tags, the BLUE audience cell 3 tags.
     * Expected: without a hint only the BLUE fix (measured); with the true heading as hint also a RED fix (hint heading, exact
     * position); best() still prefers the measured BLUE fix.
     */
    @Test
    public void aCellWithTooFewTagsNeedsTheHint() {
        cfg.minTagsForHeading = 3;
        Pose2 truth = Pose2.ofDegrees(70.0, 20.0, -95.0);
        CellSpec red = field.cell(Alliance.RED, Side.AUDIENCE);
        CellSpec blue = field.cell(Alliance.BLUE, Side.AUDIENCE);
        List<TagObservation> tags = image(observe(truth, red, false, 0, 3), observe(truth, blue, false, 0, 1, 2));

        TagPoseSolver.Fix alone = only(solver().solve(tags, Double.NaN));
        assertSame(blue, alone.cell);
        assertTrue(alone.hasHeading);

        List<TagPoseSolver.Fix> both = solver().solve(tags, truth.heading);
        assertEquals(both.toString(), 2, both.size());
        for (TagPoseSolver.Fix f : both) {
            assertEquals(f.toString(), f.cell == blue, f.hasHeading);
            assertEquals(f.toString(), 0.0, positionError(f.robot, truth), EXACT);
        }
        assertSame(blue, TagPoseSolver.best(both).cell);
    }

    /**
     * Situation: minTagsForHeading set to 1 (a bad setting) and a single tag with no hint.
     * Expected: still no fix: a heading always needs at least two tags.
     */
    @Test
    public void aHeadingAlwaysNeedsTwoTagsWhateverTheSetting() {
        cfg.minTagsForHeading = 1;
        List<TagPoseSolver.Fix> fixes = solver().solve(
                observe(TRUTHS[1], field.cell(Alliance.BLUE, Side.REAR), false, 3), Double.NaN);
        assertTrue(fixes.toString(), fixes.isEmpty());
    }

    // ---- rejections ----

    /**
     * Situation: 4 tags, one reported 5 in out of place along the row (a bad reading); the BLUE audience cell is seen cleanly.
     * Expected: the shipped fit-error gate throws the bad cell away (with the gate open its fit error is above the gate);
     * the clean cell still gives its fix. A tag only 1 in off passes.
     */
    @Test
    public void aTagFiveInchesOutOfPlaceThrowsItsCellAway() {
        Pose2 truth = Pose2.ofDegrees(70.0, 20.0, -90.0);
        CellSpec red = field.cell(Alliance.RED, Side.AUDIENCE);
        CellSpec blue = field.cell(Alliance.BLUE, Side.AUDIENCE);
        double[] p = tagSpot(red, false, 3);

        List<TagObservation> badRed = observe(truth, red, false, 0, 1, 2);
        badRed.add(seen(red.baseTagId + 3, truth, p[0] + 5.0, p[1], p[2]));
        List<TagObservation> cleanBlue = observe(truth, blue, false, 0, 1, 2);

        double shippedGate = cfg.maxResidualIn;
        TagPoseSolver s = solver();
        TagPoseSolver.Fix kept = only(s.solve(image(badRed, cleanBlue), Double.NaN));
        assertSame("only the clean cell is left", blue, kept.cell);
        assertTrue(s.lastSkipReason(), s.lastSkipReason().contains("fit the map badly"));

        cfg.maxResidualIn = Double.POSITIVE_INFINITY;
        TagPoseSolver.Fix open = only(solver().solve(badRed, Double.NaN));
        assertTrue("fit error " + open.residualIn + " in must be above the shipped gate " + shippedGate
                + " (if the gate was raised, this test needs a bigger bad reading)", open.residualIn > shippedGate);

        cfg.maxResidualIn = shippedGate;
        List<TagObservation> slightlyOff = observe(truth, red, false, 0, 1, 2);
        slightlyOff.add(seen(red.baseTagId + 3, truth, p[0] + 1.0, p[1], p[2]));
        TagPoseSolver.Fix passed = only(solver().solve(slightlyOff, Double.NaN));
        assertTrue(passed.residualIn > 0.0 && passed.residualIn < shippedGate);
    }

    /**
     * Situation: the robot (as the tags say) is 20 in outside the field on the red side, 20 in past the rear wall, or 3 in outside
     * the red wall (inside the margin).
     * Expected: the first two are thrown away; the last one is kept.
     */
    @Test
    public void aPoseOutsideTheFieldIsThrownAway() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        CellSpec rearCell = field.cell(Alliance.RED, Side.REAR);
        Pose2 westOut = Pose2.ofDegrees(-20.0, 40.0, 180.0);
        Pose2 rearOut = Pose2.ofDegrees(60.0, field.size() + 20.0, 90.0);
        Pose2 inMargin = Pose2.ofDegrees(-cfg.fieldMarginIn / 2.0, 40.0, 180.0);

        TagPoseSolver s = solver();
        assertTrue(s.solve(observe(westOut, cell, false, 0, 1, 2, 3), Double.NaN).isEmpty());
        assertTrue(s.lastSkipReason(), s.lastSkipReason().contains("outside the field"));
        assertTrue(s.solve(observe(rearOut, rearCell, false, 0, 1, 2, 3), Double.NaN).isEmpty());
        assertTrue(s.lastSkipReason(), s.lastSkipReason().contains("outside the field"));
        // A 1-tag fix is checked too.
        assertTrue(solver().solve(observe(westOut, cell, false, 2), westOut.heading).isEmpty());

        TagPoseSolver.Fix kept = only(solver().solve(observe(inMargin, cell, false, 0, 1, 2, 3), Double.NaN));
        assertEquals(0.0, positionError(kept.robot, inMargin), EXACT);
    }

    /**
     * Situation: the robot looks along a cell's tag row from the side, so its tags are at different ranges. The range limit is set
     * between the 2nd and 3rd nearest tag, then below the nearest.
     * Expected: first only the 2 near tags are used (pose still exact, range = nearest); then no fix at all.
     */
    @Test
    public void tagsBeyondTheRangeLimitAreNotUsed() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 truth = Pose2.ofDegrees(15.0, 45.0, 170.0);
        List<TagObservation> tags = observe(truth, cell, false, 0, 1, 2, 3);
        double[] ranges = new double[4];
        for (int i = 0; i < 4; i++) {
            ranges[i] = tags.get(i).horizontalRangeIn();
        }
        Arrays.sort(ranges);

        cfg.maxTagRangeIn = (ranges[1] + ranges[2]) / 2.0;
        TagPoseSolver.Fix fix = only(solver().solve(tags, Double.NaN));
        assertEquals(2, fix.tagCount);
        assertEquals(ranges[0], fix.rangeIn, EXACT);
        assertEquals(0.0, positionError(fix.robot, truth), EXACT);

        cfg.maxTagRangeIn = ranges[0] - 1.0;
        TagPoseSolver s = solver();
        assertTrue(s.solve(tags, truth.heading).isEmpty());
        assertTrue(s.lastSkipReason(), s.lastSkipReason().contains("too far"));
    }

    /**
     * Situation: shipped range limit; the robot sits in the red audience corner and "sees" the BLUE rear cell across the field.
     * Expected: those tags are farther than the limit, so no fix.
     */
    @Test
    public void theShippedRangeLimitDropsTagsAcrossTheField() {
        Pose2 truth = Pose2.ofDegrees(1.0, 1.0, -135.0);
        CellSpec far = field.cell(Alliance.BLUE, Side.REAR);
        List<TagObservation> tags = observe(truth, far, false, 0, 1, 2, 3);
        assertTrue("test setup: every tag beyond the limit", nearest(tags) > cfg.maxTagRangeIn);
        assertTrue(solver().solve(tags, truth.heading).isEmpty());
    }

    // ---- UP or DOWN by height ----

    /**
     * Situation: UP-row tags reported 3 in too high; then tags whose height fits neither row (UP row + tolerance + 1 in).
     * Expected: 3 in off still counts as UP and the floor position is exact (height is not used for x, y); the other is skipped.
     */
    @Test
    public void theRowIsChosenByTagHeight() {
        Pose2 truth = TRUTHS[0];
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        List<TagObservation> high = new ArrayList<TagObservation>();
        List<TagObservation> wild = new ArrayList<TagObservation>();
        for (TagObservation t : observe(truth, cell, false, 0, 1, 2, 3)) {
            high.add(reported(t.id, t.forwardIn, t.leftIn, t.heightIn + 3.0));
            wild.add(reported(t.id, t.forwardIn, t.leftIn, cell.tagRowZ + cfg.tagHeightToleranceIn + 1.0));
        }
        TagPoseSolver.Fix fix = only(solver().solve(high, Double.NaN));
        assertFalse(fix.down);
        assertEquals(0.0, positionError(fix.robot, truth), EXACT);

        TagPoseSolver s = solver();
        assertTrue(s.solve(wild, truth.heading).isEmpty());
        assertTrue(s.lastSkipReason(), s.lastSkipReason().contains("fits neither row"));
    }

    // ---- tags that must be ignored ----

    /**
     * Situation: an image with a direction-only tag of the cell, a tag that is not on the HIVE (ID 7), a tag with a NaN position,
     * a tag reported twice, and 3 good tags.
     * Expected: one fix from the 3 good tags only, exact.
     */
    @Test
    public void tagsWithoutAPositionOrNotOnTheHiveAreIgnored() {
        Pose2 truth = TRUTHS[2];
        CellSpec cell = field.cell(Alliance.RED, Side.REAR);
        List<TagObservation> tags = observe(truth, cell, false, 0, 1, 2);
        // Tag 3 with a direction only; ID 7 (not a HIVE tag) with a position; tag 0 again; a NaN position (bad data).
        tags.add(TagObservation.bearingOnly(cell.baseTagId + 3, 1.0, 2.0, 0.5, 3.0));
        tags.add(reported(7, -30.0, 2.0, cell.tagRowZ));
        tags.add(reported(cell.baseTagId, -30.0, 2.0, cell.tagRowZ));
        tags.add(TagObservation.withPosition(cell.baseTagId + 3, 0.0, 0.0, 0.5, 0.0, Double.NaN, 1.0, cell.tagRowZ));

        TagPoseSolver.Fix fix = only(solver().solve(tags, Double.NaN));
        assertEquals(3, fix.tagCount);
        assertEquals(0.0, positionError(fix.robot, truth), EXACT);

        assertTrue(solver().solve(Collections.<TagObservation>emptyList(), 0.0).isEmpty());
    }

    // ---- best() ----

    /** A made-up fix of the RED audience cell with the given heading flag, tag count and fit error (pose does not matter). */
    private TagPoseSolver.Fix fixOf(boolean hasHeading, int tags, double residualIn) {
        return new TagPoseSolver.Fix(field.cell(Alliance.RED, Side.AUDIENCE), false, tags, hasHeading, 0.0, residualIn, 40.0,
                0.0, 0.0, 0.0, 0.0);
    }

    /**
     * Situation: best() of no list, an empty list, and lists mixing heading flags, tag counts and fit errors.
     * Expected: null for none; a measured heading beats more tags; then more tags beat a smaller fit error; then the smaller error.
     */
    @Test
    public void bestPrefersAMeasuredHeadingThenMoreTagsThenTheSmallestError() {
        assertNull(TagPoseSolver.best(null));
        assertNull(TagPoseSolver.best(new ArrayList<TagPoseSolver.Fix>()));

        TagPoseSolver.Fix measured2 = fixOf(true, 2, 1.0);
        TagPoseSolver.Fix hinted4 = fixOf(false, 4, 0.0);
        assertSame(measured2, TagPoseSolver.best(Arrays.asList(hinted4, measured2)));

        TagPoseSolver.Fix measured4 = fixOf(true, 4, 1.5);
        assertSame(measured4, TagPoseSolver.best(Arrays.asList(measured2, measured4, hinted4)));

        TagPoseSolver.Fix measured4Better = fixOf(true, 4, 0.2);
        assertSame(measured4Better, TagPoseSolver.best(Arrays.asList(measured4, measured4Better, measured2)));
        assertSame(measured4Better, TagPoseSolver.best(Arrays.asList(measured4Better, measured4)));
    }

    /** Situation: the shipped settings. Expected: they come from BioBuzzConstants unchanged. */
    @Test
    public void theConfigComesFromTheConstants() {
        assertEquals(BioBuzzConstants.Positioning.MIN_TAGS_FOR_HEADING, cfg.minTagsForHeading);
        assertEquals(BioBuzzConstants.Positioning.TAG_FIT_MAX_RESIDUAL_IN, cfg.maxResidualIn, 0.0);
        assertEquals(BioBuzzConstants.Positioning.FIELD_MARGIN_IN, cfg.fieldMarginIn, 0.0);
        assertEquals(BioBuzzConstants.Positioning.MAX_TAG_RANGE_IN, cfg.maxTagRangeIn, 0.0);
        assertEquals(BioBuzzConstants.Vision.TAG_HEIGHT_TOLERANCE_IN, cfg.tagHeightToleranceIn, 0.0);
    }
}
