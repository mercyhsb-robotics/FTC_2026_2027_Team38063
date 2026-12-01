package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Before;
import org.junit.Test;

/**
 * Tests {@link PoseCorrector}: the camera pulls a drifted odometry position toward the truth, but only when the sighting is trustworthy.
 * A virtual camera sees the HIVE tags from the TRUE position. Gate = limit for dropping a reading; gain = share corrected per step.
 */
public class PoseCorrectorTest {
    /** Shared fixture: the field map, the camera as mounted and the real analyzer. */
    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private final ClusterAnalyzer analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());

    /** Where the robot really is (x, y in inches, heading in degrees): front toward the audience wall, turned 7 degrees. */
    private final Pose2 truth = Pose2.ofDegrees(55.0, 14.0, -97.0);
    /** The cell the virtual camera looks at: the RED audience-side cell. */
    private final CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);

    /** The corrector's settings, rebuilt from BioBuzzConstants before every test. */
    private PoseCorrector.Config config;

    /** Runs before each test: loads the real settings and switches the feature ON. */
    @Before
    public void setUp() {
        config = PoseCorrector.Config.fromConstants();
        config.enabled = true;          // the shipped default is off
    }

    // ---- helpers ----

    /** What the virtual camera reports for the chosen tags (indexes 0 to 3) of the cell, seen from {@code truth}; no noise. */
    private List<TagObservation> observe(boolean cellIsUp, int[] tagIndexes) {
        List<TagObservation> out = new ArrayList<TagObservation>();
        for (int i : tagIndexes) {
            double x = cell.tagFieldX(i);
            // DOWN cell: tag row 11.611 in out from the pivot plane (the field center) and lower; UP cell: tagRowY, tagRowZ
            double y = cellIsUp ? cell.tagRowY : cell.downTagRowY;
            double z = cellIsUp ? cell.tagRowZ : cell.downTagRowZ;
            double f = truth.forwardOf(x, y);
            double l = truth.leftOf(x, y);
            // tx, ty: angles in degrees at which a real Limelight sees the tag
            double[] tt = camera.txTyOf(f, l, z);
            out.add(TagObservation.withPosition(cell.baseTagId + i, tt[0], tt[1], 0.5,
                    camera.azimuthOf(tt[0], tt[1]), f, l, z));
        }
        return out;
    }

    /** All four tag indexes of a cell (0 to 3, in ID order). */
    private static final int[] ALL_FOUR = {0, 1, 2, 3};

    /** Runs the real ClusterAnalyzer on what the virtual camera sees (odometry is passed in only for its heading, as the TeleOp does). */
    private List<ClusterView> viewsFor(Pose2 odometry, boolean cellIsUp, int[] tagIndexes) {
        return analyzer.analyze(Alliance.RED, odometry.heading, observe(cellIsUp, tagIndexes));
    }

    /** A camera snapshot: link OK, a NEW image 0.05 s old, read at time {@code now} (s), with no tags (they arrive as ClusterViews). */
    private static VisionFrame freshFrame(double now) {
        return new VisionFrame(VisionFrame.Status.OK, true, 0.05, now, new ArrayList<TagObservation>());
    }

    /** The odometry position: the truth plus a drift of (dx, dy) inches, same heading (PoseCorrector never touches the heading). */
    private Pose2 drifted(double dx, double dy) {
        return new Pose2(truth.x + dx, truth.y + dy, truth.heading);
    }

    /** How far an odometry position is from the truth, in inches. */
    private double errorOf(Pose2 odometry) {
        return Math.hypot(odometry.x - truth.x, odometry.y - truth.y);
    }

    // ---- the tests ----

    /**
     * Situation: feature switched off (shipped default), odometry drifted by (3, -2) in.
     * Expected: update returns null and nothing is applied (the default must be harmless).
     */
    @Test
    public void doesNothingWhileSwitchedOff() {
        config.enabled = false;
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(3, -2);
        assertNull(corrector.update(1.0, odo, 0, 0, freshFrame(1.0), viewsFor(odo, true, ALL_FOUR)));
        assertEquals(0, corrector.appliedCount());
    }

    /**
     * Situation: odometry 5 in off (4, -3), inside the 10 in gate; robot still; a clean sighting every 0.25 s for 25 tries.
     * Expected: every correction shrinks the error, under 0.1 in at the end; heading never touched.
     */
    @Test
    public void repeatedSightingsPullADriftedPositionBackToTheTruth() {
        config.gain = 0.5;                                       // the mechanism with a partial step (the shipped gain is 1.0)
        config.maxStepIn = 4.0;
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(4.0, -3.0);                          // 5 in of drift, inside the 10 in gate
        double previousError = errorOf(odo);
        double now = 1.0;
        for (int i = 0; i < 25; i++) {
            PoseCorrector.Correction fix = corrector.update(now, odo, 0, 0, freshFrame(now),
                    viewsFor(odo, true, ALL_FOUR));
            if (fix != null) {
                odo = new Pose2(odo.x + fix.dx, odo.y + fix.dy, odo.heading);
                double error = errorOf(odo);
                assertTrue("each correction must reduce the error: " + previousError + " -> " + error,
                        error < previousError);
                previousError = error;
            }
            now += config.minIntervalSec;
        }
        // 0.1 in is about 2.5 mm, finer than a shot needs
        assertTrue("error should be nearly gone, was " + previousError, previousError < 0.1);
        // the heading must come out unchanged (1e-12 rad: rounding only)
        assertEquals("the heading is never touched", truth.heading, odo.heading, 1e-12);
    }

    /**
     * Situation: odometry 2 in off, then 9 in off (inside the 10 in gate).
     * Expected: 2 in: step = gain x 2 in, back toward the truth; 9 in: step capped at maxStepIn, disagreementIn is 9.0.
     */
    @Test
    public void oneCorrectionIsAFractionOfTheDisagreementAndNeverLargerThanTheStepLimit() {
        config.gain = 0.5;                                       // the mechanism with a partial step (the shipped gain is 1.0)
        config.maxStepIn = 4.0;
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(2.0, 0.0);                           // 2 in: gain decides
        PoseCorrector.Correction small = corrector.update(1.0, odo, 0, 0, freshFrame(1.0), viewsFor(odo, true, ALL_FOUR));
        assertNotNull(small);
        // small drift: the gain decides (1e-6 in: rounding only)
        assertEquals(config.gain * 2.0, Math.hypot(small.dx, small.dy), 1e-6);
        assertTrue("the step points back toward the truth", small.dx < 0);

        PoseCorrector second = new PoseCorrector(config);
        Pose2 far = drifted(9.0, 0.0);                           // 9 in: the step limit decides
        PoseCorrector.Correction big = second.update(1.0, far, 0, 0, freshFrame(1.0), viewsFor(far, true, ALL_FOUR));
        assertNotNull(big);
        assertEquals(config.maxStepIn, Math.hypot(big.dx, big.dy), 1e-6);
        assertEquals(9.0, big.disagreementIn, 1e-6);
    }

    /** What the virtual camera sees of the UP cell {@code c} (all four tags) from the true pose {@code at}; no noise. */
    private List<TagObservation> observeUpCell(Pose2 at, CellSpec c) {
        List<TagObservation> out = new ArrayList<TagObservation>();
        for (int i = 0; i < 4; i++) {
            double x = c.tagFieldX(i);
            double f = at.forwardOf(x, c.tagRowY);
            double l = at.leftOf(x, c.tagRowY);
            double[] tt = camera.txTyOf(f, l, c.tagRowZ);
            out.add(TagObservation.withPosition(c.baseTagId + i, tt[0], tt[1], 0.5,
                    camera.azimuthOf(tt[0], tt[1]), f, l, c.tagRowZ));
        }
        return out;
    }

    /**
     * Situation: a RED robot on the BLUE side of the field (the far end, turned half a turn) sees only the BLUE HIVE's UP cell,
     * and its odometry has drifted by (4, -3) in. The shooting views (own alliance) are empty, the position-fix views are not.
     * Expected: the fix views hold the blue cell, and the corrector pulls the odometry back toward the truth: so the position is
     * corrected on both sides of the field, whatever the alliance.
     */
    @Test
    public void theBlueHivesUpCellCorrectsARedRobotToo() {
        Pose2 blueTruth = Alliance.BLUE.fromRed(truth, field.size());
        CellSpec blueCell = field.cell(Alliance.BLUE, Side.REAR);   // the half-turn image of the red audience cell
        List<TagObservation> tags = observeUpCell(blueTruth, blueCell);
        Pose2 odo = new Pose2(blueTruth.x + 4.0, blueTruth.y - 3.0, blueTruth.heading);
        assertTrue("a RED shooter ignores the blue cell", analyzer.analyze(Alliance.RED, odo.heading, tags).isEmpty());
        List<ClusterView> fixViews = analyzer.analyzeBothAlliances(odo.heading, tags);
        assertEquals(1, fixViews.size());
        assertEquals(ClusterView.Orientation.UP, fixViews.get(0).orientation);
        PoseCorrector corrector = new PoseCorrector(config);
        double before = Math.hypot(odo.x - blueTruth.x, odo.y - blueTruth.y);
        double now = 1.0;
        for (int i = 0; i < 25; i++) {
            PoseCorrector.Correction c = corrector.update(now, odo, 0, 0, freshFrame(now), analyzer.analyzeBothAlliances(odo.heading, tags));
            if (c != null) {
                odo = new Pose2(odo.x + c.dx, odo.y + c.dy, odo.heading);
            }
            now += 0.3;
        }
        double after = Math.hypot(odo.x - blueTruth.x, odo.y - blueTruth.y);
        assertTrue("error " + before + " -> " + after, after < 0.1 && after < before);
    }

    /**
     * Situation: the shipped settings, odometry 6 in off (inside the gate), one clean sighting of four tags, robot still.
     * Expected: one correction puts the position on the camera's position (within 0.1 in): the pose follows the camera.
     */
    @Test
    public void withTheShippedSettingsOneSightingPutsThePoseOnTheCameraPosition() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(5.0, -3.0);
        PoseCorrector.Correction fix = corrector.update(1.0, odo, 0, 0, freshFrame(1.0), viewsFor(odo, true, ALL_FOUR));
        assertNotNull(fix);
        Pose2 after = new Pose2(odo.x + fix.dx, odo.y + fix.dy, odo.heading);
        assertTrue("error after one sighting " + errorOf(after), errorOf(after) < 0.1);
    }

    /**
     * Situation: odometry 5 in beyond the largest gate (the first-sighting gate).
     * Expected: no correction; rejectedCount 1, appliedCount 0; the status says 'ignored'.
     */
    @Test
    public void aSightingThatDisagreesByMoreThanTheGateIsThrownAway() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(Math.max(config.gateIn, config.firstGateIn) + 5.0, 0.0);
        assertNull(corrector.update(1.0, odo, 0, 0, freshFrame(1.0), viewsFor(odo, true, ALL_FOUR)));
        assertEquals(0, corrector.appliedCount());
        assertEquals(1, corrector.rejectedCount());
        assertTrue(corrector.status(), corrector.status().contains("ignored"));
    }

    /**
     * Situation: the start position is wrong by more than the normal gate but less than the first-sighting gate.
     * Expected: the first sighting is corrected (a wrong start place is fixed); after that the normal gate applies.
     */
    @Test
    public void theFirstSightingMayFixALargerStartError() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 far = drifted(config.gateIn + 5.0, 0.0);
        assertNotNull(corrector.update(1.0, far, 0, 0, freshFrame(1.0), viewsFor(far, true, ALL_FOUR)));
        assertEquals(1, corrector.appliedCount());
        // Now the normal gate is back: the same error is ignored.
        assertNull(corrector.update(2.0, far, 0, 0, freshFrame(2.0), viewsFor(far, true, ALL_FOUR)));
        assertEquals(1, corrector.rejectedCount());
    }

    /**
     * Situation: 2 in drift, seen while moving 1 in/s over the speed limit, then turning 10 deg/s over the turn limit, then standing still.
     * Expected: the first two are ignored (the image is a little old); the third is corrected.
     */
    @Test
    public void doesNotCorrectWhileTheRobotIsMovingOrTurningFast() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(2.0, 0.0);
        List<ClusterView> views = viewsFor(odo, true, ALL_FOUR);
        assertNull("too fast", corrector.update(1.0, odo, config.maxSpeedInS + 1.0, 0, freshFrame(1.0), views));
        assertNull("turning too fast", corrector.update(2.0, odo, 0,
                Math.toRadians(config.maxOmegaDegS + 10.0), freshFrame(2.0), views));
        assertNotNull("standing still is fine", corrector.update(3.0, odo, 0, 0, freshFrame(3.0), views));
    }

    /**
     * Situation: an image older than the maximum age, a frame that is not new, a camera not connected.
     * Expected: no correction in any of them (only a fresh, real image tells the present position).
     */
    @Test
    public void doesNotCorrectFromAnOldOrRepeatedImage() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(2.0, 0.0);
        List<ClusterView> views = viewsFor(odo, true, ALL_FOUR);
        VisionFrame old = new VisionFrame(VisionFrame.Status.OK, true, config.maxFrameAgeSec + 0.1, 1.0,
                new ArrayList<TagObservation>());
        VisionFrame repeated = new VisionFrame(VisionFrame.Status.OK, false, 0.05, 1.0,
                new ArrayList<TagObservation>());
        VisionFrame notConnected = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 1.0);
        assertNull(corrector.update(1.0, odo, 0, 0, old, views));
        assertNull(corrector.update(1.0, odo, 0, 0, repeated, views));
        assertNull(corrector.update(1.0, odo, 0, 0, notConnected, views));
        assertEquals(0, corrector.appliedCount());
    }

    /**
     * Situation: a correction is applied, then a good sighting half the minimum interval later, then one just after the full interval.
     * Expected: the early one is ignored, the later one applied (rate limit).
     */
    @Test
    public void waitsBetweenCorrections() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(2.0, 0.0);
        List<ClusterView> views = viewsFor(odo, true, ALL_FOUR);
        assertNotNull(corrector.update(1.0, odo, 0, 0, freshFrame(1.0), views));
        assertNull("too soon", corrector.update(1.0 + config.minIntervalSec / 2, odo, 0, 0,
                freshFrame(1.0 + config.minIntervalSec / 2), views));
        assertNotNull("after the wait", corrector.update(1.0 + config.minIntervalSec + 0.01, odo, 0, 0,
                freshFrame(1.0 + config.minIntervalSec + 0.01), views));
    }

    /**
     * Situation: one tag visible; all four visible but the cell is DOWN; two tags (0 and 3) visible.
     * Expected: the first two give no correction, the third does (a DOWN cell's tags are not where the UP table says).
     */
    @Test
    public void needsEnoughTagsAndAnUpCell() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(2.0, 0.0);
        assertNull("one tag is not enough", corrector.update(1.0, odo, 0, 0, freshFrame(1.0),
                viewsFor(odo, true, new int[]{1})));
        assertNull("a cell that is tipped DOWN says nothing reliable about the robot position",
                corrector.update(2.0, odo, 0, 0, freshFrame(2.0), viewsFor(odo, false, ALL_FOUR)));
        assertNotNull("two tags are enough", corrector.update(3.0, odo, 0, 0, freshFrame(3.0),
                viewsFor(odo, true, new int[]{0, 3})));
    }

    /** Situation: the camera sees no cluster (an empty list). Expected: no correction; the status says 'no usable cluster'. */
    @Test
    public void whenNoTagIsInViewNothingHappens() {
        PoseCorrector corrector = new PoseCorrector(config);
        Pose2 odo = drifted(2.0, 0.0);
        assertNull(corrector.update(1.0, odo, 0, 0, freshFrame(1.0), new ArrayList<ClusterView>()));
        assertTrue(corrector.status(), corrector.status().contains("no usable cluster"));
    }
}
