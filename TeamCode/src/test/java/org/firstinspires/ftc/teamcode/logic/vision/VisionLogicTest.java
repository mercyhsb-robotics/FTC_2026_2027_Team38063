package org.firstinspires.ftc.teamcode.logic.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotGeometry;

/**
 * Tests Limelight vision logic: {@link CameraModel}, {@link ClusterAnalyzer} (cell UP or DOWN, range), {@link HiveTracker} (belief).
 * Cluster = four tags of a cell; tx/ty = tag angle (deg) from crosshair; azimuth = direction (rad) from the robot's front, CCW positive.
 */
public class VisionLogicTest {
    /** Allowed rounding error when comparing decimals (in or rad). */
    private static final double EPS = 1e-6;

    /** Shared setup: the field map, the camera as mounted, the analyzer settings and the analyzer under test. */
    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private final ClusterAnalyzer.Config cfg = ClusterAnalyzer.Config.fromConstants();
    private final ClusterAnalyzer analyzer = new ClusterAnalyzer(field, cfg);

    // ------------------------------------------------------------------ a virtual camera

    /**
     * Field position of tag {@code index} of a cell that is UP or DOWN.
     * @return field x, y and height above the floor (in)
     */
    private double[] tagWorld(CellSpec cell, int index, boolean cellIsUp) {
        double x = cell.tagFieldX(index);
        if (cellIsUp) {
            return new double[]{x, cell.tagRowY, cell.tagRowZ};
        }
        // DOWN tag row: 11.65 in out from the pivot plane on the cell's side, 35.58 in high.
        double y = field.center() + cell.side.ySign() * 11.65;
        return new double[]{x, y, cell.downTagRowZ};
    }

    /**
     * Virtual camera: what a Limelight would report for the chosen tags of a cell from the given robot pose (no lens distortion,
     * no missed tags).
     *
     * @param noiseIn standard deviation of the noise added to the 3D tag position (in; 0 = perfect)
     * @param seed same seed, same noise, so a test is repeatable
     */
    private List<TagObservation> observe(Pose2 robot, CellSpec cell, boolean cellIsUp, int[] indexes,
                                         double noiseIn, long seed) {
        Random rng = new Random(seed);
        List<TagObservation> out = new ArrayList<TagObservation>();
        for (int i : indexes) {
            double[] w = tagWorld(cell, i, cellIsUp);
            // Gaussian noise on the tag's robot-frame position.
            double f = robot.forwardOf(w[0], w[1]) + noiseIn * rng.nextGaussian();
            double l = robot.leftOf(w[0], w[1]) + noiseIn * rng.nextGaussian();
            double u = w[2] + noiseIn * rng.nextGaussian();
            double[] tt = camera.txTyOf(f, l, u);
            out.add(TagObservation.withPosition(cell.baseTagId + i, tt[0], tt[1], 0.5,
                    camera.azimuthOf(tt[0], tt[1]), f, l, u));
        }
        return out;
    }

    /** Indexes of all four tags of a cell (numbered 0 to 3 in ID order). */
    private static final int[] ALL = {0, 1, 2, 3};

    // ------------------------------------------------------------------ CameraModel

    /**
     * Situation: 50 random points (fixed seed) are converted robot-to-camera and back.
     * Expected: each point returns to where it started, within 1e-6 in.
     */
    @Test
    public void cameraAndRobotFramesRoundTrip() {
        Random rng = new Random(7);
        for (int k = 0; k < 50; k++) {
            double f = -80 + 160 * rng.nextDouble();
            double l = -40 + 80 * rng.nextDouble();
            double h = 5 + 60 * rng.nextDouble();
            double[] c = camera.robotToCamera(f, l, h);
            double[] r = camera.cameraToRobot(c[0], c[1], c[2]);
            assertEquals(f, r[0], EPS);
            assertEquals(l, r[1], EPS);
            assertEquals(h, r[2], EPS);
        }
    }

    /**
     * Situation: a camera at the robot center, 10 in up, looking out the BACK (yaw 180 deg), tilted up 30 deg.
     * Expected: a point 10 in right in the image is 10 in to the robot's LEFT; a point 100 in along the optical axis is behind and above.
     */
    @Test
    public void aRearCameraSeesImageRightAsRobotLeftAndTheOpticalAxisPointsBackAndUp() {
        CameraModel rear = new CameraModel(0, 0, 10, 180, 30);
        double[] right = rear.cameraToRobot(10, 0, 0);
        assertEquals(0.0, right[0], EPS);
        assertEquals(10.0, right[1], EPS);                       // = robot LEFT
        double[] ahead = rear.cameraToRobot(0, 0, 100);
        assertEquals(-100 * Math.cos(Math.toRadians(30)), ahead[0], EPS);   // behind
        assertEquals(0.0, ahead[1], EPS);
        assertEquals(10 + 100 * Math.sin(Math.toRadians(30)), ahead[2], EPS); // and up
    }

    /**
     * Situation: the real camera mount; a tag at the image center, then one 10 deg right of the crosshair.
     * Expected: the center tag is straight behind (azimuth +180 or -180 deg); the right tag is back-and-LEFT (between 90 and 180 deg).
     */
    @Test
    public void txOnARearCameraTurnsIntoABearingTowardTheRobotsLeft() {
        double straightBack = camera.azimuthOf(0, 0);
        assertEquals(Math.PI, Math.abs(straightBack), EPS);
        double a = camera.azimuthOf(10, 0);
        assertTrue("right-of-crosshair on a rear camera is back-and-left: " + Math.toDegrees(a),
                a > Math.PI / 2 && a < Math.PI);
    }

    /**
     * Situation: a camera tilted up 50 deg and a tag 40 in high, 40 in behind and 10 in to the side.
     * Expected: tx is smaller than the true floor bearing, atan(10/40) = 14 deg: a steeply tilted camera sees fewer degrees sideways.
     */
    @Test
    public void txScaleShrinksWithCameraPitch() {
        CameraModel pitched = new CameraModel(0, 0, 0, 180, 50);
        double[] tt = pitched.txTyOf(-40, 10, 40);
        double realBearing = Math.toDegrees(Math.atan2(10, 40));
        assertTrue(Math.abs(tt[0]) < realBearing);
    }

    // ------------------------------------------------------------------ ClusterAnalyzer

    /**
     * Situation: robot at (55, 14) facing -97 deg at the RED audience cell; the camera shows any subset of its four tags, no noise.
     * Expected: one view of that cell, UP with full geometry; range, aim error and implied robot position all equal the true values.
     */
    @Test
    public void anUpClusterGivesExactRangeBearingAndImpliedPositionFromAnyVisibleSubset() {
        Pose2 robot = Pose2.ofDegrees(55.0, 14.0, -97.0);
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        double trueRange = ShotGeometry.rangeTo(robot, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        double trueAimError = ShotGeometry.aimError(robot, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);

        // all four tags, pairs, and a single tag
        int[][] subsets = {ALL, {0, 1}, {2, 3}, {1, 2}, {0, 3}, {3}};
        for (int[] subset : subsets) {
            List<ClusterView> views = analyzer.analyze(Alliance.RED, robot.heading,
                    observe(robot, cell, true, subset, 0, 1));
            assertEquals(1, views.size());
            ClusterView v = views.get(0);
            assertSame(cell, v.cell);
            assertEquals(ClusterView.Orientation.UP, v.orientation);
            assertTrue(v.hasGeometry);
            assertEquals("range, subset " + subset.length, trueRange, v.rangeIn, 1e-6);
            assertEquals("aim error", trueAimError, v.aimErrorRad, 1e-6);
            assertEquals("implied x", robot.x, v.impliedX, 1e-6);
            assertEquals("implied y", robot.y, v.impliedY, 1e-6);
        }
    }

    /**
     * Situation: a robot at (62, 124) facing 84 deg, behind the RED rear cell, seeing all four of its tags.
     * Expected: same results as on the audience side (the rear sticker is turned half a turn, so its IDs run the other way).
     */
    @Test
    public void theFarSideClusterWorksTheSameWayFromTheRearOfTheHive() {
        Pose2 robot = Pose2.ofDegrees(62.0, 124.0, 84.0);
        CellSpec cell = field.cell(Alliance.RED, Side.REAR);
        List<ClusterView> views = analyzer.analyze(Alliance.RED, robot.heading, observe(robot, cell, true, ALL, 0, 2));
        assertEquals(1, views.size());
        ClusterView v = views.get(0);
        assertEquals(ClusterView.Orientation.UP, v.orientation);
        assertEquals(robot.x, v.impliedX, 1e-6);
        assertEquals(robot.y, v.impliedY, 1e-6);
        assertEquals(ShotGeometry.rangeTo(robot, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY),
                v.rangeIn, 1e-6);
    }

    /**
     * Situation: the BLUE robot sees BLUE's rear cluster and, in the same frame, an opponent (RED audience) cluster.
     * Expected: analyzing for BLUE returns only BLUE's cell (UP, true implied position); for RED it returns exactly one view.
     */
    @Test
    public void blueClustersAreHandledIdenticallyAndRedTagsAreIgnoredForBlue() {
        Pose2 red = Pose2.ofDegrees(55.0, 14.0, -97.0);
        Pose2 blue = Alliance.BLUE.fromRed(red, field.size());
        CellSpec blueCell = field.cell(Alliance.BLUE, Side.REAR);
        List<TagObservation> tags = observe(blue, blueCell, true, ALL, 0, 3);
        tags.addAll(observe(blue, field.cell(Alliance.RED, Side.AUDIENCE), true, ALL, 0, 4));   // an opponent cluster
        List<ClusterView> views = analyzer.analyze(Alliance.BLUE, blue.heading, tags);
        assertEquals(1, views.size());
        assertSame(blueCell, views.get(0).cell);
        assertEquals(ClusterView.Orientation.UP, views.get(0).orientation);
        assertEquals(blue.x, views.get(0).impliedX, 1e-6);
        assertEquals(blue.y, views.get(0).impliedY, 1e-6);
        // the same tags for RED give only the red view
        assertEquals(1, analyzer.analyze(Alliance.RED, red.heading, tags).size());
    }

    /**
     * Situation: the robot is on the audience side; the RED rear cell is DOWN and its sticker is seen across the gap.
     * Expected: one view reading DOWN, no geometry. Tags give it away: IDs run right to left and sit lower (about 36 in, not 50 in).
     */
    @Test
    public void aDownClusterSeenAcrossTheGapReadsDownByOrderAndHeight() {
        Pose2 robot = Pose2.ofDegrees(59.0, 15.0, -90.0);
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        List<ClusterView> views = analyzer.analyze(Alliance.RED, robot.heading, observe(robot, rear, false, ALL, 0, 5));
        assertEquals(1, views.size());
        assertEquals(ClusterView.Orientation.DOWN, views.get(0).orientation);
        assertFalse(views.get(0).hasGeometry);
    }

    /**
     * Situation: only tag 1 of a cell is visible (once UP, once DOWN).
     * Expected: with no second tag to judge the order, height alone decides: UP reads UP, DOWN reads DOWN.
     */
    @Test
    public void aSingleTagIsClassifiedByItsHeightAlone() {
        Pose2 robot = Pose2.ofDegrees(59.0, 15.0, -90.0);
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        ClusterView up = analyzer.analyze(Alliance.RED, robot.heading, observe(robot, aud, true, new int[]{1}, 0, 6)).get(0);
        assertEquals(ClusterView.Orientation.UP, up.orientation);
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        ClusterView down = analyzer.analyze(Alliance.RED, robot.heading, observe(robot, rear, false, new int[]{1}, 0, 7)).get(0);
        assertEquals(ClusterView.Orientation.DOWN, down.orientation);
    }

    /**
     * Situation: tags whose left-to-right ORDER looks UP but whose measured HEIGHT is the DOWN height.
     * Expected: UNKNOWN. When the two clues disagree the robot does not guess; UNKNOWN never counts as UP (G417).
     */
    @Test
    public void disagreementBetweenOrderAndHeightMeansUnknown() {
        Pose2 robot = Pose2.ofDegrees(59.0, 15.0, -90.0);
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        List<TagObservation> tags = observe(robot, aud, false, ALL, 0, 8);
        List<TagObservation> tweaked = new ArrayList<TagObservation>();
        for (TagObservation t : tags) {
            CellSpec c = field.cellForTag(t.id);
            double[] w = tagWorld(aud, c.tagIndex(t.id), true);
            double[] tt = camera.txTyOf(robot.forwardOf(w[0], w[1]), robot.leftOf(w[0], w[1]), w[2]);
            tweaked.add(TagObservation.withPosition(t.id, tt[0], tt[1], 0.5, camera.azimuthOf(tt[0], tt[1]),
                    robot.forwardOf(w[0], w[1]), robot.leftOf(w[0], w[1]), aud.downTagRowZ));
        }
        ClusterView v = analyzer.analyze(Alliance.RED, robot.heading, tweaked).get(0);
        assertEquals(ClusterView.Orientation.UNKNOWN, v.orientation);
    }

    /**
     * Situation: four tags measured 5 in high, far from both the UP row (about 50 in) and the DOWN row (about 36 in).
     * Expected: UNKNOWN (a tag that low is probably a reflection and must not locate the robot or approve a shot).
     */
    @Test
    public void implausibleTagHeightsAreRejected() {
        Pose2 robot = Pose2.ofDegrees(59.0, 15.0, -90.0);
        CellSpec aud = field.cell(Alliance.RED, Side.AUDIENCE);
        List<TagObservation> tags = new ArrayList<TagObservation>();
        for (int i = 0; i < 4; i++) {
            double[] w = tagWorld(aud, i, true);
            double f = robot.forwardOf(w[0], w[1]);
            double l = robot.leftOf(w[0], w[1]);
            double[] tt = camera.txTyOf(f, l, 5.0);                    // 5 in high: nonsense (a reflection on the floor)
            tags.add(TagObservation.withPosition(aud.baseTagId + i, tt[0], tt[1], 0.5, camera.azimuthOf(tt[0], tt[1]), f, l, 5.0));
        }
        assertEquals(ClusterView.Orientation.UNKNOWN, analyzer.analyze(Alliance.RED, robot.heading, tags).get(0).orientation);
    }

    /**
     * Situation: 40 runs with different random noise (standard deviation 0.5 in) on every tag position (fixed seeds, so repeatable).
     * Expected: every run reads UP and the worst range error is under 1.5 in.
     */
    @Test
    public void halfAnInchOfMeasurementNoiseGivesAnInchOfRangeAccuracy() {
        Pose2 robot = Pose2.ofDegrees(55.0, 14.0, -97.0);
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        double trueRange = ShotGeometry.rangeTo(robot, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        double worst = 0;
        for (long seed = 1; seed <= 40; seed++) {
            ClusterView v = analyzer.analyze(Alliance.RED, robot.heading, observe(robot, cell, true, ALL, 0.5, seed)).get(0);
            assertEquals(ClusterView.Orientation.UP, v.orientation);
            worst = Math.max(worst, Math.abs(v.rangeIn - trueRange));
        }
        // 1.5 in is three times the noise: a generous bound
        assertTrue("worst range error " + worst, worst < 1.5);
    }

    /**
     * Situation: a robot at (52, 14) facing -90 deg sees all four RED audience tags, reduced to angles only (no 3D position).
     * Expected: still UP (from the tag order), hasGeometry false, hasBearing true, aim error under 20 deg.
     */
    @Test
    public void bearingOnlyTagsStillGiveAnAimErrorButNoRange() {
        Pose2 robot = Pose2.ofDegrees(52.0, 14.0, -90.0);
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        List<TagObservation> full = observe(robot, cell, true, ALL, 0, 9);
        List<TagObservation> bearing = new ArrayList<TagObservation>();
        for (TagObservation t : full) {
            bearing.add(TagObservation.bearingOnly(t.id, t.txDeg, t.tyDeg, t.areaPct, t.azimuthRad));
        }
        ClusterView v = analyzer.analyze(Alliance.RED, robot.heading, bearing).get(0);
        assertEquals(ClusterView.Orientation.UP, v.orientation);
        assertFalse(v.hasGeometry);
        assertTrue(v.hasBearing);
        // True bearing is about 10 deg (cluster about 7 in to the robot's left, 39 in behind the camera); 20 deg is a loose bound.
        assertTrue(Math.abs(Math.toDegrees(v.aimErrorRad)) < 20);
    }

    // ------------------------------------------------------------------ HiveTracker

    /** A camera snapshot: healthy link, no tags, a 0.03 s old image, read at {@code now}; {@code fresh} = a NEW image or a repeat. */
    private static VisionFrame frame(double now, boolean fresh) {
        return new VisionFrame(VisionFrame.Status.OK, fresh, 0.03, now, Collections.<TagObservation>emptyList());
    }

    /** A hand-made ClusterView with only the cell and the UP/DOWN/UNKNOWN reading (four tags, no geometry). */
    private ClusterView view(CellSpec cell, ClusterView.Orientation o) {
        return new ClusterView(cell, 4, o, false, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false, Double.NaN, Double.NaN);
    }

    /** A fresh RED HiveTracker with the real settings; it believes AUDIENCE is up, unconfirmed. */
    private HiveTracker tracker() {
        return new HiveTracker(field, Alliance.RED, HiveTracker.Config.fromConstants());
    }

    /**
     * Situation: a new RED tracker, then one new frame in which the AUDIENCE cell reads UP.
     * Expected: before the frame it believes AUDIENCE (match-start state), unconfirmed; the sighting returns CONFIRMED, still on AUDIENCE.
     */
    @Test
    public void theTrackerStartsFromTheSetupFigureAndGetsConfirmedByTheFirstSighting() {
        HiveTracker t = tracker();
        assertEquals(Side.AUDIENCE, t.upSide());
        assertFalse(t.confirmed());
        List<ClusterView> v = Collections.singletonList(view(field.cell(Alliance.RED, Side.AUDIENCE), ClusterView.Orientation.UP));
        assertEquals(HiveTracker.Event.CONFIRMED, t.update(0.1, frame(0.1, true), v, Side.AUDIENCE));
        assertTrue(t.confirmed());
        assertEquals(Side.AUDIENCE, t.upSide());
    }

    /**
     * Situation: tracker says AUDIENCE, frames say REAR is UP: new frames at 1.00 s and 1.05 s, repeat at 1.06 s, new frame at 1.20 s.
     * Expected: no change until the third new frame; then CHANGED_BY_VISION, REAR, confirmed, changeCount 1 (one bad frame must not flip).
     */
    @Test
    public void disagreementNeedsSeveralNewFramesAndTimeBeforeTheBeliefChanges() {
        HiveTracker t = tracker();
        List<ClusterView> says = Collections.singletonList(view(field.cell(Alliance.RED, Side.REAR), ClusterView.Orientation.UP));
        assertEquals(HiveTracker.Event.NONE, t.update(1.00, frame(1.00, true), says, Side.REAR));
        assertEquals(HiveTracker.Event.NONE, t.update(1.05, frame(1.05, true), says, Side.REAR));
        assertEquals(HiveTracker.Event.NONE, t.update(1.06, frame(1.06, false), says, Side.REAR));   // repeated frame: ignored
        assertEquals(Side.AUDIENCE, t.upSide());
        assertEquals(HiveTracker.Event.CHANGED_BY_VISION, t.update(1.20, frame(1.20, true), says, Side.REAR));
        assertEquals(Side.REAR, t.upSide());
        assertTrue(t.confirmed());
        assertEquals(1, t.changeCount());
    }

    /**
     * Situation: three new frames in which AUDIENCE reads DOWN while the tracker believes AUDIENCE is up.
     * Expected: after the third frame the belief switches to REAR (CHANGED_BY_VISION): DOWN on one cell means the other is UP.
     */
    @Test
    public void aDownReadingOfOneCellMeansTheOtherCellIsUp() {
        HiveTracker t = tracker();
        List<ClusterView> says = Collections.singletonList(view(field.cell(Alliance.RED, Side.AUDIENCE), ClusterView.Orientation.DOWN));
        t.update(0.0, frame(0.0, true), says, Side.REAR);
        t.update(0.1, frame(0.1, true), says, Side.REAR);
        assertEquals(HiveTracker.Event.CHANGED_BY_VISION, t.update(0.2, frame(0.2, true), says, Side.REAR));
        assertEquals(Side.REAR, t.upSide());
    }

    /**
     * Situation: ten new frames in which BOTH cells read UP (impossible).
     * Expected: no event; the belief stays AUDIENCE, unconfirmed (contradictory evidence is thrown away).
     */
    @Test
    public void conflictingClustersInOneFrameAreIgnored() {
        HiveTracker t = tracker();
        List<ClusterView> both = new ArrayList<ClusterView>();
        both.add(view(field.cell(Alliance.RED, Side.AUDIENCE), ClusterView.Orientation.UP));
        both.add(view(field.cell(Alliance.RED, Side.REAR), ClusterView.Orientation.UP));
        for (int i = 0; i < 10; i++) {
            assertEquals(HiveTracker.Event.NONE, t.update(i * 0.05, frame(i * 0.05, true), both, Side.AUDIENCE));
        }
        assertEquals(Side.AUDIENCE, t.upSide());
        assertFalse(t.confirmed());
    }

    /**
     * Situation: the UP cluster is seen steadily for about 0.6 s, then every frame is empty; the robot stays on that side, camera healthy.
     * Expected: within 0.8 s SUSPECTED_TIP, the belief flips to REAR, unconfirmed (a tipping HIVE's tags vanish; G417, G409).
     */
    @Test
    public void tagsSeenSteadilyThenLostFromTheUpSideSuggestATip() {
        HiveTracker t = tracker();
        List<ClusterView> seen = Collections.singletonList(view(field.cell(Alliance.RED, Side.AUDIENCE), ClusterView.Orientation.UP));
        double now = 0;
        for (int i = 0; i < 30; i++) {                 // 0.6 s of steady sighting
            now = i * 0.02;
            t.update(now, frame(now, true), seen, Side.AUDIENCE);
        }
        assertTrue(t.confirmed());
        HiveTracker.Event last = HiveTracker.Event.NONE;
        for (int i = 0; i < 40 && last == HiveTracker.Event.NONE; i++) {   // then nothing for up to 0.8 s
            now += 0.02;
            last = t.update(now, frame(now, true), Collections.<ClusterView>emptyList(), Side.AUDIENCE);
        }
        assertEquals(HiveTracker.Event.SUSPECTED_TIP, last);
        assertEquals(Side.REAR, t.upSide());
        assertFalse(t.confirmed());
    }

    /**
     * Situation: three trackers lose a steady UP cluster: (1) robot on the OTHER side, (2) camera stalled, (3) tags missing only 0.2 s.
     * Expected: no tip is suspected in any case; the belief stays AUDIENCE (these losses are harmless).
     */
    @Test
    public void lossIsNotATipFromTheWrongSideOrWithADeadCameraOrAfterABriefGlitch() {
        List<ClusterView> seen = Collections.singletonList(view(field.cell(Alliance.RED, Side.AUDIENCE), ClusterView.Orientation.UP));
        List<ClusterView> none = Collections.<ClusterView>emptyList();

        HiveTracker wrongSide = tracker();
        double now = 0;
        for (int i = 0; i < 30; i++) {
            now = i * 0.02;
            wrongSide.update(now, frame(now, true), seen, Side.AUDIENCE);
        }
        for (int i = 0; i < 100; i++) {
            now += 0.02;
            assertEquals(HiveTracker.Event.NONE, wrongSide.update(now, frame(now, true), none, Side.REAR));
        }
        assertEquals(Side.AUDIENCE, wrongSide.upSide());

        HiveTracker deadCamera = tracker();
        now = 0;
        for (int i = 0; i < 30; i++) {
            now = i * 0.02;
            deadCamera.update(now, frame(now, true), seen, Side.AUDIENCE);
        }
        for (int i = 0; i < 100; i++) {
            now += 0.02;
            assertEquals(HiveTracker.Event.NONE, deadCamera.update(now, VisionFrame.unavailable(VisionFrame.Status.STALLED, now), none, Side.AUDIENCE));
        }
        assertEquals(Side.AUDIENCE, deadCamera.upSide());

        HiveTracker glitch = tracker();
        now = 0;
        for (int i = 0; i < 30; i++) {
            now = i * 0.02;
            glitch.update(now, frame(now, true), seen, Side.AUDIENCE);
        }
        for (int i = 0; i < 10; i++) {                 // 0.2 s without tags: shorter than the loss time
            now += 0.02;
            glitch.update(now, frame(now, true), none, Side.AUDIENCE);
        }
        now += 0.02;
        glitch.update(now, frame(now, true), seen, Side.AUDIENCE);
        assertEquals(Side.AUDIENCE, glitch.upSide());
    }

    /**
     * Situation: TeleOp (updateNoTipGuess): the UP cluster is seen steadily, then 3 s of healthy new frames with none of our tags (the
     * camera turned away, or a robot in front of it); then new frames in which the AUDIENCE cell reads DOWN (a real tip, seen).
     * Expected: no tip is guessed from the missing tags (still AUDIENCE, no event); the DOWN reading flips the belief to REAR.
     */
    @Test
    public void teleOpNeverGuessesATipFromVanishedTagsButStillReadsTheCamera() {
        CellSpec audience = field.cell(Alliance.RED, Side.AUDIENCE);
        List<ClusterView> seen = Collections.singletonList(view(audience, ClusterView.Orientation.UP));
        List<ClusterView> none = Collections.<ClusterView>emptyList();
        HiveTracker t = tracker();
        double now = 0;
        for (int i = 0; i < 30; i++) {                 // 0.6 s of steady sighting
            now = i * 0.02;
            t.updateNoTipGuess(now, frame(now, true), seen);
        }
        assertTrue(t.confirmed());
        for (int i = 0; i < 150; i++) {                // 3 s without our tags
            now += 0.02;
            assertEquals(HiveTracker.Event.NONE, t.updateNoTipGuess(now, frame(now, true), none));
        }
        assertEquals(Side.AUDIENCE, t.upSide());
        assertTrue(t.confirmed());

        List<ClusterView> down = Collections.singletonList(view(audience, ClusterView.Orientation.DOWN));
        HiveTracker.Event last = HiveTracker.Event.NONE;
        for (int i = 0; i < 20 && last == HiveTracker.Event.NONE; i++) {
            now += 0.05;
            last = t.updateNoTipGuess(now, frame(now, true), down);
        }
        assertEquals(HiveTracker.Event.CHANGED_BY_VISION, last);
        assertEquals(Side.REAR, t.upSide());
    }

    /**
     * Situation: driver toggles belief (toggle button); "cell never seen" flips it; driver forces AUDIENCE; sideOf gets y = 20 and y = 110.
     * Expected: REAR (CHANGED_BY_DRIVER, confirmed); then AUDIENCE, unconfirmed; forceUp keeps AUDIENCE; sideOf says AUDIENCE, then REAR.
     */
    @Test
    public void theDriverCanForceOrToggleTheBelief() {
        HiveTracker t = tracker();
        assertEquals(HiveTracker.Event.CHANGED_BY_DRIVER, t.toggle());
        assertEquals(Side.REAR, t.upSide());
        assertTrue("the driver's word counts as confirmed", t.confirmed());
        t.flipBecauseUnseen();
        assertEquals(Side.AUDIENCE, t.upSide());
        assertFalse(t.confirmed());
        t.forceUp(Side.AUDIENCE);
        assertEquals(Side.AUDIENCE, t.upSide());
        assertEquals(Side.AUDIENCE, HiveTracker.sideOf(Pose2.ofDegrees(60, 20, 0), field));
        assertEquals(Side.REAR, HiveTracker.sideOf(Pose2.ofDegrees(60, 110, 0), field));
    }
}
