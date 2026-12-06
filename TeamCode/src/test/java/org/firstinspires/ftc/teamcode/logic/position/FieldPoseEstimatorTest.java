package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning.HeadingSource;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Tests {@link FieldPoseEstimator}: the robot's field pose from odometry, gyros and the camera's HIVE tags.
 * A simulated robot has a TRUE pose; its odometry starts in its own frame (not the field's) and drifts; the camera reports the tags
 * it can see from the true pose at the moment the image was taken (the image arrives a few loops late), with noise.
 * The estimator never gets a way to write the odometry: it only reads poses, so every correction lives in its odom-to-field T.
 */
public class FieldPoseEstimatorTest {
    /** Loop time (s). */
    private static final double DT = 0.02;
    /** Camera half field of view (deg), as ShootWorld uses. */
    private static final double HALF_FOV_X_DEG = 27.0;
    private static final double HALF_FOV_Y_DEG = 21.0;

    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private FieldPoseEstimator.Config cfg;

    /** Facing the audience wall 36 in in front of the RED audience (UP) cell: the back camera sees its 4 tags (and 1 BLUE DOWN tag). */
    private static final Pose2 P0 = Pose2.ofDegrees(58.0, 22.0, -90.0);
    /** The odometry starts at (0, 0, 0): its frame is NOT the field's (90 deg turned and shifted). */
    private static final Pose2 ODOM0 = new Pose2(0.0, 0.0, 0.0);

    @Before
    public void setUp() {
        cfg = FieldPoseEstimator.Config.fromConstants();
    }

    // =========================================================================================
    // The simulated robot
    // =========================================================================================

    /** A robot: true pose, odometry with errors in its own frame, a hub IMU, and a camera with age and noise. */
    private final class Sim {
        final FieldPoseEstimator est;
        final Random rng;
        int steps;
        Pose2 truth;
        Pose2 odom;
        /** Every true pose, one per loop (index = loop number), for images taken in the past. */
        final List<Pose2> truthLog = new ArrayList<Pose2>();

        // Odometry errors.
        /** 0.03 = the wheels read 3 % long. */
        double wheelScaleError;
        /** The Pinpoint heading drifts this fast (deg/s). */
        double pinpointDriftDegS;
        /** A loose cable: the odometry stops changing. */
        boolean odomStuck;

        // Hub IMU (exact unless set below; its zero is anywhere).
        boolean imuOn;
        double imuZeroRad = 1.0;
        /** 0.015 = the IMU reads turns 1.5 % long. */
        double imuScaleError;
        /** -1 = the IMU turns the wrong way (a wrong hub mount setting). */
        double imuSign = 1.0;
        /** The IMU is read this long (s) behind the Pinpoint. */
        double imuLagSec;
        /** The true turn since the start (rad, not wrapped), one per loop. */
        final List<Double> turnLog = new ArrayList<Double>();
        final double startHeading;

        // Camera.
        boolean cameraOn = true;
        double noiseIn = 0.1;
        double noiseZIn = 0.3;
        /** A new image every this many loops. */
        int framePeriodLoops = 2;
        /** The image shows the robot this many loops ago. */
        int ageLoops = 3;
        /** Only this tag ID is shown (-1 = all in view). */
        int onlyTagId = -1;
        /** The next image is made as if the robot stood here (a wild image); null = truth. */
        Pose2 wildFrom;
        /** New images that had at least one tag. */
        int images;

        Sim(Pose2 start, Pose2 odomStart, long seed) {
            est = new FieldPoseEstimator(field, new TagPoseSolver(field, TagPoseSolver.Config.fromConstants()), cfg);
            rng = new Random(seed);
            truth = start;
            odom = odomStart;
            truthLog.add(start);
            turnLog.add(0.0);
            startHeading = start.heading;
        }

        /** The true turn (rad) at time {@code sec}, between loops by straight lines. */
        double turnAt(double sec) {
            double i = Math.max(0.0, sec / DT);
            int i0 = Math.min((int) Math.floor(i), turnLog.size() - 1);
            int i1 = Math.min(i0 + 1, turnLog.size() - 1);
            double f = i - i0;
            return turnLog.get(i0) + (turnLog.get(i1) - turnLog.get(i0)) * Math.min(1.0, f);
        }

        double t() {
            return steps * DT;
        }

        /** One loop: the robot moves to {@code next}; odometry, IMU and camera are measured; the estimator updates. */
        void step(Pose2 next) {
            Pose2 before = truth;
            steps++;
            truth = next;
            truthLog.add(next);
            // The move in the robot's own frame (forward, left), measured at the middle heading.
            double dh = Angles.error(before.heading, next.heading);
            turnLog.add(turnLog.get(turnLog.size() - 1) + dh);
            double mid = before.heading + dh / 2.0;
            double dx = next.x - before.x;
            double dy = next.y - before.y;
            double df = dx * Math.cos(mid) + dy * Math.sin(mid);
            double dl = -dx * Math.sin(mid) + dy * Math.cos(mid);
            if (!odomStuck) {
                // The odometry adds the same move in ITS frame, with its errors.
                double oh = odom.heading + dh + Math.toRadians(pinpointDriftDegS) * DT;
                double om = odom.heading + Angles.error(odom.heading, oh) / 2.0;
                double k = 1.0 + wheelScaleError;
                odom = new Pose2(odom.x + k * (df * Math.cos(om) - dl * Math.sin(om)),
                        odom.y + k * (df * Math.sin(om) + dl * Math.cos(om)), oh);
            }
            double imuRead = startHeading + imuSign * (1.0 + imuScaleError) * turnAt(t() - imuLagSec);
            double imu = imuOn ? imuRead + imuZeroRad : Double.NaN;
            est.update(t(), odom, Math.hypot(dx, dy) / DT, dh / DT, imu, makeFrame());
        }

        /** Stands still for {@code sec} seconds. */
        void hold(double sec) {
            int n = (int) Math.round(sec / DT);
            for (int i = 0; i < n; i++) {
                step(truth);
            }
        }

        /** Drives with field velocity (in/s) and turn rate (deg/s) for {@code sec} seconds. */
        void drive(double vx, double vy, double omegaDegS, double sec) {
            int n = (int) Math.round(sec / DT);
            for (int i = 0; i < n; i++) {
                step(new Pose2(truth.x + vx * DT, truth.y + vy * DT, truth.heading + Math.toRadians(omegaDegS) * DT));
            }
        }

        /** Stands still until the camera has delivered {@code n} images with tags in total. */
        void holdUntilImages(int n) {
            int guard = 0;
            while (images < n) {
                step(truth);
                assertTrue("the camera should see tags here", ++guard < 1000);
            }
        }

        /** This loop's camera snapshot. */
        VisionFrame makeFrame() {
            boolean newFrame = cameraOn && steps % framePeriodLoops == 0;
            if (!newFrame) {
                return new VisionFrame(VisionFrame.Status.OK, false, 0.0, t(), Collections.<TagObservation>emptyList());
            }
            // The image shows the robot ageLoops loops ago.
            Pose2 capture = truthLog.get(Math.max(0, truthLog.size() - 1 - ageLoops));
            Pose2 from = wildFrom != null ? wildFrom : capture;
            wildFrom = null;
            List<TagObservation> tags = view(from, rng, noiseIn, noiseZIn, onlyTagId);
            if (!tags.isEmpty()) {
                images++;
            }
            return new VisionFrame(VisionFrame.Status.OK, true, ageLoops * DT, t(), tags);
        }

        double posErr() {
            return est.fieldPose().distanceTo(truth);
        }

        double headErrDeg() {
            return Math.toDegrees(Angles.distance(est.fieldHeading(), truth.heading));
        }
    }

    /**
     * The HIVE tags a camera on a robot at {@code from} sees (each alliance: its start-UP cell on the UP row, the other on the DOWN
     * row), with noise on forward, left and height. A tag is seen if it faces the camera and is inside the field of view.
     */
    private List<TagObservation> view(Pose2 from, Random rng, double noiseIn, double noiseZIn, int onlyTagId) {
        List<TagObservation> out = new ArrayList<TagObservation>();
        double camY = from.fieldY(BioBuzzConstants.Vision.CAMERA_FORWARD_IN, BioBuzzConstants.Vision.CAMERA_LEFT_IN);
        for (Alliance a : Alliance.values()) {
            for (Side s : Side.values()) {
                CellSpec cell = field.cell(a, s);
                boolean down = s != field.initialUpSide(a);
                double rowY = down ? cell.downTagRowY : cell.tagRowY;
                double z = down ? cell.downTagRowZ : cell.tagRowZ;
                // Tags face out of their side of the HIVE.
                if (s == Side.AUDIENCE ? camY >= rowY : camY <= rowY) {
                    continue;
                }
                for (int i = 0; i < cell.tagCount(); i++) {
                    int id = cell.baseTagId + i;
                    if (onlyTagId >= 0 && id != onlyTagId) {
                        continue;
                    }
                    double f = from.forwardOf(cell.tagFieldX(i), rowY);
                    double l = from.leftOf(cell.tagFieldX(i), rowY);
                    double[] tt = camera.txTyOf(f, l, z);
                    if (Math.abs(tt[0]) > HALF_FOV_X_DEG || Math.abs(tt[1]) > HALF_FOV_Y_DEG || camera.robotToCamera(f, l, z)[2] <= 0) {
                        continue;
                    }
                    double fn = f + noiseIn * rng.nextGaussian();
                    double ln = l + noiseIn * rng.nextGaussian();
                    double zn = z + noiseZIn * rng.nextGaussian();
                    double[] tn = camera.txTyOf(fn, ln, zn);
                    out.add(TagObservation.withPosition(id, tn[0], tn[1], 0.5, camera.azimuthOf(tn[0], tn[1]), fn, ln, zn));
                }
            }
        }
        return out;
    }

    /** A sim at P0 whose estimator has locked onto the camera and settled for a second. */
    private Sim lockedAtP0(long seed) {
        Sim sim = new Sim(P0, ODOM0, seed);
        sim.holdUntilImages(cfg.firstLockFrames);
        assertTrue(sim.est.poseKnown());
        sim.hold(1.0);
        return sim;
    }

    // =========================================================================================
    // (a) no start pose
    // =========================================================================================

    /**
     * Situation: no start pose; the odometry starts at (0, 0, 0) while the robot really faces -90 deg (odometry frame not field-true);
     * the camera sees 4 tags of the RED audience cell.
     * Expected: pose unknown for the first FIRST_LOCK_FRAMES - 1 images; known on image FIRST_LOCK_FRAMES, within 0.5 in and 1 deg;
     * source CAMERA. The odometry pose is untouched (still the wheels' own frame): the correction lives in T.
     */
    @Test
    public void noStartPoseTheCameraLocksAfterFirstLockFramesImages() {
        Sim sim = new Sim(P0, ODOM0, 1);
        assertFalse(sim.est.headingKnown());
        assertNull(sim.est.fieldPose());
        assertTrue(Double.isNaN(sim.est.fieldHeading()));
        assertSame(FieldPoseEstimator.Source.NONE, sim.est.source());
        assertTrue(sim.est.status(), sim.est.status().contains("UNKNOWN"));
        assertEquals(Double.POSITIVE_INFINITY, sim.est.secondsSinceCamera(sim.t()), 0.0);

        for (int n = 1; n < cfg.firstLockFrames; n++) {
            sim.holdUntilImages(n);
            assertFalse("image " + n, sim.est.headingKnown());
            assertFalse("image " + n, sim.est.poseKnown());
            assertEquals(4, sim.est.lastTagCount());
        }
        sim.holdUntilImages(cfg.firstLockFrames);
        assertTrue(sim.est.poseKnown());
        assertTrue(sim.est.cameraConfirmed());
        assertSame(FieldPoseEstimator.Source.CAMERA, sim.est.source());
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.5);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
        assertEquals(0.0, sim.est.secondsSinceCamera(sim.t()), 1e-9);

        // The odometry still reads its own frame: about 90 deg away from the field heading.
        assertEquals(0.0, sim.odom.heading, 1e-9);
        assertEquals(90.0, Math.toDegrees(Angles.distance(sim.odom.heading, sim.est.fieldHeading())), 1.0);
    }

    /**
     * Situation: after the lock, 4 s of Limelight-like noise (0.25 in on each tag) while standing still; 5 runs.
     * Expected: the smoothing keeps the typical (RMS) error under 0.4 in and 0.7 deg (one image alone is about 1.4 deg off, see
     * TagPoseSolverTest), and the worst under 1 in and 2 deg.
     */
    @Test
    public void realisticNoiseIsSmoothedAfterTheLock() {
        double worstPos = 0.0;
        double worstHead = 0.0;
        double sumSqPos = 0.0;
        double sumSqHead = 0.0;
        int n = 0;
        for (long seed = 20; seed < 25; seed++) {
            Sim sim = lockedAtP0(seed);
            sim.noiseIn = 0.25;
            for (int i = 0; i < 200; i++) {
                sim.hold(DT);
                double p = sim.posErr();
                double h = sim.headErrDeg();
                worstPos = Math.max(worstPos, p);
                worstHead = Math.max(worstHead, h);
                sumSqPos += p * p;
                sumSqHead += h * h;
                n++;
            }
        }
        String st = String.format("position RMS %.3f worst %.3f in; heading RMS %.3f worst %.3f deg",
                Math.sqrt(sumSqPos / n), worstPos, Math.sqrt(sumSqHead / n), worstHead);
        assertTrue(st, Math.sqrt(sumSqPos / n) < 0.4);
        assertTrue(st, Math.sqrt(sumSqHead / n) < 0.7);
        assertTrue(st, worstPos < 1.0);
        assertTrue(st, worstHead < 2.0);
    }

    // =========================================================================================
    // (b) a wrong (held-over) start pose
    // =========================================================================================

    /**
     * Situation: a start pose that is wrong: 20 in and 30 deg off; a pose held over from an earlier run (far side of the field,
     * turned 180 deg); and one only 2 in and 3 deg off. The camera sees 4 tags.
     * Expected: until image FIRST_LOCK_FRAMES the start pose is kept exactly (no jump on one image); on that image the camera takes
     * over, within 0.5 in and 1 deg, with no outlier gate against the start pose (that would need more images); source CAMERA.
     */
    @Test
    public void aWrongStartPoseIsReplacedByTheCameraAfterFirstLockFramesImages() {
        Pose2[] wrongStarts = {
                new Pose2(P0.x + 16.0, P0.y + 12.0, P0.heading + Math.toRadians(30.0)),
                new Pose2(P0.x + 60.0, P0.y + 90.0, P0.heading + Math.PI),
                new Pose2(P0.x - 2.0, P0.y, P0.heading - Math.toRadians(3.0)),
        };
        long seed = 10;
        for (Pose2 start : wrongStarts) {
            Sim sim = new Sim(P0, ODOM0, seed++);
            sim.est.seedStart(start, sim.odom);
            assertTrue(sim.est.poseKnown());
            assertFalse(sim.est.cameraConfirmed());
            assertSame(FieldPoseEstimator.Source.START_POSE, sim.est.source());
            assertEquals(0.0, sim.est.fieldPose().distanceTo(start), 1e-9);

            for (int n = 1; n < cfg.firstLockFrames; n++) {
                sim.holdUntilImages(n);
                assertEquals("start " + start + " image " + n, 0.0, sim.est.fieldPose().distanceTo(start), 1e-9);
                assertEquals(0.0, Angles.distance(sim.est.fieldHeading(), start.heading), 1e-9);
                assertSame(FieldPoseEstimator.Source.START_POSE, sim.est.source());
            }
            sim.holdUntilImages(cfg.firstLockFrames);
            assertSame(FieldPoseEstimator.Source.CAMERA, sim.est.source());
            assertTrue(sim.est.cameraConfirmed());
            assertTrue("start " + start + " error " + sim.posErr(), sim.posErr() < 0.5);
            assertTrue("start " + start + " error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
        }
    }

    // =========================================================================================
    // (c) a wrong driver heading
    // =========================================================================================

    /**
     * Situation: the driver sets the heading 180 deg wrong (View held with the robot facing the wrong way); no start pose.
     * Expected: the camera's heading is ignored for HEADING_OUTLIER_FRAMES - 1 images (still 180 off, position unknown); on image
     * HEADING_OUTLIER_FRAMES the camera's heading is taken (within 1.5 deg); the position follows FIRST_LOCK_FRAMES - 1 images later.
     */
    @Test
    public void aDriverHeading180WrongLosesToTheCamera() {
        Sim sim = new Sim(P0, ODOM0, 3);
        sim.cameraOn = false;
        sim.hold(0.2);
        sim.est.setHeading(P0.heading + Math.PI, sim.odom);
        assertTrue(sim.est.headingKnown());
        assertFalse(sim.est.positionKnown());
        assertNull(sim.est.fieldPose());
        assertSame(FieldPoseEstimator.Source.DRIVER_HEADING, sim.est.source());
        assertEquals(180.0, sim.headErrDeg(), 1e-6);

        sim.cameraOn = true;
        for (int n = 1; n < cfg.headingOutlierFrames; n++) {
            sim.holdUntilImages(n);
            assertEquals("image " + n, 180.0, sim.headErrDeg(), 1e-6);
            assertFalse(sim.est.positionKnown());
        }
        sim.holdUntilImages(cfg.headingOutlierFrames);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 1.5);
        assertSame(FieldPoseEstimator.Source.CAMERA, sim.est.source());

        sim.holdUntilImages(cfg.headingOutlierFrames + cfg.firstLockFrames - 2);
        assertFalse(sim.est.positionKnown());
        sim.holdUntilImages(cfg.headingOutlierFrames + cfg.firstLockFrames - 1);
        assertTrue(sim.est.poseKnown());
        assertTrue("error " + sim.posErr(), sim.posErr() < 1.0);
    }

    /**
     * Situation: the driver's heading is 8 deg off (inside the outlier gate).
     * Expected: the camera pulls it in smoothly (not all at once): after one image the error is between 4 and 7.9 deg; after 1 s
     * under 1 deg. The position locks on image FIRST_LOCK_FRAMES from the images' own headings, within 1.5 in.
     */
    @Test
    public void aSlightlyWrongDriverHeadingIsSmoothedIn() {
        Sim sim = new Sim(P0, ODOM0, 4);
        sim.cameraOn = false;
        sim.hold(0.2);
        sim.est.setHeading(P0.heading + Math.toRadians(8.0), sim.odom);
        sim.cameraOn = true;
        sim.holdUntilImages(1);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() > 4.0 && sim.headErrDeg() < 7.9);
        sim.holdUntilImages(cfg.firstLockFrames);
        assertTrue(sim.est.poseKnown());
        assertTrue("error " + sim.posErr(), sim.posErr() < 1.5);
        sim.hold(1.0);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.5);
    }

    /**
     * Situation: the AUTO hand-off says the robot faces 10 deg off its true heading; the camera then sees the HIVE for 2 s.
     * Expected: auto-aim's heading follows the camera (within 1 deg of the truth), but the drive heading for field-centric drive keeps
     * the hand-off heading exactly: an auto-shoot never turns the driver's "up".
     */
    @Test
    public void theCameraNeverChangesTheDriveHeading() {
        Sim sim = new Sim(P0, ODOM0, 21);
        Pose2 handOff = new Pose2(P0.x, P0.y, P0.heading + Math.toRadians(10.0));
        sim.est.seedStart(handOff, sim.odom);
        assertTrue(sim.est.driveHeadingKnown());
        sim.holdUntilImages(cfg.firstLockFrames);
        sim.hold(2.0);
        assertTrue("camera heading error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
        assertEquals(0.0, Angles.distance(sim.est.driveHeading(), handOff.heading), 1e-9);
    }

    /**
     * Situation: no start pose; the driver holds View 180 deg wrong; the camera then wins auto-aim's heading.
     * Expected: the drive heading stays what the driver set (the driver must hold View again); before any View hold it is unknown.
     */
    @Test
    public void theDriveHeadingIsWhatTheDriverSetEvenWhenTheCameraDisagrees() {
        Sim sim = new Sim(P0, ODOM0, 22);
        assertFalse(sim.est.driveHeadingKnown());
        assertTrue(Double.isNaN(sim.est.driveHeading()));
        sim.cameraOn = false;
        sim.hold(0.2);
        double set = P0.heading + Math.PI;
        sim.est.setHeading(set, sim.odom);
        sim.cameraOn = true;
        sim.holdUntilImages(cfg.headingOutlierFrames + cfg.firstLockFrames);
        assertTrue("camera heading error " + sim.headErrDeg(), sim.headErrDeg() < 1.5);
        assertEquals(0.0, Angles.distance(sim.est.driveHeading(), set), 1e-9);
    }

    // =========================================================================================
    // (d) wild images and outlier persistence
    // =========================================================================================

    /**
     * Situation: locked and settled; one image as if the robot stood 25 in to the side; later one image as if it faced 20 deg away.
     * Expected: both are ignored: the pose stays within 0.5 in and 1 deg.
     */
    @Test
    public void aSingleWildImageIsIgnored() {
        Sim sim = lockedAtP0(5);
        Pose2 before = sim.est.fieldPose();

        sim.wildFrom = new Pose2(P0.x + 25.0, P0.y, P0.heading);
        int seen = sim.images;
        sim.holdUntilImages(seen + 1);
        assertTrue(sim.est.status(), sim.est.status().contains("ignored"));
        assertTrue("moved " + sim.est.fieldPose().distanceTo(before), sim.est.fieldPose().distanceTo(before) < 0.5);
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.5);

        sim.hold(0.5);
        sim.wildFrom = P0.withHeading(P0.heading + Math.toRadians(20.0));
        seen = sim.images;
        sim.holdUntilImages(seen + 1);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.5);
        sim.hold(0.5);
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.5);
    }

    /**
     * Situation: locked; then wild images that do NOT agree with each other (20 deg left, 20 deg right, in turn), 12 of them.
     * Expected: never taken (outliers must agree with each other to win): heading within 1 deg throughout.
     */
    @Test
    public void wildImagesThatDisagreeWithEachOtherNeverWin() {
        Sim sim = lockedAtP0(6);
        double worst = 0.0;
        for (int k = 0; k < 12; k++) {
            sim.wildFrom = P0.withHeading(P0.heading + Math.toRadians(k % 2 == 0 ? 20.0 : -20.0));
            int seen = sim.images;
            sim.holdUntilImages(seen + 1);
            worst = Math.max(worst, sim.headErrDeg());
        }
        assertTrue("worst " + worst, worst < 1.0);
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.5);
    }

    /**
     * Situation: locked; the odometry stops tracking (a loose Pinpoint cable) while the robot is pushed 20 in; then the camera sees
     * the tags again.
     * Expected: the first POSITION_OUTLIER_FRAMES - 1 images are ignored (still about 20 in off); on image POSITION_OUTLIER_FRAMES the
     * camera's position is taken (within 1 in).
     */
    @Test
    public void agreeingOutliersWinAfterPositionOutlierFrames() {
        Sim sim = lockedAtP0(7);
        sim.odomStuck = true;
        sim.cameraOn = false;
        sim.drive(20.0, 0.0, 0.0, 1.0);
        sim.cameraOn = true;
        int seen = sim.images;
        for (int n = 1; n < cfg.positionOutlierFrames; n++) {
            sim.holdUntilImages(seen + n);
            assertTrue("image " + n + " error " + sim.posErr(), sim.posErr() > 19.0);
        }
        sim.holdUntilImages(seen + cfg.positionOutlierFrames);
        assertTrue("error " + sim.posErr(), sim.posErr() < 1.0);
    }

    // =========================================================================================
    // (e) a moving robot and old images
    // =========================================================================================

    /**
     * Situation: locked; the robot swings back and forth on a 36 in arc around the RED audience cell (up to 30 in/s and 48 deg/s),
     * camera still on the tags; every image is 0.1 s old.
     * Expected: no lag: the pose error stays under 0.5 in and 1 deg, its mean along the direction of travel is under 0.15 in,
     * while an estimate that ignored the image age would trail by the robot's move in 0.1 s (checked to be over 1.5 in on average).
     */
    @Test
    public void oldImagesOfAMovingRobotGiveNoLag() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        double r = 36.0;
        double amp = Math.toRadians(25.0);
        double period = 3.3;
        Pose2 start = arcPose(cell, r, Math.toRadians(-90.0));
        Sim sim = new Sim(start, ODOM0, 8);
        sim.ageLoops = 5;
        sim.wheelScaleError = 0.01;
        sim.holdUntilImages(cfg.firstLockFrames);
        sim.hold(1.0);

        double worstPos = 0.0;
        double worstHead = 0.0;
        double sumAlong = 0.0;
        double sumLag = 0.0;
        int n = 0;
        int loops = (int) Math.round(2.0 * period / DT);
        for (int i = 1; i <= loops; i++) {
            double phi = Math.toRadians(-90.0) + amp * Math.sin(2.0 * Math.PI * i * DT / period);
            Pose2 prev = sim.truth;
            sim.step(arcPose(cell, r, phi));
            double speed = sim.truth.distanceTo(prev) / DT;
            assertTrue(speed < cfg.cameraMaxSpeedInS);
            worstPos = Math.max(worstPos, sim.posErr());
            worstHead = Math.max(worstHead, sim.headErrDeg());
            if (speed > 1.0) {
                // Error along the direction of travel: negative = behind the robot.
                Pose2 est = sim.est.fieldPose();
                double ux = (sim.truth.x - prev.x) / (speed * DT);
                double uy = (sim.truth.y - prev.y) / (speed * DT);
                sumAlong += (est.x - sim.truth.x) * ux + (est.y - sim.truth.y) * uy;
                sumLag += sim.truth.distanceTo(sim.truthLog.get(sim.truthLog.size() - 1 - sim.ageLoops));
                n++;
            }
        }
        assertTrue("images used", sim.est.secondsSinceCamera(sim.t()) < 0.1);
        assertTrue("lag of an age-blind estimate " + sumLag / n, sumLag / n > 1.5);
        assertTrue("worst " + worstPos, worstPos < 0.5);
        assertTrue("worst " + worstHead, worstHead < 1.0);
        assertTrue("mean along " + sumAlong / n, Math.abs(sumAlong / n) < 0.15);
    }

    /** A pose on a circle of radius r around the cell's tag row middle, facing straight away from it (camera on the tags). */
    private static Pose2 arcPose(CellSpec cell, double r, double phi) {
        return new Pose2(cell.axisX + r * Math.cos(phi), cell.tagRowY + r * Math.sin(phi), phi);
    }

    // =========================================================================================
    // (f) tags lost, odometry carries the pose
    // =========================================================================================

    /**
     * Situation: locked; then the odometry drifts (wheels 5 % long, Pinpoint heading 1 deg/s) while the robot turns away from the
     * HIVE and drives about 90 in with no tag in view (west, north, east, south), then turns back to the tags 15 in east of where it was.
     * Expected: the pose stays known the whole time (odometry carries it) and the drift shows (over 1.5 in and 5 deg off); when the
     * tags are back it converges to within 0.75 in and 1 deg in 2 s.
     */
    @Test
    public void withoutTagsTheOdometryCarriesThePoseAndTheCameraPullsItBack() {
        Sim sim = lockedAtP0(9);
        sim.wheelScaleError = 0.05;
        sim.pinpointDriftDegS = 1.0;
        sim.drive(0.0, 0.0, 120.0, 1.5);
        sim.drive(-20.0, 0.0, 0.0, 1.25);
        sim.drive(0.0, 10.0, 0.0, 1.0);
        sim.drive(20.0, 0.0, 0.0, 2.0);
        sim.drive(0.0, -10.0, 0.0, 1.4);
        assertTrue(sim.est.poseKnown());
        assertTrue("seconds since camera " + sim.est.secondsSinceCamera(sim.t()), sim.est.secondsSinceCamera(sim.t()) > 5.0);
        sim.drive(0.0, 0.0, -120.0, 1.5);
        assertTrue(sim.est.poseKnown());
        double drift = sim.posErr();
        assertTrue("drift " + drift, drift > 1.5 && drift < 15.0);
        assertTrue("heading drift " + sim.headErrDeg(), sim.headErrDeg() > 5.0);

        sim.pinpointDriftDegS = 0.0;
        sim.hold(2.0);
        assertTrue("error " + sim.posErr(), sim.posErr() < 0.75);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
    }

    // =========================================================================================
    // (g) the gyro watchdog
    // =========================================================================================

    /**
     * Runs the gyro story with one heading-source setting: a correct start pose, camera off, hub IMU on. The robot spins a full turn
     * (gyros agree), then the Pinpoint heading drifts 10 deg in 1 s while standing, then drifts 10 deg more while the robot drives
     * 24 in along +x. Returns {heading error after the first drift (deg), position move across the drift (in), final heading error
     * (deg), final position error (in)}; {@code imu} false runs it without an IMU.
     */
    private double[] gyroStory(HeadingSource src, boolean imu, Sim[] out) {
        cfg.headingSource = src;
        Sim sim = new Sim(P0, ODOM0, 11);
        out[0] = sim;
        sim.cameraOn = false;
        sim.imuOn = imu;
        sim.est.seedStart(P0, sim.odom);
        sim.drive(0.0, 0.0, 90.0, 4.0);
        assertFalse("a full turn with both gyros agreeing", sim.est.gyrosDisagree());
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 0.01);

        Pose2 before = sim.est.fieldPose();
        sim.pinpointDriftDegS = 10.0;
        sim.hold(1.0);
        double headAfterDrift = sim.headErrDeg();
        double moved = sim.est.fieldPose().distanceTo(before);
        sim.drive(24.0, 0.0, 0.0, 1.0);
        return new double[]{headAfterDrift, moved, sim.headErrDeg(), sim.posErr()};
    }

    /**
     * Situation: AUTO (the shipped setting).
     * Expected: the gyros disagree, the heading follows the hub IMU (within 0.5 deg, the Pinpoint's error taken back), the position
     * never jumps (under 0.01 in while standing), and the 24 in drive goes the right way (within 0.5 in).
     */
    @Test
    public void autoSwitchesToTheHubImuWhenThePinpointDrifts() {
        Sim[] s = new Sim[1];
        double[] r = gyroStory(HeadingSource.AUTO, true, s);
        assertTrue(s[0].est.gyrosDisagree());
        assertEquals("hub IMU", s[0].est.usingGyro());
        assertTrue(s[0].est.status(), s[0].est.status().contains("hub IMU"));
        // The drive heading gets the same IMU corrections (no camera here, so it matches the field heading).
        assertEquals(0.0, Angles.distance(s[0].est.driveHeading(), s[0].est.fieldHeading()), 1e-9);
        assertTrue("heading after drift " + r[0], r[0] < 0.5);
        assertTrue("moved " + r[1], r[1] < 0.01);
        assertTrue("final heading " + r[2], r[2] < 0.5);
        assertTrue("final position " + r[3], r[3] < 0.5);
    }

    /**
     * Situation: AUTO, both gyros healthy: the IMU reads turns 1.5 % long and 15 ms late. The robot spins 360 deg in 2 s, then stands.
     * Expected: no disagreement (the limit grows with the turn, and fast spins are not compared): the Pinpoint stays in use, exact.
     */
    @Test
    public void healthyGyrosWithScaleErrorAndLagDoNotDisagree() {
        Sim sim = new Sim(P0, ODOM0, 21);
        sim.cameraOn = false;
        sim.imuOn = true;
        sim.imuScaleError = 0.015;
        sim.imuLagSec = 0.015;
        sim.est.seedStart(P0, sim.odom);
        sim.drive(0.0, 0.0, 180.0, 2.0);
        sim.hold(2.0);
        sim.drive(0.0, 0.0, -180.0, 2.0);
        sim.hold(2.0);
        assertFalse("gap " + sim.est.gyroDisagreeDeg(), sim.est.gyrosDisagree());
        assertEquals("Pinpoint", sim.est.usingGyro());
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 0.01);
    }

    /**
     * Situation: AUTO; the hub IMU turns the wrong way (HUB_USB_FACING set wrong). The robot turns 30 deg one way, then 60 deg back.
     * Expected: the gyros disagree, but the IMU is never followed: the Pinpoint heading stays exact and the screen names the mount.
     */
    @Test
    public void anImuTurningTheWrongWayIsNeverFollowed() {
        Sim sim = new Sim(P0, ODOM0, 22);
        sim.cameraOn = false;
        sim.imuOn = true;
        sim.imuSign = -1.0;
        sim.est.seedStart(P0, sim.odom);
        sim.drive(0.0, 0.0, 30.0, 1.0);
        assertTrue(sim.est.gyrosDisagree());
        assertEquals("Pinpoint", sim.est.usingGyro());
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 0.01);
        sim.drive(0.0, 0.0, -60.0, 1.0);
        sim.hold(1.0);
        assertEquals("Pinpoint", sim.est.usingGyro());
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 0.01);
        assertTrue(sim.est.status(), sim.est.status().contains("HUB_USB_FACING"));
    }

    /**
     * Situation: AUTO, locked on 2+ tags; then the camera sees only ONE tag while the Pinpoint drifts 10 deg/s, so the gyros disagree.
     * Expected: after the switch the heading is unchecked, so the 1-tag images wait for a camera heading (screen says so). When 2+
     * tags are back, the heading comes back within 1 deg and the position within 1 in.
     */
    @Test
    public void afterTheGyrosDisagreeOneTagWaitsForACameraHeading() {
        Sim sim = new Sim(P0, ODOM0, 23);
        sim.imuOn = true;
        sim.holdUntilImages(cfg.firstLockFrames);
        assertTrue(sim.est.poseKnown());
        sim.hold(1.0);
        sim.onlyTagId = field.cell(Alliance.RED, Side.AUDIENCE).baseTagId + 1;
        sim.pinpointDriftDegS = 10.0;
        sim.hold(1.5);
        sim.pinpointDriftDegS = 0.0;
        assertTrue(sim.est.gyrosDisagree());
        sim.holdUntilImages(sim.images + 10);
        assertTrue(sim.est.status(), sim.est.status().contains("one tag needs a camera-checked heading"));

        sim.onlyTagId = -1;
        sim.hold(3.0);
        assertTrue("heading " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
        assertTrue("error " + sim.posErr(), sim.posErr() < 1.0);
    }

    /**
     * Situation: PINPOINT (IMU only watched), and AUTO with no IMU (NaN).
     * Expected: PINPOINT says the gyros disagree but keeps the Pinpoint: heading about 20 deg off and the drive ends over 3 in off.
     * Without an IMU nothing is compared: no disagreement, "Pinpoint", same errors.
     */
    @Test
    public void pinpointOnlyOrNoImuKeepsThePinpointHeading() {
        Sim[] s = new Sim[1];
        double[] r = gyroStory(HeadingSource.PINPOINT, true, s);
        assertTrue(s[0].est.gyrosDisagree());
        assertEquals("Pinpoint", s[0].est.usingGyro());
        assertEquals(10.0, r[0], 0.5);
        assertEquals(20.0, r[2], 0.5);
        assertTrue("final position " + r[3], r[3] > 3.0);

        cfg = FieldPoseEstimator.Config.fromConstants();
        r = gyroStory(HeadingSource.AUTO, false, s);
        assertFalse(s[0].est.gyrosDisagree());
        assertTrue(Double.isNaN(s[0].est.gyroDisagreeDeg()));
        assertEquals("Pinpoint", s[0].est.usingGyro());
        assertEquals(20.0, r[2], 0.5);
    }

    /**
     * Situation: AUTO, the gyros agree (the heading follows the Pinpoint). BioBuzzRobot skips the IMU read for 3 s (auto-aim aligns or
     * feeds: NaN every loop) while the robot turns 30 deg, then reads it again; later the Pinpoint drifts 10 deg/s.
     * Expected: during the gap the Pinpoint carries the heading; when the IMU is back nothing jumps; the gyro comparison starts over
     * and still trips on the drift, and the heading then follows the IMU, within 0.5 deg.
     */
    @Test
    public void skipBeforeTheWatchdogTripsIsHarmless() {
        cfg.headingSource = HeadingSource.AUTO;
        Sim sim = new Sim(P0, ODOM0, 11);
        sim.cameraOn = false;
        sim.imuOn = true;
        sim.est.seedStart(P0, sim.odom);
        sim.drive(0.0, 0.0, 90.0, 4.0);
        assertFalse("a full turn with both gyros agreeing", sim.est.gyrosDisagree());
        sim.imuOn = false;
        sim.drive(0.0, 0.0, 10.0, 3.0);
        assertEquals("no IMU this loop: the Pinpoint", "Pinpoint", sim.est.usingGyro());
        assertTrue("heading during the gap " + sim.headErrDeg(), sim.headErrDeg() < 0.5);
        Pose2 before = sim.est.fieldPose();
        sim.imuOn = true;
        sim.hold(0.04);
        assertTrue("no jump when the IMU is back: " + sim.est.fieldPose().distanceTo(before), sim.est.fieldPose().distanceTo(before) < 0.01);
        sim.pinpointDriftDegS = 10.0;
        sim.hold(2.0);
        assertTrue("the comparison started over and still trips", sim.est.gyrosDisagree());
        assertEquals("hub IMU", sim.est.usingGyro());
        assertTrue("heading after the drift " + sim.headErrDeg(), sim.headErrDeg() < 0.5);
    }

    /**
     * Situation: AUTO after the gyros disagreed (the heading follows the hub IMU), then a 3 s volley while the Pinpoint keeps drifting
     * 10 deg/s and the robot turns 30 deg. The IMU is read as BioBuzzRobot does: skipped only while the gyros have NOT disagreed.
     * Expected: the IMU is read every loop of the volley and the heading stays within 0.5 deg (a skip here would leave it 30 deg off).
     */
    @Test
    public void afterTheGyrosDisagreeTheVolleyStillReadsTheImu() {
        Sim[] s = new Sim[1];
        gyroStory(HeadingSource.AUTO, true, s);
        Sim sim = s[0];
        assertTrue(sim.est.gyrosDisagree());
        sim.pinpointDriftDegS = 10.0;
        for (int i = 0; i < 150; i++) {
            sim.imuOn = sim.est.needsImuEveryLoop();   // BioBuzzRobot.skipImuRead during ALIGN / FEED
            sim.drive(0.0, 0.0, 10.0, 0.02);
        }
        assertTrue("the IMU was read: still tripped", sim.est.gyrosDisagree());
        assertEquals("hub IMU", sim.est.usingGyro());
        assertTrue("heading right after the volley " + sim.headErrDeg(), sim.headErrDeg() < 0.5);
    }

    /**
     * Situation (bug from the review): HUB_IMU chosen, the gyros agree so far, then a 3 s volley while the Pinpoint drifts 1.5 deg/s
     * (too slow to trip the watchdog) and the robot turns 30 deg. The IMU is read as BioBuzzRobot does during ALIGN / FEED.
     * Expected: HUB_IMU means the IMU is read every loop, so the heading stays within 0.5 deg (a skip would leave the drift in it).
     */
    @Test
    public void hubImuStillReadsTheImuDuringAVolley() {
        cfg.headingSource = HeadingSource.HUB_IMU;
        Sim sim = new Sim(P0, ODOM0, 11);
        sim.cameraOn = false;
        sim.imuOn = true;
        sim.est.seedStart(P0, sim.odom);
        sim.drive(0.0, 0.0, 90.0, 4.0);
        assertFalse("the gyros agree so far", sim.est.gyrosDisagree());
        assertTrue("HUB_IMU needs the IMU every loop", sim.est.needsImuEveryLoop());
        sim.pinpointDriftDegS = 1.5;
        for (int i = 0; i < 150; i++) {
            sim.imuOn = sim.est.needsImuEveryLoop();   // BioBuzzRobot.skipImuRead during ALIGN / FEED
            sim.drive(0.0, 0.0, 10.0, 0.02);
        }
        assertEquals("hub IMU", sim.est.usingGyro());
        assertTrue("heading right after the volley " + sim.headErrDeg(), sim.headErrDeg() < 0.5);
    }

    /** Situation: AUTO or PINPOINT before any disagreement. Expected: the IMU read may be skipped while aiming. */
    @Test
    public void autoAndPinpointMaySkipTheImuBeforeADisagreement() {
        for (HeadingSource src : new HeadingSource[] {HeadingSource.AUTO, HeadingSource.PINPOINT}) {
            cfg.headingSource = src;
            FieldPoseEstimator est = new FieldPoseEstimator(field, null, cfg);
            assertFalse(src.name(), est.needsImuEveryLoop());
        }
    }

    /**
     * Situation: HUB_IMU.
     * Expected: the heading follows the IMU from the start (the Pinpoint drift never shows), position within 0.5 in.
     */
    @Test
    public void hubImuFollowsTheImuAllTheTime() {
        Sim[] s = new Sim[1];
        double[] r = gyroStory(HeadingSource.HUB_IMU, true, s);
        assertEquals("hub IMU", s[0].est.usingGyro());
        assertTrue("heading after drift " + r[0], r[0] < 0.01);
        assertTrue("moved " + r[1], r[1] < 0.01);
        assertTrue("final heading " + r[2], r[2] < 0.01);
        assertTrue("final position " + r[3], r[3] < 0.5);
    }

    // =========================================================================================
    // (h) odometry <-> field
    // =========================================================================================

    /**
     * Situation: a start pose sets T; random field poses and odometry poses are converted both ways.
     * Expected: toOdom(toField(p)) == p and toField(toOdom(f)) == f; fieldPose() == toField(the newest odometry pose);
     * before any heading both give null; with a heading but no position, toOdom works but fieldPose() is null.
     */
    @Test
    public void toOdomAndToFieldUndoEachOther() {
        FieldPoseEstimator est = new FieldPoseEstimator(field, null, cfg);
        Pose2 odomNow = Pose2.ofDegrees(-12.0, 7.0, -20.0);
        assertNull(est.toField(odomNow));
        assertNull(est.toOdom(P0));

        est.setHeading(Math.toRadians(45.0), odomNow);
        assertNotNull(est.toOdom(P0));
        assertNull(est.fieldPose());
        assertEquals(45.0, Math.toDegrees(est.fieldHeading()), 1e-9);

        est.seedStart(Pose2.ofDegrees(30.0, 100.0, 135.0), odomNow);
        Random rng = new Random(12);
        for (int i = 0; i < 200; i++) {
            Pose2 p = new Pose2(rng.nextDouble() * 300.0 - 150.0, rng.nextDouble() * 300.0 - 150.0, rng.nextDouble() * 10.0);
            Pose2 a = est.toOdom(est.toField(p));
            Pose2 b = est.toField(est.toOdom(p));
            for (Pose2 q : new Pose2[]{a, b}) {
                assertEquals(p.x, q.x, 1e-9);
                assertEquals(p.y, q.y, 1e-9);
                assertEquals(0.0, Angles.distance(p.heading, q.heading), 1e-9);
            }
        }
        Pose2 f = est.fieldPose();
        Pose2 g = est.toField(odomNow);
        assertEquals(0.0, f.distanceTo(g), 1e-9);
        assertEquals(0.0, f.distanceTo(Pose2.ofDegrees(30.0, 100.0, 135.0)), 1e-9);
        double[] t = est.correction();
        assertEquals(3, t.length);
        assertEquals(Math.toRadians(155.0), t[2], 1e-9);
    }

    // =========================================================================================
    // (i) one tag and no heading
    // =========================================================================================

    /**
     * Situation: the camera only ever sees ONE tag; first nobody gave a heading, then the driver sets the TRUE heading.
     * Expected: the pose stays unknown both times: one tag needs a heading the camera checked (a driver heading may be half a turn
     * wrong, which one tag cannot tell), and the screen says to show it 2+ tags.
     */
    @Test
    public void oneTagAndNoHeadingKeepsThePoseUnknown() {
        Sim sim = new Sim(P0, ODOM0, 13);
        sim.onlyTagId = field.cell(Alliance.RED, Side.AUDIENCE).baseTagId + 1;
        sim.holdUntilImages(40);
        assertFalse(sim.est.headingKnown());
        assertFalse(sim.est.poseKnown());
        assertNull(sim.est.fieldPose());
        assertTrue(sim.est.status(), sim.est.status().contains("UNKNOWN"));

        sim.est.setHeading(P0.heading, sim.odom);
        sim.holdUntilImages(80);
        assertFalse(sim.est.positionKnown());
        assertFalse(sim.est.cameraConfirmed());
        assertTrue(sim.est.status(), sim.est.status().contains("2+ tags"));
    }

    /**
     * Situation: a start pose 30 deg and 10 in wrong, and the camera only ever sees ONE tag.
     * Expected: one tag cannot check a heading, so it never "confirms" the start pose: after 40 images the start pose is still used
     * unchanged (source START_POSE, not camera-confirmed). Locking it would have placed the robot by the wrong start heading.
     */
    @Test
    public void oneTagCannotConfirmAStartPose() {
        Sim sim = new Sim(P0, ODOM0, 16);
        sim.onlyTagId = field.cell(Alliance.RED, Side.AUDIENCE).baseTagId + 2;
        Pose2 start = new Pose2(P0.x + 10.0, P0.y, P0.heading + Math.toRadians(30.0));
        sim.est.seedStart(start, sim.odom);
        sim.holdUntilImages(40);
        assertSame(FieldPoseEstimator.Source.START_POSE, sim.est.source());
        assertFalse(sim.est.cameraConfirmed());
        assertEquals(0.0, sim.est.fieldPose().distanceTo(start), 1e-9);
        assertTrue(sim.est.status(), sim.est.status().contains("2+ tags"));
    }

    /**
     * Situation: the driver holds View with the robot facing the wrong way (heading 180 deg off) and the camera only ever sees ONE tag.
     * Expected: the one-tag fix would mirror the robot through the tag, behind the HIVE, so it is thrown away: after 40 images the
     * position is still unknown and not camera-confirmed (only 2+ tags of a cell can correct a heading).
     */
    @Test
    public void aHeading180WrongWithOneTagNeverLocksTheMirroredPose() {
        Sim sim = new Sim(P0, ODOM0, 17);
        sim.onlyTagId = field.cell(Alliance.RED, Side.AUDIENCE).baseTagId + 1;
        sim.est.setHeading(P0.heading + Math.PI, sim.odom);
        sim.holdUntilImages(40);
        assertFalse(sim.est.positionKnown());
        assertFalse(sim.est.cameraConfirmed());
        assertNull(sim.est.fieldPose());
    }

    /**
     * Situation: the pose is locked on the camera, then the driver sets a heading 180 deg wrong, and the camera sees only ONE tag.
     * Expected: the mirrored one-tag fix never replaces the good position: after 40 more images it is still within 1 in of the truth.
     */
    @Test
    public void aLockedPoseSurvivesAWrongViewHoldAndOneTagImages() {
        Sim sim = lockedAtP0(18);
        sim.est.setHeading(P0.heading + Math.PI, sim.odom);
        sim.onlyTagId = field.cell(Alliance.RED, Side.AUDIENCE).baseTagId + 2;
        sim.holdUntilImages(sim.images + 40);
        assertTrue(sim.est.positionKnown());
        assertTrue("error " + sim.posErr(), sim.posErr() < 1.0);
    }

    /**
     * Situation: the pose is locked on 2+ tags (the camera checked the heading); then the camera sees only ONE tag while the wheels
     * read 30 % long and the robot drives 8 in sideways (the odometry alone would be 2.4 in off).
     * Expected: the single-tag images are still used (one tag per image, camera time fresh) and keep the position within 1 in.
     */
    @Test
    public void oneTagStillCorrectsThePositionAfterACameraCheckedHeading() {
        Sim sim = lockedAtP0(19);
        sim.onlyTagId = field.cell(Alliance.RED, Side.AUDIENCE).baseTagId + 1;
        sim.wheelScaleError = 0.3;
        sim.drive(2.0, 0.0, 0.0, 4.0);
        sim.hold(1.0);
        assertEquals(1, sim.est.lastTagCount());
        assertTrue("camera age " + sim.est.secondsSinceCamera(sim.t()), sim.est.secondsSinceCamera(sim.t()) < 0.2);
        assertTrue("error " + sim.posErr(), sim.posErr() < 1.0);
    }

    // =========================================================================================
    // Heading changes turn T about the robot
    // =========================================================================================

    /**
     * Situation: locked; the driver sets a heading 30 deg wrong; the camera then wins it back after HEADING_OUTLIER_FRAMES images.
     * Expected: the driver's heading change does not move the position at all; across the whole story the position never moves
     * more than 0.3 in in one loop, while the heading jumps 30 deg twice; it ends within 1 deg.
     */
    @Test
    public void headingChangesNeverMoveThePosition() {
        Sim sim = lockedAtP0(14);
        Pose2 before = sim.est.fieldPose();
        sim.est.setHeading(P0.heading + Math.toRadians(30.0), sim.odom);
        assertEquals(0.0, sim.est.fieldPose().distanceTo(before), 1e-9);
        assertEquals(30.0, sim.headErrDeg(), 1e-6);

        double worstStep = 0.0;
        double worstErr = 0.0;
        Pose2 last = sim.est.fieldPose();
        int seen = sim.images;
        while (sim.images < seen + cfg.headingOutlierFrames + 5) {
            sim.hold(DT);
            Pose2 now = sim.est.fieldPose();
            worstStep = Math.max(worstStep, now.distanceTo(last));
            worstErr = Math.max(worstErr, sim.posErr());
            last = now;
        }
        assertTrue("worst step " + worstStep, worstStep < 0.3);
        assertTrue("worst error " + worstErr, worstErr < 0.5);
        assertTrue("error " + sim.headErrDeg(), sim.headErrDeg() < 1.0);
    }

    // =========================================================================================
    // When images are not used
    // =========================================================================================

    /**
     * Situation: a standing robot with 4 tags in view; images arrive marked as moving fast (50 in/s), turning fast (2 rad/s),
     * speed unknown (NaN), camera status STALLED, not new, 1.5 s old, or with no tags; 10 of each.
     * Expected: none of them is used (pose stays unknown); then FIRST_LOCK_FRAMES good images lock it.
     */
    @Test
    public void imagesAreUsedOnlyWhenNewFreshAndTheRobotIsSlow() {
        FieldPoseEstimator est = new FieldPoseEstimator(field, new TagPoseSolver(field, TagPoseSolver.Config.fromConstants()), cfg);
        Random rng = new Random(15);
        Pose2 odom = Pose2.ofDegrees(5.0, -3.0, 12.0);
        double t = 0.0;
        for (int i = 0; i < 10; i++) {
            List<TagObservation> tags = view(P0, rng, 0.1, 0.3, -1);
            assertTrue("tags in view: " + tags.size(), tags.size() >= 4);
            VisionFrame ok = new VisionFrame(VisionFrame.Status.OK, true, 0.05, t, tags);
            est.update(t += DT, odom, 50.0, 0.0, Double.NaN, ok);
            est.update(t += DT, odom, 0.0, 2.0, Double.NaN, ok);
            est.update(t += DT, odom, 0.0, -2.0, Double.NaN, ok);
            est.update(t += DT, odom, Double.NaN, 0.0, Double.NaN, ok);
            est.update(t += DT, odom, 0.0, Double.NaN, Double.NaN, ok);
            est.update(t += DT, odom, 0.0, 0.0, Double.NaN, new VisionFrame(VisionFrame.Status.STALLED, true, 0.05, t, tags));
            est.update(t += DT, odom, 0.0, 0.0, Double.NaN, new VisionFrame(VisionFrame.Status.OK, false, 0.05, t, tags));
            est.update(t += DT, odom, 0.0, 0.0, Double.NaN, new VisionFrame(VisionFrame.Status.OK, true, 1.5, t, tags));
            est.update(t += DT, odom, 0.0, 0.0, Double.NaN, new VisionFrame(VisionFrame.Status.OK, true, Double.NaN, t, tags));
            est.update(t += DT, odom, 0.0, 0.0, Double.NaN,
                    new VisionFrame(VisionFrame.Status.OK, true, 0.05, t, Collections.<TagObservation>emptyList()));
            est.update(t += DT, odom, 0.0, 0.0, Double.NaN, null);
            est.update(t += DT, null, 0.0, 0.0, Double.NaN, ok);
            est.update(t += DT, new Pose2(Double.NaN, 0.0, 0.0), 0.0, 0.0, Double.NaN, ok);
        }
        assertFalse(est.headingKnown());
        assertEquals(Double.POSITIVE_INFINITY, est.secondsSinceCamera(t), 0.0);

        for (int i = 0; i < cfg.firstLockFrames; i++) {
            t += DT;
            VisionFrame good = new VisionFrame(VisionFrame.Status.OK, true, 0.05, t, view(P0, rng, 0.1, 0.3, -1));
            est.update(t, odom, 0.0, 0.0, Double.NaN, good);
        }
        assertTrue(est.poseKnown());
        assertTrue("error " + est.fieldPose().distanceTo(P0), est.fieldPose().distanceTo(P0) < 0.5);
    }

    /** Situation: the shipped settings. Expected: they come from AutoAimSettings.Positioning unchanged. */
    @Test
    public void theConfigComesFromTheConstants() {
        assertSame(AutoAimSettings.Positioning.HEADING_SOURCE, cfg.headingSource);
        assertEquals(AutoAimSettings.Positioning.IMU_DISAGREE_DEG, cfg.imuDisagreeDeg, 0.0);
        assertEquals(AutoAimSettings.Positioning.IMU_DISAGREE_PCT, cfg.imuDisagreePct, 0.0);
        assertEquals(AutoAimSettings.Positioning.IMU_WINDOW_SEC, cfg.imuWindowSec, 0.0);
        assertEquals(AutoAimSettings.Positioning.HISTORY_SEC, cfg.historySec, 0.0);
        assertEquals(AutoAimSettings.Positioning.CAMERA_MAX_OMEGA_DEG_S, cfg.cameraMaxOmegaDegS, 0.0);
        assertEquals(AutoAimSettings.Positioning.CAMERA_MAX_SPEED_IN_S, cfg.cameraMaxSpeedInS, 0.0);
        assertEquals(AutoAimSettings.Positioning.HEADING_FILTER_ALPHA, cfg.headingFilterAlpha, 0.0);
        assertEquals(AutoAimSettings.Positioning.HEADING_OUTLIER_DEG, cfg.headingOutlierDeg, 0.0);
        assertEquals(AutoAimSettings.Positioning.HEADING_OUTLIER_FRAMES, cfg.headingOutlierFrames);
        assertEquals(AutoAimSettings.Positioning.POSITION_FILTER_ALPHA, cfg.positionFilterAlpha, 0.0);
        assertEquals(AutoAimSettings.Positioning.POSITION_OUTLIER_IN, cfg.positionOutlierIn, 0.0);
        assertEquals(AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES, cfg.positionOutlierFrames);
        assertEquals(AutoAimSettings.Positioning.FIRST_LOCK_FRAMES, cfg.firstLockFrames);
        assertEquals(AutoAimSettings.Positioning.FIRST_LOCK_AGREE_IN, cfg.firstLockAgreeIn, 0.0);
        assertEquals(AutoAimSettings.Positioning.FIRST_LOCK_AGREE_DEG, cfg.firstLockAgreeDeg, 0.0);
    }
}
