package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShootWorld;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotGeometry;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.junit.Test;

/**
 * BioBuzzRobot's loop in a simulation, end to end: the odometry counts in its OWN frame (not the field's), the estimator finds the
 * field pose from the camera, auto-aim plans in the field frame, and its targets are turned into odometry targets that the drive
 * carries out. A mistake in any frame shows up as the robot driving to the wrong place, which these tests would catch.
 */
public class TeleOpPositioningSimTest {
    private static final AutoShootController.State APPROACH = AutoShootController.State.APPROACH;
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;
    /** Final range must be this close (in) to the arc, from the TRUE pose. */
    private static final double RANGE_TOL_IN = 2.5;

    /** One simulated BioBuzzRobot: ShootWorld is the real world; the loop below is the OpMode's. */
    private static final class Robot {
        final ShootWorld s;
        final FieldPoseEstimator est = new FieldPoseEstimator(new FieldModel(), null, FieldPoseEstimator.Config.fromConstants());
        final OdomTargets targets = OdomTargets.fromConstants();
        // The real odometry-to-field transform {tx, ty, theta}: what the Pinpoint's frame really is on the field.
        final double[] trueT;
        // The camera is pointed at nothing (no tags) while false.
        boolean cameraSees = true;
        int replans;
        String firstClip;
        // Farthest (in) the real robot got from watchFrom since it was set (null = not watching).
        Pose2 watchFrom;
        double maxMoveIn;
        // The last odometry route the drive got, and the same route in the true field frame (kept while unchanged).
        private List<double[]> odomRoute;
        private List<double[]> trueRoute;
        // The last route checked against the walls (each new one is checked once).
        private List<double[]> checkedRoute;

        /**
         * Robot really at {@code truth} (alliance frame), odometry set to {@code odomStart} at PLAY, optional start pose
         * {@code seed} given to the estimator (null = NONE). Runs one loop with the button up, as at PLAY.
         */
        Robot(Alliance alliance, Pose2 truth, Pose2 odomStart, Pose2 seed) {
            s = new ShootWorld(alliance, truth, false);
            s.ctrlCfg.fused = true;
            s.ctrlCfg.cameraOnly = false;
            s.ctrlCfg.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
            s.ctrlCfg.servoLeashMoveIn = Double.POSITIVE_INFINITY;
            s.ctrlCfg.visionTrim = false;      // as BioBuzzRobot: the camera servo owns the aim
            ScoringPlanner.Config arc = ScoringPlanner.Config.scoringArc(s.table);
            s.plannerCfg.rangeMinIn = arc.rangeMinIn;
            s.plannerCfg.rangeMaxIn = arc.rangeMaxIn;
            s.plannerCfg.rangeStepIn = arc.rangeStepIn;
            s.plannerCfg.rangeCostPerIn = arc.rangeCostPerIn;
            s.plannerCfg.preferredRangeIn = arc.preferredRangeIn;
            s.plannerCfg.coneHalfAngleDeg = arc.coneHalfAngleDeg;
            s.plannerCfg.azimuthCostPerDeg = arc.azimuthCostPerDeg;
            double th = Angles.normalize(truth.heading - odomStart.heading);
            double c = Math.cos(th);
            double sn = Math.sin(th);
            trueT = new double[]{truth.x - (c * odomStart.x - sn * odomStart.y), truth.y - (sn * odomStart.x + c * odomStart.y), th};
            if (seed != null) {
                est.seedStart(seed, odomStart);
            }
            step();
        }

        /** What the Pinpoint reads: the true pose in its own frame (no drift). */
        Pose2 odom() {
            return OdomTargets.toOdom(s.pose(), trueT);
        }

        /** One 20 ms loop, in BioBuzzRobot's order. */
        void step() {
            s.t += ShootWorld.DT;
            s.landBalls();
            VisionFrame raw = s.makeFrame();
            // The image shows the pose of raw.ageSec ago (camera delay); the estimator matches it to the odometry of that age.
            VisionFrame frame = new VisionFrame(raw.status, raw.newFrame, raw.ageSec, raw.nowSec,
                    cameraSees ? raw.tags : Collections.<TagObservation>emptyList());
            Pose2 odom = odom();
            est.update(s.t, odom, Math.hypot(s.vx, s.vy), s.omega, Double.NaN, frame);
            boolean known = est.poseKnown();
            Pose2 fieldPose = known ? est.fieldPose() : null;
            Pose2 pose = known ? fieldPose : odom;
            double heading = est.headingKnown() ? est.fieldHeading() : odom.heading;
            if (!known) {
                targets.reset();
            }
            List<ClusterView> views = s.analyzer.analyze(s.alliance, heading, frame.tags);
            s.tracker.updateNoTipGuess(s.t, frame, views);
            if (known && targets.routeShifted(est.correction())) {
                s.controller.replan();
                replans++;
            }
            AutoShootController.Inputs in = new AutoShootController.Inputs();
            in.nowSec = s.t;
            in.shootHeld = s.held;
            in.pose = pose;
            in.speedInS = Math.hypot(s.vx, s.vy);
            in.omegaRadS = s.omega;
            in.poseTrusted = known;
            in.flywheelTps = s.flyV;
            in.frame = frame;
            in.views = views;
            in.stickMagnitude = s.stick;
            in.odomHeadingRad = odom.heading;     // as BioBuzzRobot: plain odometry heading for the camera delay fix
            Pose2 before = s.pose();
            AutoShootController.Outputs out = s.controller.update(in);
            s.last = out;
            s.visited.add(out.state);
            AutoShootController.Outputs cmd = known ? targets.convert(out, est.correction()) : out;
            AutoShootController.Outputs real = toTruth(cmd);
            checkRoute(before, real);
            s.applyDrive(real);
            s.applyFlywheelAndFeeder(out);
            checkObstacles();
            if (watchFrom != null) {
                maxMoveIn = Math.max(maxMoveIn, s.pose().distanceTo(watchFrom));
            }
        }

        /** What the drive really does with an odometry command: the same targets in the true field frame. */
        AutoShootController.Outputs toTruth(AutoShootController.Outputs cmd) {
            AutoShootController.Outputs o = new AutoShootController.Outputs();
            o.driveMode = cmd.driveMode;
            o.cmdForward = cmd.cmdForward;
            o.cmdStrafe = cmd.cmdStrafe;
            o.cmdTurn = cmd.cmdTurn;
            o.turnHoldIn = cmd.turnHoldIn;
            o.turnSettleIn = cmd.turnSettleIn;
            if (cmd.holdPose != null) {
                o.holdPose = field(cmd.holdPose);
            }
            if (cmd.waypoints != odomRoute) {
                odomRoute = cmd.waypoints;
                trueRoute = new ArrayList<double[]>();
                for (double[] p : cmd.waypoints) {
                    Pose2 f = field(new Pose2(p[0], p[1], 0.0));
                    trueRoute.add(new double[]{f.x, f.y});
                }
            }
            o.waypoints = trueRoute;
            return o;
        }

        /** An odometry pose on the real field. */
        Pose2 field(Pose2 odom) {
            double c = Math.cos(trueT[2]);
            double sn = Math.sin(trueT[2]);
            return new Pose2(c * odom.x - sn * odom.y + trueT[0], sn * odom.x + c * odom.y + trueT[1], odom.heading + trueT[2]);
        }

        /** Each NEW route, walked the way the drive follows it (turn window included), must clear the walls, HIVE and FLOWERS. */
        void checkRoute(Pose2 from, AutoShootController.Outputs real) {
            if (real.driveMode != AutoShootController.DriveMode.FOLLOW || real.waypoints == checkedRoute || real.waypoints.isEmpty()) {
                return;
            }
            checkedRoute = real.waypoints;
            HeadingProfile route = HeadingProfile.build(from, real.waypoints, real.holdPose.heading, real.turnHoldIn, real.turnSettleIn);
            String clip = BruteForceFootprint.firstClip(route, s.plannerCfg.robot, s.field.fieldRect(), s.field.hardObstacles(),
                    AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN);
            if (firstClip == null && clip != null) {
                firstClip = "route from " + from + " " + clip;
            }
        }

        /** No part of the real robot may be in the HIVE frame or a FLOWER plate, ever. */
        void checkObstacles() {
            for (Rect o : s.field.hardObstacles()) {
                if (firstClip == null && BruteForceFootprint.overlaps(s.pose(), s.plannerCfg.robot, o,
                        AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN)) {
                    firstClip = String.format("t=%.2f s at %s: obstacle %s", s.t, s.pose(), o);
                }
            }
        }

        /** Runs up to {@code seconds}, stopping at DONE or FAULT when {@code untilEnd}. */
        void run(double seconds, boolean untilEnd) {
            double end = s.t + seconds;
            while (s.t < end) {
                step();
                if (untilEnd && (s.controller.state() == DONE || s.controller.state() == FAULT)) {
                    return;
                }
            }
        }

        /** Runs until auto-aim is in {@code state} (at most {@code maxSec} s). */
        void runUntil(AutoShootController.State state, double maxSec) {
            double end = s.t + maxSec;
            while (s.t < end && s.controller.state() != state) {
                step();
            }
        }

        /** The driver drives the robot somewhere else by hand (the odometry follows the real robot). */
        void moveTo(Pose2 truth) {
            s.x = truth.x;
            s.y = truth.y;
            s.heading = truth.heading;
            s.vx = 0.0;
            s.vy = 0.0;
            s.omega = 0.0;
            s.teleported();
            step();
        }

        /** The estimate's position error (in) against the truth; +inf if not known. */
        double errorIn() {
            return est.poseKnown() ? est.fieldPose().distanceTo(s.pose()) : Double.POSITIVE_INFINITY;
        }

        double headingErrorDeg() {
            return Math.toDegrees(Angles.distance(est.fieldHeading(), s.heading));
        }

        /** Range (in) from the ball exit to the UP cell's aim point, from the TRUE pose. */
        double trueRange() {
            CellSpec cell = s.field.cell(s.alliance, s.trueUp);
            return ShotGeometry.rangeTo(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn, cell.originX, cell.originY);
        }
    }

    /** A RED pose as given, or its half-turn image for BLUE. */
    private static Pose2 forAlliance(Alliance a, Pose2 red) {
        return a.fromRed(red, FieldGeometry.SIZE_IN);
    }

    /** "Away from the driver" for the alliance (what BioBuzzRobot gives odometry at PLAY without a start pose). */
    private static double away(Alliance a) {
        return Angles.normalize(Math.toRadians(BioBuzzConstants.Driving.FIELD_CENTRIC_FORWARD_DEG) + (a == Alliance.BLUE ? Math.PI : 0.0));
    }

    /** RED x of the UP cell's axis at match start. */
    private static double redAxisX() {
        return new FieldModel().cell(Alliance.RED, Side.AUDIENCE).axisX;
    }

    /** RED: near the anchor, back to the HIVE: the camera sees the UP cell. */
    private static Pose2 seesTheCell() {
        return Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 5.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
    }

    /** RED, scoring side, front to the HIVE: the camera looks at the audience wall. */
    private static Pose2 facingTheHive() {
        return Pose2.ofDegrees(redAxisX() + 20.0, 30.0, 90.0);
    }

    /** The final range is anywhere on the arc's range band (the planner may stand closer or farther than the anchor). */
    private static void assertInArc(String what, ShootWorld s, double range) {
        assertTrue(what + " " + range + " in, band " + s.plannerCfg.rangeMinIn + "-" + s.plannerCfg.rangeMaxIn,
                range >= s.plannerCfg.rangeMinIn - RANGE_TOL_IN && range <= s.plannerCfg.rangeMaxIn + RANGE_TOL_IN);
    }

    private static double arc(ShootWorld s) {
        return s.plannerCfg.preferredRangeIn;
    }

    /**
     * Situation: no start pose. Odometry starts at (0, 0, away from the driver) although the robot really faces the audience wall
     * (about 175 degrees off). The camera sees the UP cell; then the driver turns the robot to face the HIVE (no tags) and presses.
     * Expected: the position is found from the camera (under 1 in, 2 deg); then auto-aim drives a route by the field pose, the camera
     * takes over at the arc, DONE, 4 balls in the UP cell, final true range within 2.5 in of the arc, nothing clipped. Both alliances.
     */
    @Test
    public void withoutAStartPoseTheCameraFindsThePositionAndItScoresFacingAway() {
        for (Alliance a : Alliance.values()) {
            Robot r = new Robot(a, forAlliance(a, seesTheCell()), new Pose2(0.0, 0.0, away(a)), null);
            r.run(1.0, false);
            assertTrue(a + ": position found", r.est.poseKnown());
            assertTrue(a + ": by the camera", r.est.cameraConfirmed());
            assertTrue(a + ": error " + r.errorIn(), r.errorIn() < 1.0);
            assertTrue(a + ": heading error " + r.headingErrorDeg(), r.headingErrorDeg() < 2.0);

            r.moveTo(forAlliance(a, facingTheHive()));
            assertTrue(a + ": the pose follows odometry with no tags", r.errorIn() < 1.0);
            r.s.held = true;
            r.run(30.0, true);
            assertNull(a + " clipped: " + r.firstClip, r.firstClip);
            assertEquals(a + ": " + r.s.last.message, DONE, r.s.controller.state());
            assertTrue(a + ": drove by the field pose", r.s.visited.contains(APPROACH));
            assertEquals(a + "", 4, r.s.shotsIntoUpCell);
            assertEquals(a + "", 0, r.s.badShots);
            assertEquals(a + "", 0, r.s.shotsAtDownCell);
            assertInArc(a + ": final range", r.s, r.trueRange());
        }
    }

    /**
     * Situation: the position was found on the scoring side; the driver then takes the robot to the far (DOWN) side of the HIVE, where
     * no tag is in view, and presses. Odometry in its own frame (no start pose). Both alliances, two places.
     * Expected: a route around the HIVE that never clips it, then DONE with 4 balls.
     */
    @Test
    public void onTheFarSideItDrivesAroundTheHiveByTheFieldPose() {
        double c = FieldGeometry.CENTER_IN;
        Pose2[] far = {Pose2.ofDegrees(redAxisX(), c + 40.0, -90.0), Pose2.ofDegrees(c + 42.0, c + 30.0, 180.0)};
        for (Alliance a : Alliance.values()) {
            for (Pose2 red : far) {
                Robot r = new Robot(a, forAlliance(a, seesTheCell()), new Pose2(0.0, 0.0, away(a)), null);
                r.run(1.0, false);
                assertTrue(r.est.poseKnown());
                r.moveTo(forAlliance(a, red));
                assertTrue("far side", r.s.robotSide() != r.s.trueUp);
                r.s.held = true;
                r.run(40.0, true);
                String name = a + " from " + red;
                assertNull(name + " clipped: " + r.firstClip, r.firstClip);
                assertTrue(name, r.s.visited.contains(APPROACH));
                assertEquals(name + ": " + r.s.last.message, DONE, r.s.controller.state());
                assertEquals(name, 4, r.s.shotsIntoUpCell);
                assertEquals(name, 0, r.s.shotsAtDownCell);
                assertInArc(name + ": final range", r.s, r.trueRange());
            }
        }
    }

    /**
     * Situation: a held-over start pose 20 in and 30 deg wrong (the robot was not put where the start choice says). The camera sees the
     * UP cell. Then the driver turns away and presses.
     * Expected: the start pose is used at once (pose known, not camera-confirmed), the camera replaces it within a second (under 1 in),
     * then the robot scores from the TRUE position.
     */
    @Test
    public void aWrongHeldOverStartPoseIsReplacedByTheCamera() {
        Pose2 truth = seesTheCell();
        Pose2 wrong = new Pose2(truth.x + 20.0, truth.y, truth.heading + Math.toRadians(30.0));
        Robot r = new Robot(Alliance.RED, truth, wrong, wrong);
        assertTrue("the start pose is used at once", r.est.poseKnown());
        assertFalse(r.est.cameraConfirmed());
        assertTrue("it is the wrong one", r.errorIn() > 19.0);
        r.run(1.0, false);
        assertTrue(r.est.cameraConfirmed());
        assertTrue("error " + r.errorIn(), r.errorIn() < 1.0);
        r.moveTo(facingTheHive());
        r.s.held = true;
        r.run(30.0, true);
        assertNull(r.firstClip, r.firstClip);
        assertEquals(r.s.last.message, DONE, r.s.controller.state());
        assertEquals(4, r.s.shotsIntoUpCell);
        assertInArc("final range", r.s, r.trueRange());
    }

    /**
     * Situation: a start pose 8 in off, no tag in view at the press (facing the HIVE): auto-aim starts its route from the wrong
     * belief; the camera sees the cell on the way.
     * Expected: the camera corrects the pose (a route planned on the wrong belief is planned again, or the camera steers), DONE with
     * 4 balls at the right range, nothing clipped.
     */
    @Test
    public void aStartPoseCorrectedOnTheWayStillEndsOnTheArc() {
        Pose2 truth = facingTheHive();
        Pose2 wrong = new Pose2(truth.x + 8.0, truth.y, truth.heading);
        Robot r = new Robot(Alliance.RED, truth, wrong, wrong);
        r.s.held = true;
        r.run(30.0, true);
        assertNull(r.firstClip, r.firstClip);
        assertTrue(r.s.visited.contains(APPROACH));
        assertTrue("the camera confirmed the pose", r.est.cameraConfirmed());
        assertEquals(r.s.last.message + " (replans " + r.replans + ")", DONE, r.s.controller.state());
        assertEquals(4, r.s.shotsIntoUpCell);
        assertEquals(0, r.s.badShots);
        assertInArc("final range", r.s, r.trueRange());
    }

    /**
     * Situation: no start pose and no tag ever in view (facing the HIVE), button held.
     * Expected: FAULT NO_POSE ("position unknown"), the robot did not move more than 1 in, nothing fired.
     */
    @Test
    public void withNoPositionAndNoTagsItStopsAndDoesNotMove() {
        Pose2 start = facingTheHive();
        Robot r = new Robot(Alliance.RED, start, new Pose2(0.0, 0.0, away(Alliance.RED)), null);
        r.s.held = true;
        r.run(10.0, true);
        assertFalse(r.est.poseKnown());
        assertEquals(FAULT, r.s.controller.state());
        assertEquals(AutoShootController.Fault.NO_POSE, r.s.controller.fault());
        assertTrue(r.s.controller.faultText(), r.s.controller.faultText().contains("position unknown"));
        assertTrue(r.s.pose().distanceTo(start) < 1.0);
        assertEquals(0, r.s.shotsFired);
    }

    /**
     * Situation: tags in view and the button pressed on the first loop (before the camera has found the position), odometry in its own
     * frame. Compared with camera-only mode from the same place.
     * Expected: no route (the camera steers straight in, as it does today), DONE with 4 balls, final range within 2.5 in, ending
     * within 1.5 in of camera-only mode.
     */
    @Test
    public void withTagsInViewTheCameraSteersAsToday() {
        ShootWorld camOnly = new ShootWorld(Alliance.RED, seesTheCell());
        camOnly.ctrlCfg.cameraOnly = true;
        camOnly.held = true;
        camOnly.run(25, DONE, FAULT);

        Robot r = new Robot(Alliance.RED, seesTheCell(), new Pose2(0.0, 0.0, away(Alliance.RED)), null);
        r.s.held = true;
        r.run(25.0, true);
        assertEquals(r.s.last.message, DONE, r.s.controller.state());
        assertFalse("no route", r.s.visited.contains(APPROACH));
        assertEquals(4, r.s.shotsIntoUpCell);
        assertEquals(0, r.s.badShots);
        assertInArc("final range", r.s, r.trueRange());
        assertTrue("ended " + r.s.pose().distanceTo(camOnly.pose()) + " in from camera-only",
                r.s.pose().distanceTo(camOnly.pose()) < 1.5);
    }

    /**
     * Situation: the camera finds the position; the driver holds the shoot button (RT) near the anchor, so the camera steers straight in. 0.3 s into
     * ALIGN another robot drives between the camera and the HIVE: 0.7 s, or 1 s, of healthy images with no tags (nothing tipped).
     * Then the tags are back.
     * Expected: no tip is guessed (the belief stays on the UP cell), no route around the HIVE, the robot stays within 6 in of where the
     * tags vanished (the Pinpoint carries the aim through the gap), DONE with 4 balls in the UP cell.
     */
    @Test
    public void aBlockedCameraWhileAligningIsNotATip() {
        for (double blockedSec : new double[]{0.7, 1.0}) {
            Robot r = new Robot(Alliance.RED, seesTheCell(), new Pose2(0.0, 0.0, away(Alliance.RED)), null);
            r.run(1.0, false);
            assertTrue(r.est.poseKnown());
            Side up = r.s.tracker.upSide();
            r.s.held = true;
            r.runUntil(ALIGN, 5.0);
            assertEquals(ALIGN, r.s.controller.state());
            r.run(0.3, true);
            r.watchFrom = r.s.pose();
            r.cameraSees = false;
            r.run(blockedSec, true);
            assertEquals(blockedSec + " s blocked: no tip guessed", up, r.s.tracker.upSide());
            r.cameraSees = true;
            r.run(20.0, true);
            String name = blockedSec + " s blocked: " + r.s.last.message;
            assertNull(name + " clipped: " + r.firstClip, r.firstClip);
            assertEquals(name, up, r.s.tracker.upSide());
            assertFalse(name + ": no route around the HIVE", r.s.visited.contains(APPROACH));
            assertTrue(name + ": moved " + r.maxMoveIn + " in", r.maxMoveIn < 6.0);
            assertEquals(name, DONE, r.s.controller.state());
            assertEquals(name, 4, r.s.shotsIntoUpCell);
            assertEquals(name, 0, r.s.badShots);
        }
    }
}
