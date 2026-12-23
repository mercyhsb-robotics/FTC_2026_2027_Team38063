package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.junit.Test;

/**
 * TeleOp "fused" auto-aim: with a trusted field pose the planner picks the closest spot on the 39 in arc and the camera steers whenever
 * it sees the UP cell; without one it works like camera-only.
 */
public class FusedAutoAimTest {
    private static final AutoShootController.State APPROACH = AutoShootController.State.APPROACH;
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;

    /** The final range must be this close (in) to the wanted range, from the TRUE pose. */
    private static final double RANGE_TOL_IN = 2.5;

    /** The range of the TeleOp scoring arc: PREFERRED_RANGE_IN kept inside the shot table band. */
    private static double arcRange(ShotTable table) {
        double margin = BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
        return Math.max(table.minRange() + margin, Math.min(table.maxRange() - margin, AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN));
    }

    /** One range (the arc), cone ARC_HALF_ANGLE_DEG, no azimuth cost. */
    private static void useArc(ScoringPlanner.Config c, ShotTable table) {
        c.rangeMinIn = arcRange(table);
        c.rangeMaxIn = arcRange(table);
        c.coneHalfAngleDeg = AutoAimSettings.Positioning.ARC_HALF_ANGLE_DEG;
        c.azimuthCostPerDeg = 0.0;
    }

    /** A fused-mode world (no leash, arc planner), primed with one button-up loop AFTER the settings, as at INIT. */
    private static ShootWorld fused(Alliance alliance, Pose2 start, boolean poseTrusted) {
        ShootWorld s = new ShootWorld(alliance, start, false);
        s.useFusedMode();
        useArc(s.plannerCfg, s.table);
        s.poseTrusted = poseTrusted;
        s.step();
        return s;
    }

    /** A RED pose as given, or its half-turn image for BLUE. */
    private static Pose2 forAlliance(Alliance alliance, Pose2 red) {
        return alliance.fromRed(red, FieldGeometry.SIZE_IN);
    }

    /** RED x of the UP cell's axis at match start (the audience cell). */
    private static double redAxisX() {
        return new FieldModel().cell(Alliance.RED, Side.AUDIENCE).axisX;
    }

    /** RED, scoring side, facing the HIVE: the camera (on the back) looks at the audience wall and sees no tag. */
    private static Pose2 scoringSideFacingTheHive() {
        return Pose2.ofDegrees(redAxisX() + 20.0, 30.0, 90.0);
    }

    /** RED, scoring side, sideways: the camera looks at the red wall. */
    private static Pose2 scoringSideSideways() {
        return Pose2.ofDegrees(redAxisX() - 28.0, 24.0, 0.0);
    }

    /** RED, off the TeleOp start place: 3 in along x, 5 in nearer the HIVE, turned 5 deg; the camera sees the UP cell. */
    private static Pose2 offTheAnchor() {
        return Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 5.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
    }

    /** Range (in) from the ball exit to the UP cell's aim point, from the TRUE pose. */
    private static double trueRange(ShootWorld s) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return ShotGeometry.rangeTo(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn, cell.originX, cell.originY);
    }

    /**
     * Runs to DONE or FAULT, checking every tick (HIVE frame, FLOWER plates) and every new route (also the walls) with the independent
     * checker; returns the first clip, or null.
     */
    private static String runCheckingClips(ShootWorld s, double seconds) {
        double tol = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN;
        String first = null;
        List<double[]> checkedRoute = null;
        double end = s.t + seconds;
        while (s.t < end) {
            Pose2 before = s.pose();
            s.step();
            AutoShootController.Outputs out = s.last;
            if (out.driveMode == AutoShootController.DriveMode.FOLLOW && out.waypoints != checkedRoute) {
                checkedRoute = out.waypoints;
                HeadingProfile route = HeadingProfile.build(before, out.waypoints, out.holdPose.heading, out.turnHoldIn, out.turnSettleIn);
                String clip = BruteForceFootprint.firstClip(route, s.plannerCfg.robot, s.field.fieldRect(), s.field.hardObstacles(), tol);
                if (first == null && clip != null) {
                    first = String.format("route from %s %s", before, clip);
                }
            }
            for (Rect o : s.field.hardObstacles()) {
                if (first == null && BruteForceFootprint.overlaps(s.pose(), s.plannerCfg.robot, o, tol)) {
                    first = String.format("t=%.2f s at %s: obstacle %s", s.t, s.pose(), o);
                }
            }
            if (s.controller.state() == DONE || s.controller.state() == FAULT) {
                break;
            }
        }
        return first;
    }

    /** Scoring side, field pose trusted, but the robot faces away (no tag in view); both alliances, two starts. */
    @Test
    public void facingAwayOnTheScoringSideItDrivesByThePoseAndScoresAllFour() {
        for (Alliance a : Alliance.values()) {
            for (Pose2 red : new Pose2[]{scoringSideFacingTheHive(), scoringSideSideways()}) {
                ShootWorld s = fused(a, forAlliance(a, red), true);
                s.held = true;
                String clip = runCheckingClips(s, 30.0);
                String name = a + " from " + red;
                assertNull(name + " clipped: " + clip, clip);
                assertEquals(name + ": " + s.last.message, DONE, s.controller.state());
                assertTrue(name + " drove by the pose", s.visited.contains(APPROACH));
                assertEquals(name, 4, s.shotsIntoUpCell);
                assertEquals(name, 0, s.badShots);
                assertEquals(name, 0, s.shotsAtDownCell);
                assertEquals(name + " planned on the arc", arcRange(s.table), s.controller.solution().rangeIn, 1e-9);
                assertEquals(name + " final range", arcRange(s.table), trueRange(s), RANGE_TOL_IN);
            }
        }
    }

    /** The robot is on the far (DOWN) side of the HIVE, field pose trusted; both alliances, two starts. */
    @Test
    public void onTheFarSideItDrivesAroundTheHiveWithoutClippingAndScoresAllFour() {
        double c = FieldGeometry.CENTER_IN;
        Pose2[] starts = {Pose2.ofDegrees(redAxisX(), c + 40.0, -90.0), Pose2.ofDegrees(c + 42.0, c + 30.0, 180.0)};
        for (Alliance a : Alliance.values()) {
            for (Pose2 red : starts) {
                ShootWorld s = fused(a, forAlliance(a, red), true);
                assertTrue("the start is on the far side", s.robotSide() != s.trueUp);
                s.held = true;
                String clip = runCheckingClips(s, 40.0);
                String name = a + " from " + red;
                assertNull(name + " clipped: " + clip, clip);
                assertTrue(name + " drove a route", s.visited.contains(APPROACH));
                assertEquals(name + ": " + s.last.message, DONE, s.controller.state());
                assertEquals(name, 4, s.shotsIntoUpCell);
                assertEquals(name, 0, s.shotsAtDownCell);
                assertEquals(name, 0, s.badShots);
                assertEquals(name + " final range", arcRange(s.table), trueRange(s), RANGE_TOL_IN);
            }
        }
    }

    /** Field pose NOT trusted, the camera sees the UP cell from off the anchor. */
    @Test
    public void withoutAFieldPoseItIsExactlyCameraOnly() {
        ShootWorld camOnly = new ShootWorld(Alliance.RED, offTheAnchor());
        camOnly.ctrlCfg.cameraOnly = true;
        camOnly.shoot(25);

        ShootWorld s = fused(Alliance.RED, offTheAnchor(), false);
        s.shoot(25);

        s.assertAllScored();
        assertFalse("no route without a field pose", s.visited.contains(APPROACH));
        assertNull("no plan without a field pose", s.controller.solution());
        assertEquals(camOnly.controller.state(), s.controller.state());
        assertEquals(camOnly.t, s.t, 1e-9);
        assertEquals(camOnly.x, s.x, 1e-9);
        assertEquals(camOnly.y, s.y, 1e-9);
        assertEquals(camOnly.heading, s.heading, 1e-9);
        assertEquals(camOnly.shotsIntoUpCell, s.shotsIntoUpCell);
    }

    /** Field pose NOT trusted and no tag in view (facing away). */
    @Test
    public void withoutAFieldPoseAndNoTagsItStopsWithNoPoseAndDoesNotMove() {
        Pose2 start = scoringSideFacingTheHive();
        ShootWorld s = fused(Alliance.RED, start, false);
        s.held = true;
        double pressedAt = s.t;
        s.run(10, DONE, FAULT);
        s.assertFault(AutoShootController.Fault.NO_POSE);
        assertTrue(s.last.message, s.last.message.contains("position unknown"));
        assertTrue("faulted after " + (s.t - pressedAt) + " s", s.t - pressedAt >= s.ctrlCfg.gapMaxSec);
        assertTrue("moved " + s.pose().distanceTo(start) + " in", s.pose().distanceTo(start) < 1.0);
        assertEquals(0, s.shotsFired);
    }

    /** Field pose trusted AND the camera sees the UP cell. */
    @Test
    public void withTagsInViewTheCameraSteersStraightInWithoutARoute() {
        ShootWorld camOnly = new ShootWorld(Alliance.RED, offTheAnchor());
        camOnly.ctrlCfg.cameraOnly = true;
        camOnly.shoot(25);

        ShootWorld s = fused(Alliance.RED, offTheAnchor(), true);
        s.shoot(25);
        s.assertDone();
        assertFalse("the camera saw the cell: no route", s.visited.contains(APPROACH));
        assertNotNull("a plan exists (field pose trusted)", s.controller.solution());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertEquals(arcRange(s.table), trueRange(s), RANGE_TOL_IN);
        assertTrue("ended " + s.pose().distanceTo(camOnly.pose()) + " in from camera-only", s.pose().distanceTo(camOnly.pose()) < 1.0);
    }

    /** No field pose and no tag in view, button held; after 1 s the field pose becomes known (another cell's tags, say). */
    @Test
    public void whenTheFieldPoseArrivesMidPressItPlansAndScores() {
        ShootWorld s = fused(Alliance.RED, scoringSideFacingTheHive(), false);
        s.shoot(1.0);
        assertEquals(ALIGN, s.controller.state());
        s.poseTrusted = true;
        s.run(30, DONE, FAULT);
        s.assertDone();
        assertFalse(s.visited.contains(FAULT));
        assertTrue(s.visited.contains(APPROACH));
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(arcRange(s.table), trueRange(s), RANGE_TOL_IN);
    }

    /** No field pose (the odometry frame is 30 in and 20 in off the field). */
    @Test
    public void whenTheFieldPoseArrivesWhileTheCameraAlignsItCarriesOn() {
        AutoShootController.State[] cases = {ALIGN, ALIGN, AutoShootController.State.FEED};
        for (int k = 0; k < cases.length; k++) {
            AutoShootController.State at = cases[k];
            ShootWorld s = fused(Alliance.RED, offTheAnchor(), false);
            s.odomShiftX = 30.0;
            s.odomShiftY = -20.0;
            s.held = true;
            while (s.t < 20.0) {
                s.step();
                boolean steering = s.last.driveMode == AutoShootController.DriveMode.ROBOT
                        && Math.abs(s.last.cmdForward) + Math.abs(s.last.cmdTurn) > 0.1;
                // ALIGN: the flip loop has no new image in run 0 (the camera gap carries the aim), a new one in run 1.
                boolean newImage = s.lastFrameAt == s.t;
                if (at == ALIGN ? s.controller.state() == ALIGN && steering && newImage == (k == 0) : s.last.feederOn) {
                    break;
                }
            }
            assertEquals(at, s.controller.state());
            AutoShootController.Outputs before = s.last;
            s.poseTrusted = true;
            s.step();
            AutoShootController.Outputs after = s.last;
            assertEquals(at + ": " + after.message, at, s.controller.state());
            assertEquals(at + ": no new cue", AutoShootController.Cue.NONE, after.cue);
            if (at == ALIGN) {
                assertEquals(AutoShootController.DriveMode.ROBOT, after.driveMode);
                assertEquals("forward kept", before.cmdForward, after.cmdForward, 0.1);
                assertEquals("turn kept", before.cmdTurn, after.cmdTurn, 0.1);
            } else {
                assertTrue("the feeder stays on", after.feederOn);
                assertEquals(AutoShootController.DriveMode.HOLD, after.driveMode);
                assertTrue("holds where it is", after.holdPose.distanceTo(s.pose()) < 1.0);
            }
            s.run(25, DONE, FAULT);
            assertEquals(at + ": " + s.last.message, DONE, s.controller.state());
            assertEquals(4, s.shotsIntoUpCell);
            assertEquals(0, s.badShots);
        }
    }

    /** Runs {@code seconds} one tick at a time; every tick's drive mode must be {@code mode}. */
    private static void runInMode(ShootWorld s, double seconds, AutoShootController.DriveMode mode) {
        double end = s.t + seconds;
        while (s.t < end) {
            s.step();
            assertEquals("t=" + s.t + " " + s.last.message, mode, s.last.driveMode);
        }
    }

    /** Field pose trusted, the camera is steering, then every image comes without tags for 0.6 s. */
    @Test
    public void aShortCameraBlackoutWhileSteeringIsBridgedAsInCameraOnly() {
        ShootWorld s = fused(Alliance.RED, offTheAnchor(), true);
        s.shoot(0.3);
        assertEquals(ALIGN, s.controller.state());
        s.dropoutRate = 1.0;
        runInMode(s, 0.6, AutoShootController.DriveMode.ROBOT);
        assertEquals("no tip suspected", s.trueUp, s.tracker.upSide());
        s.dropoutRate = 0.0;
        s.run(25, DONE, FAULT);
        s.assertDone();
        assertFalse(s.visited.contains(APPROACH));
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertEquals(arcRange(s.table), trueRange(s), RANGE_TOL_IN);
    }

    /** Field pose trusted, gap bridge shortened to 0.3 s; the camera steers from about 9 in too close, then is blind for 1.5 s. */
    @Test
    public void whenTheBridgeRunsOutFarFromTheRangeItPlansAgainByThePose() {
        // 10 in off the start (40.14 in range): about 30 in, 9 in short of the 39 in arc
        Pose2 close = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 10.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
        ShootWorld s = fused(Alliance.RED, close, true);
        s.ctrlCfg.gapMaxSec = 0.3;
        s.shoot(0.1);
        assertEquals(ALIGN, s.controller.state());
        ScoringPlanner.Solution first = s.controller.solution();
        s.dropoutRate = 1.0;
        s.run(1.5, DONE, FAULT);
        assertFalse(s.visited.contains(FAULT));
        assertTrue("it drove the new route", s.visited.contains(APPROACH));
        assertTrue("a new plan", s.controller.solution() != first);
        assertEquals("no tip suspected (tags seen too briefly)", s.trueUp, s.tracker.upSide());
        s.dropoutRate = 0.0;
        s.run(25, DONE, FAULT);
        s.assertAllScored();
        assertEquals(arcRange(s.table), trueRange(s), RANGE_TOL_IN);
    }

    /** Field pose trusted, gap bridge shortened to 0.2 s. */
    @Test
    public void whenTheBridgeRunsOutNearlyThereItHoldsWhereItIs() {
        ShootWorld s = fused(Alliance.RED, offTheAnchor(), true);
        s.ctrlCfg.gapMaxSec = 0.2;
        s.held = true;
        while (s.t < 5.0 && trueRange(s) < arcRange(s.table) - RANGE_TOL_IN) {
            s.step();
        }
        assertEquals(ALIGN, s.controller.state());
        ScoringPlanner.Solution first = s.controller.solution();
        s.dropoutRate = 1.0;
        // Just past the 0.2 s bridge: the camera is lost, so it decides by the field pose.
        s.run(0.26, DONE, FAULT);
        assertEquals(ALIGN, s.controller.state());
        assertEquals(AutoShootController.DriveMode.HOLD, s.last.driveMode);
        Pose2 held = s.last.holdPose;
        assertTrue("holds where it was lost", held.distanceTo(s.pose()) < 1.0);
        runInMode(s, 0.2, AutoShootController.DriveMode.HOLD);
        assertEquals("it holds one pose", 0.0, s.last.holdPose.distanceTo(held), 1e-9);
        assertTrue("the same plan", s.controller.solution() == first);
        assertEquals("no tip suspected", s.trueUp, s.tracker.upSide());
        s.dropoutRate = 0.0;
        s.run(25, DONE, FAULT);
        s.assertDone();
        assertFalse(s.visited.contains(APPROACH));
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertEquals(arcRange(s.table), trueRange(s), RANGE_TOL_IN);
    }

    /** RED: the pose whose ball exit is {@code rangeIn} from the audience cell's aim point, {@code offAxisDeg} off its center line, aimed. */
    private static Pose2 offAxisShot(ShootWorld s, double offAxisDeg, double rangeIn) {
        CellSpec cell = s.field.cell(Alliance.RED, Side.AUDIENCE);
        double dir = cell.facingHeading + Math.toRadians(offAxisDeg);
        return ShotGeometry.poseForLaunchPoint(cell.originX + rangeIn * Math.cos(dir), cell.originY + rangeIn * Math.sin(dir),
                cell.originX, cell.originY, s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn);
    }

    /** Degrees the ball exit is off the UP cell's center line, from the TRUE pose. */
    private static double trueOffAxisDeg(ShootWorld s) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return Math.abs(Math.toDegrees(ShotGeometry.azimuthOffAxis(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn, cell)));
    }

    /** Pose trusted, UP cell seen, 40 deg off the cell's center line (inside the 50 deg cone), 39 in out, aimed. */
    @Test
    public void insideTheConeTheCameraSteersWithoutARoute() {
        ShootWorld probe = fused(Alliance.RED, offTheAnchor(), true);
        ShootWorld s = fused(Alliance.RED, offAxisShot(probe, 40.0, 39.0), true);
        s.shoot(25);
        s.assertDone();
        assertFalse("inside the cone: no route", s.visited.contains(APPROACH));
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertTrue("off the axis " + trueOffAxisDeg(s) + " deg", trueOffAxisDeg(s) <= s.plannerCfg.coneHalfAngleDeg);
    }

    /** Pose trusted, UP cell seen, but 62 deg off the cell's center line (outside the 50 deg cone), 39 in out, aimed. */
    @Test
    public void outsideTheConeItDrivesIntoTheConeFirst() {
        ShootWorld probe = fused(Alliance.RED, offTheAnchor(), true);
        ShootWorld s = fused(Alliance.RED, offAxisShot(probe, 62.0, 39.0), true);
        s.held = true;
        s.step();
        assertEquals("outside the cone: the route first", APPROACH, s.controller.state());
        assertTrue("the planned spot is inside the cone",
                Math.abs(s.controller.solution().azimuthDeg) <= s.plannerCfg.coneHalfAngleDeg + 1e-6);
        String clip = runCheckingClips(s, 30.0);
        assertNull("clipped: " + clip, clip);
        s.assertAllScored();
        assertTrue("off the axis " + trueOffAxisDeg(s) + " deg", trueOffAxisDeg(s) <= s.plannerCfg.coneHalfAngleDeg + 1.0);
    }

    /**
     * The HIVE tips unseen between two presses: the robot still believes the old side. It never shoots at the DOWN cell and stops; after
     * the driver's flip button it drives to the other side and scores.
     */
    @Test
    public void afterATipItMissedItNeverShootsTheDownCellAndTheFlipButtonFixesIt() {
        for (Alliance a : Alliance.values()) {
            ShootWorld s = fused(a, forAlliance(a, scoringSideFacingTheHive()), true);
            s.shoot(25);
            s.assertAllScored();
            s.held = false;
            s.run(0.2);
            Side old = s.trueUp;
            s.tipNow();
            s.tracker.reset(old, true);         // missed: the belief is still the old side, confirmed
            s.balls = 4;
            s.shoot(25);
            s.assertFault(AutoShootController.Fault.HIVE_NOT_VISIBLE);
            assertEquals(a + ": nothing at the DOWN cell", 0, s.shotsAtDownCell);
            assertEquals(a + ": no more shots", 4, s.shotsFired);
            s.held = false;
            s.step();
            s.tracker.flipByDriver();
            s.held = true;
            String clip = runCheckingClips(s, 30.0);
            assertNull(a + " clipped: " + clip, clip);
            assertEquals(a + ": the 4 went into the new UP cell", 8, s.shotsIntoUpCell);
            assertEquals(a + ": nothing at the DOWN cell", 0, s.shotsAtDownCell);
        }
    }

    /** The HIVE tipped unseen and the camera drops out while the robot stands at the old side: still no shot at the DOWN cell. */
    @Test
    public void aCameraDropoutDoesNotOpenTheGateForAnUnseenCell() {
        ShootWorld s = fused(Alliance.RED, scoringSideFacingTheHive(), true);
        Side old = s.trueUp;
        s.tipNow();
        s.tracker.reset(old, true);
        s.held = true;
        s.run(25, ALIGN);
        s.run(0.3);
        s.cameraDeadFrom = s.t;
        s.run(5.0);
        assertEquals("nothing at the DOWN cell", 0, s.shotsFired);
    }

    /** The stick is still pushed when RT is pressed: no take-over. Let go once, then pushed again: the driver takes over. */
    @Test
    public void aStickStillPushedAtThePressDoesNotCancel() {
        ShootWorld s = fused(Alliance.RED, scoringSideFacingTheHive(), true);
        s.stick = 1.0;
        s.held = true;
        s.run(0.6, FAULT);
        assertEquals("still driving itself", APPROACH, s.controller.state());
        s.stick = 0.0;
        s.run(0.1);
        s.stick = 1.0;
        s.run(0.5, FAULT);
        s.assertFault(AutoShootController.Fault.DRIVER_OVERRIDE);
    }
}
