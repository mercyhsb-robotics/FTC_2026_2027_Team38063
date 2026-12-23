package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Closed-loop tests of the hold-to-shoot sequence: the REAL {@link AutoShootController} runs every 20 ms tick against a simulated world.
 * Simple world (perfect odometry, no collisions): a pass proves the logic, not the robot. G417: only into an UP cell; G407: max 4 POLLEN.
 */
public class AutoShootSequenceTest {
    /** Tile C1 start (x = 58 in): facing the audience wall (-90 deg), FRONT edge on it (center of rotation 8.639 in from the wall). */
    private static Pose2 c1Start() {
        return Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
    }

    /** Tile B1 start (x = 35 in): front edge on the audience wall, facing it. */
    private static Pose2 b1Start() {
        return Pose2.ofDegrees(35.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
    }

    /** A RED robot at the C1 start (58, 8.639) facing the audience wall; the HIVE is in its match-start state (red audience cell UP). */
    private static ShootWorld redAtC1() {
        return new ShootWorld(Alliance.RED, c1Start());
    }

    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;
    private static final AutoShootController.State FEED = AutoShootController.State.FEED;
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;

    /** RED at C1, not stepped yet, a healthy camera that never sees a tag. */
    private static ShootWorld blindAtC1() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.dropoutRate = 1.0;
        return s;
    }

    /** TeleOp at C1 (feeds until release), RT held. */
    private static ShootWorld teleOpAtC1() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.held = true;
        return s;
    }

    /** The feeder must wait OPEN_SEC after the gate opened. */
    private static void assertGateHadTime(double openedAt, double firstFeedAt) {
        assertTrue("the feeder waits OPEN_SEC after the opening", firstFeedAt - openedAt >= BioBuzzConstants.Gate.OPEN_SEC - 1e-9);
    }

    /** RED robot at the C1 start, healthy camera, 4 balls; button held up to 25 simulated s. */
    @Test
    public void redFromC1ShootsAllFourWithoutEverFeedingBelowSpeed() {
        ShootWorld s = redAtC1();
        s.shoot(25);
        s.assertDone();
        assertEquals(4, s.controller.shotsFired());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.shotsAtDownCell);
        assertEquals(0, s.badShots);
        assertTrue("feeder ran below speed for " + s.feederBelowSpeedSec + " s", s.feederBelowSpeedSec <= 0.12 * 4);
        assertTrue("the flywheel was spun up during the drive, before feeding", s.flyAtFirstFeed > 0.9 * s.last.flywheelTargetTps || s.flyAtFirstFeed > 1000);
        assertTrue(s.visited.contains(ALIGN));
        assertTrue(s.visited.contains(FEED));
        assertTrue("took " + s.t + " s", s.t < 14.0);
        assertEquals(0, s.balls);
    }

    /** RED robot at the B1 start (35, 8.639), about 23 in from the HIVE axis, so it must drive sideways first. */
    @Test
    public void redFromB1DrivesToTheCellAxisAndShootsAllFour() {
        ShootWorld s = new ShootWorld(Alliance.RED, b1Start());
        s.shoot(25);
        s.assertAllScored();
    }

    /** The red C1 run, and a BLUE robot at the half-turn image of the C1 start. */
    @Test
    public void blueGetsTheMirroredResult() {
        ShootWorld red = redAtC1();
        red.shoot(25);
        ShootWorld blue = new ShootWorld(Alliance.BLUE, Alliance.BLUE.fromRed(c1Start(), FieldGeometry.SIZE_IN));
        blue.shoot(25);
        blue.assertDone();
        assertEquals(4, blue.shotsIntoUpCell);
        Pose2 expected = Alliance.BLUE.fromRed(red.pose(), FieldGeometry.SIZE_IN);
        assertEquals(expected.x, blue.x, 0.5);
        assertEquals(expected.y, blue.y, 0.5);
    }

    /** All four combos of alliance (RED, BLUE) and truly-UP cell (AUDIENCE, REAR), each from its C1 position, belief = truth. */
    @Test
    public void everyAllianceSideAndStartingCornerWorks() {
        for (Alliance a : Alliance.values()) {
            for (Side up : Side.values()) {
                ShootWorld s = new ShootWorld(a, a.fromRed(c1Start(), FieldGeometry.SIZE_IN), false);
                // Make this cell really UP and make the robot believe it (not yet camera-confirmed).
                s.trueUp = up;
                s.tracker.reset(up, false);
                s.step();
                s.shoot(40);
                assertEquals(a + " " + up + ": " + s.last.message, DONE, s.controller.state());
                assertEquals(a + " " + up, 4, s.shotsIntoUpCell);
                assertEquals(a + " " + up, 0, s.shotsAtDownCell);
                assertEquals(a + " " + up, 0, s.badShots);
            }
        }
    }

    /** The HIVE tips after every 2 balls that land in its UP cell; start at C1, button held up to 60 s. */
    @Test
    public void aTipMidVolleyPausesTheFeederRetargetsTheOtherSideAndFinishesTheRemainingShots() {
        ShootWorld s = redAtC1();
        // Tip after every 2 good balls (the real HIVE needs about 8; 2 keeps the test short).
        s.tipAfterHits = 2;
        s.shoot(60);
        s.assertDone();
        assertEquals(4, s.controller.shotsFired());
        assertEquals("all four reached an UP cell", 4, s.shotsIntoUpCell);
        assertTrue("at most one ball may have gone toward the cell that just tipped, got " + s.shotsAtDownCell,
                s.shotsAtDownCell <= 1);
        assertEquals("two balls tipped it to REAR, two more tipped it back", Side.AUDIENCE, s.trueUp);
        assertTrue("the tracker noticed the first tip", s.tracker.changeCount() >= 1);
        // y above 91 in is past the HIVE frame (it ends at 90.1 in): the robot ended on the rear side.
        assertTrue("finished on the far side of the HIVE: y=" + s.y, s.y > 91.0);
    }

    /** The HIVE was really tipped earlier (REAR is UP) but the robot believes AUDIENCE; button held up to 60 s. */
    @Test
    public void aWrongBeliefIsCorrectedWithoutFiringAtTheDownCell() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.trueUp = Side.REAR;                      // the HIVE was tipped earlier; the robot still believes AUDIENCE
        s.ctrlCfg.maxUnseenFlips = 1;              // the default is 0 (stop at once); this test needs the one flip
        s.step();                                  // one loop with the button up
        s.shoot(60);
        s.assertAllScored();
        assertEquals(Side.REAR, s.tracker.upSide());
    }

    /** The camera is healthy but never sees a tag (dropoutRate 1.0), from either side of the HIVE. */
    @Test
    public void ifNeitherSideShowsTags_theSequenceStopsInsteadOfFiringBlind() {
        ShootWorld s = blindAtC1();
        s.step();                                  // one loop with the button up
        s.shoot(60);
        s.assertFault(AutoShootController.Fault.HIVE_NOT_VISIBLE);
        assertEquals(0, s.shotsFired);
    }

    /** TeleOp (default settings), camera healthy but blind; the button is held. */
    @Test
    public void aBlindCameraIsNamedOnTheStatusLineAndInTheFaultText() {
        ShootWorld s = blindAtC1();
        s.step();
        s.held = true;
        boolean sawTheNote = false;
        while (s.t < 60 && s.controller.state() != FAULT && s.controller.state() != DONE) {
            s.step();
            sawTheNote |= s.last.message.contains("camera sees no tags");
        }
        assertTrue("the waiting line names the blind camera", sawTheNote);
        assertEquals(FAULT, s.controller.state());
        assertEquals("Stopped: camera sees no tags", s.last.message);
        // the code name stays in the fault text (hub log)
        assertTrue(s.controller.faultText(), s.controller.faultText().contains("HIVE_NOT_VISIBLE") && s.controller.faultText().contains("camera sees no tags"));
    }

    /** AUTO first volley (trustStartBeliefIfBlind on), camera healthy but blind, the match-start belief is right. */
    @Test
    public void aBlindCameraOnTheFirstAutoVolleyWaitsThenShootsTheStartCellWithoutFlipping() {
        ShootWorld s = blindAtC1();
        s.ctrlCfg.trustStartBeliefIfBlind = true;
        s.ctrlCfg.maxUnseenFlips = 0;
        s.step();
        s.shoot(40);
        s.assertAllScored();
        assertEquals("the belief was never flipped", 0, s.tracker.changeCount());
        assertEquals(Side.AUDIENCE, s.tracker.upSide());
        assertTrue("it waited for the tags first: first feed at " + s.firstFeedAt, s.firstFeedAt >= AutoAimSettings.AutoShoot.HIVE_UNSEEN_FLIP_SEC);
    }

    /** Same, but the belief was already changed once (not the match-start belief) and the camera is blind. */
    @Test
    public void theBlindTrustDoesNotApplyOnceTheBeliefHasChanged() {
        ShootWorld s = blindAtC1();
        s.ctrlCfg.trustStartBeliefIfBlind = true;
        s.ctrlCfg.maxUnseenFlips = 0;
        s.tracker.flipBecauseUnseen();             // belief is REAR now, changeCount 1
        s.trueUp = Side.REAR;
        s.step();
        s.shoot(40);
        s.assertFault(AutoShootController.Fault.HIVE_NOT_VISIBLE);
        assertEquals(0, s.shotsFired);
    }

    /** Camera blind, maxUnseenFlips 0 and the blind trust off (TeleOp or a later volley). */
    @Test
    public void withZeroFlipsAllowedABlindCameraFaultsAtOnceAndNeverFlipsTheBelief() {
        ShootWorld s = blindAtC1();
        s.ctrlCfg.maxUnseenFlips = 0;
        s.step();
        s.shoot(40);
        s.assertFault(AutoShootController.Fault.HIVE_NOT_VISIBLE);
        assertEquals(0, s.tracker.changeCount());
        assertEquals(0, s.shotsFired);
    }

    /** No camera at all; the robot's belief (match-start state) is right. */
    @Test
    public void withNoCameraAtAllItShootsFromItsBeliefAndTheDriversWord() {
        ShootWorld s = redAtC1();
        s.cameraAlive = false;
        s.shoot(30);
        s.assertDone();
        assertEquals(4, s.shotsIntoUpCell);
    }

    /** The camera sees the UP cell, the robot reaches FEED, then the camera stops delivering images (a stalled link). */
    @Test
    public void ifTheCameraStopsAfterItSawTheUpCellTheFeederPausesInsteadOfFiringBlind() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(30, FEED, FAULT);
        assertEquals("reached FEED: " + s.last.message, FEED, s.controller.state());

        double diedAt = s.t;
        s.cameraDeadFrom = diedAt;                 // from this tick on no image arrives
        s.run(0.6);                                // the pause threshold is 0.15 s; allow a ball already moving
        int firedWhenPaused = s.shotsFired;
        assertEquals(AutoShootController.Refusal.TAGS_LOST, s.last.refusal);
        while (s.t < diedAt + 6.0 && s.controller.state() != FAULT && s.controller.state() != DONE) {
            s.step();
            assertFalse("the feeder must stay off while the camera is dead (t=" + s.t + ")", s.last.feederOn);
        }
        assertEquals("no ball may be fired while the camera is dead", firedWhenPaused, s.shotsFired);
        assertEquals(0, s.shotsAtDownCell);
    }

    /** The button is held 1 s (sequence under way), then released. */
    @Test
    public void releasingTheButtonStopsEverythingInTheSameLoop() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(1.0);
        assertTrue(s.controller.state() != AutoShootController.State.IDLE);
        s.held = false;
        s.step();
        assertEquals(AutoShootController.State.IDLE, s.last.state);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertFalse(s.last.feederOn);
        // Exactly 0: assumes the idle flywheel speed FLYWHEEL_IDLE_TPS is 0 ("stop completely").
        assertEquals(0.0, s.last.flywheelTargetTps, 0.0);
    }

    /** Hold until FEED, run 1.2 s more (partway through the volley), then release. */
    @Test
    public void releasingDuringTheFeedStopsTheFeederImmediately() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(25, FEED);
        s.run(1.2);
        s.held = false;
        s.step();
        assertFalse(s.last.feederOn);
        assertEquals(AutoShootController.State.IDLE, s.last.state);
    }

    /** The robot drives itself; after 0.3 s the driver pushes the translation stick hard (0.9). */
    @Test
    public void aHardStickPushCancelsTheAutomaticDrive() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(0.3);
        // 0.9 is above DRIVER_OVERRIDE_STICK and must be held for DRIVER_OVERRIDE_SEC; 0.5 s is plenty.
        s.stick = 0.9;
        s.run(0.5, FAULT);
        s.assertFault(AutoShootController.Fault.DRIVER_OVERRIDE);
        s.step();
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertFalse(s.last.feederOn);
    }

    /** The flywheel only reaches half the commanded speed (flyMaxFrac 0.5), like a weak battery. */
    @Test
    public void aFlywheelThatNeverReachesSpeedFaultsWithoutFeeding() {
        ShootWorld s = redAtC1();
        s.flyMaxFrac = 0.5;
        s.shoot(30);
        s.assertFault(AutoShootController.Fault.SPINUP_TIMEOUT);
        assertTrue(Double.isNaN(s.firstFeedAt));
        assertEquals(0, s.shotsFired);
        // The final line names the gate refusal that kept the feeder off: here the flywheel.
        assertEquals("Stopped: shot never ready (flywheel speeding up)", s.last.message);
        assertEquals("SPINUP_TIMEOUT (gate: FLYWHEEL_NOT_AT_SPEED)", s.controller.faultText());
    }

    /** Flywheel steady at 93 %: at speed (6 % window) but under the shot counter's dip line (5 %). All 4 are fed and counted. */
    @Test
    public void aFlywheelUnderTheDipLineStillFeedsAndCountsEveryBall() {
        ShootWorld s = redAtC1();
        s.flyMaxFrac = 0.93;
        s.shoot(30);
        s.assertDone();
        assertEquals(4, s.shotsFired);
        assertEquals("every ball that left was counted", s.shotsFired, s.controller.shotsFired());
    }

    /** After one ball the flywheel (battery sag) only recovers to 92.7 %: at speed, under the dip line. */
    @Test
    public void aFlywheelThatSagsUnderTheDipLineAfterOneBallStillFiresTheRest() {
        ShootWorld s = redAtC1();
        s.held = true;
        while (s.t < 30 && s.shotsFired < 1 && s.controller.state() != FAULT) {
            s.step();
        }
        assertEquals(1, s.shotsFired);
        s.flyMaxFrac = 0.927;
        s.run(30, DONE, FAULT);
        s.assertDone();
        assertEquals(4, s.shotsFired);
        assertEquals(s.shotsFired, s.controller.shotsFired());
    }

    /** SHOT_DIP_FRAC tuned down to 0.03 and the flywheel steady at 95 %, inside the 6 % window. */
    @Test
    public void aSmallDipFractionDoesNotStopAnAtSpeedFlywheelFromFeeding() {
        double saved = BioBuzzConstants.Shooter.SHOT_DIP_FRAC;
        try {
            BioBuzzConstants.Shooter.SHOT_DIP_FRAC = 0.03;
            ShootWorld s = redAtC1();
            s.flyMaxFrac = 0.95;
            s.shoot(30);
            s.assertDone();
            assertEquals(4, s.shotsFired);
            assertEquals(s.shotsFired, s.controller.shotsFired());
        } finally {
            BioBuzzConstants.Shooter.SHOT_DIP_FRAC = saved;
        }
    }

    /** The shot gate never opens because the heading limit is impossible (negative), the flywheel is fine. */
    @Test
    public void aSpinupTimeoutNamesTheRefusalThatKeptTheFeederOff() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.shotHeadingTolDeg = -1.0;
        s.shoot(30);
        s.assertFault(AutoShootController.Fault.SPINUP_TIMEOUT);
        assertEquals(0, s.shotsFired);
        assertEquals("Stopped: shot never ready (not aimed yet)", s.last.message);
        assertEquals("SPINUP_TIMEOUT (gate: HEADING_ERROR)", s.controller.faultText());
    }

    /** Only 2 balls in the hopper (a volley can hold 4). */
    @Test
    public void anEmptyHopperEndsTheVolleyWithTheShotsThatWereFired() {
        ShootWorld s = redAtC1();
        s.balls = 2;
        s.shoot(30);
        s.assertDone();
        assertEquals(2, s.controller.shotsFired());
    }

    /** A heavy flywheel (time constant 1.0 s): the feeder waits longer than EMPTY_AFTER_LAST_SHOT_SEC between balls. */
    @Test
    public void aSlowFlywheelRecoveryDoesNotEndTheVolleyEarly() {
        ShootWorld s = redAtC1();
        s.flyTauSec = 1.0;
        s.shoot(30);
        s.assertDone();
        assertEquals(4, s.controller.shotsFired());
        assertEquals(4, s.shotsFired);
    }

    /** Odometry has no trustworthy pose (poseTrusted false), button held. */
    @Test
    public void withoutATrustedPoseNothingMoves() {
        ShootWorld s = redAtC1();
        s.poseTrusted = false;
        s.held = true;
        s.run(0.5, FAULT);
        s.assertFault(AutoShootController.Fault.NO_POSE);
        assertEquals(58.0, s.x, 1e-9);
    }

    /** A volley ends in DONE with the button still held; later it is released, the hopper refilled and the button pressed again. */
    @Test
    public void aFinishedVolleyDoesNotRestartUntilTheButtonIsReleasedAndPressedAgain() {
        ShootWorld s = redAtC1();
        s.shoot(25);
        s.assertDone();
        int shots = s.shotsFired;
        // Keep holding for 2 more seconds: nothing may restart.
        s.run(2.0);
        s.assertDone();
        assertEquals(shots, s.shotsFired);
        s.held = false;
        s.step();
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        s.balls = 4;
        s.shoot(25);
        s.assertDone();
        assertEquals(8, s.shotsFired);
        assertEquals(8, s.shotsIntoUpCell);
    }

    /** The shoot button is already held when the OpMode starts; later it is released and pressed again. */
    @Test
    public void aButtonAlreadyHeldWhenTheOpModeStartsDoesNotAutoStartUntilReleasedAndPressedAgain() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.held = true;                              // the driver was holding it through INIT
        s.run(1.0);
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        assertEquals(58.0, s.x, 1e-9);
        s.held = false;
        s.run(0.1);
        s.shoot(25);
        s.assertDone();
        assertEquals(4, s.shotsIntoUpCell);
    }

    /** Imperfect camera: 0.4 in of random noise on every tag position, 1 frame in 5 with no tags. */
    @Test
    public void visionNoiseAndFrameDropoutsDoNotBreakTheVolley() {
        ShootWorld s = redAtC1();
        s.visionNoiseIn = 0.4;
        s.dropoutRate = 0.2;
        s.shoot(40);
        s.assertAllScored();
    }

    /** The robot is at the scoring pose, about to feed. */
    @Test
    public void theFlywheelTargetComesFromTheShotTableForTheActualRange() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(25, FEED);
        CellSpec cell = s.field.cell(Alliance.RED, Side.AUDIENCE);
        double range = ShotGeometry.rangeTo(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn,
                cell.originX, cell.originY);
        // 25 tps is loose: the controller uses the camera's range, this test the true pose (about 3 to 4 in of range, 6 to 8 tps per inch).
        assertEquals(s.table.velocityAt(range), s.last.flywheelTargetTps, 25.0);
    }

    /**
     * Runs the first volley (4 balls, the 3rd tips the HIVE) with a 0.5 s ball flight and a cell swing of {@code swingSec} seconds.
     * Ends at DONE, or when the controller has seen the tip and leaves FEED to plan the drive to the OTHER cell.
     */
    private static ShootWorld volleyWithAFlightAndASwing(double swingSec) {
        ShootWorld s = redAtC1();
        s.tipAfterHits = 3;
        s.flightSec = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        s.swingSec = swingSec;
        s.feedSecPerBall = 0.7;
        s.held = true;
        boolean fed = false;
        while (s.t < 30.0) {
            s.step();
            AutoShootController.State state = s.controller.state();
            fed |= state == AutoShootController.State.FEED;
            if (state == DONE || state == FAULT || (fed && (state == AutoShootController.State.PLAN || state == AutoShootController.State.APPROACH))) {
                break;
            }
        }
        return s;
    }

    /** First volley (4 balls, 3rd tips the HIVE) at a slow cell (reached in 0.5 s, swings 1.2 s) and a fast cell (swings 0.2 s). */
    @Test
    public void theSpareBallIsLaunchedIntoTheSwingingCellUnlessTheHiveSwingsFast() {
        ShootWorld slow = volleyWithAFlightAndASwing(1.2);
        assertEquals("ended in " + slow.controller.state() + " " + (slow.last == null ? "" : slow.last.message), DONE, slow.controller.state());
        assertEquals("the 3 balls that tip it landed in the UP cell", 3, slow.shotsIntoUpCell);
        assertEquals("the 4th went into the cell while it was swinging down", 1, slow.shotsIntoSwingingCell);
        assertEquals(4, slow.shotsFired);
        assertEquals("the hopper is empty: the spare is spent", 0, slow.balls);
        assertEquals("no ball at a cell that was already down", 0, slow.shotsAtDownCell);

        ShootWorld fast = volleyWithAFlightAndASwing(0.2);
        assertEquals(3, fast.shotsIntoUpCell);
        assertEquals("the feeder stopped before the 4th ball", 0, fast.shotsIntoSwingingCell);
        assertEquals(3, fast.shotsFired);
        assertEquals("the spare is kept", 1, fast.balls);
        assertEquals(0, fast.shotsAtDownCell);
    }

    /** Same volley, but the ball lands the instant it leaves, the HIVE flips at once and each ball feeds in 0.45 s. */
    @Test
    public void withoutAFlightOrASwingTheTipIsInstantAsBefore() {
        ShootWorld s = redAtC1();
        s.tipAfterHits = 3;
        s.shoot(30);
        s.assertDone();
        assertEquals(0, s.shotsIntoSwingingCell);
        assertTrue("at most one ball toward the cell that just tipped, got " + s.shotsAtDownCell, s.shotsAtDownCell <= 1);
    }

    /** AUTO gives a route pose whose ball exit is 30.5 in from the aim point (under the 31.5 in band), then one at 35 in. */
    @Test
    public void aRoutePoseUnderTheRangeBandLetsThePlannerPick() {
        for (double r : new double[]{30.5, 35.0}) {
            ShootWorld probe = new ShootWorld(Alliance.RED, c1Start());
            CellSpec cell = probe.field.cell(Alliance.RED, Side.AUDIENCE);
            // Ball exit r inches straight out from the aim point, the back pointed at it.
            Pose2 stand = ShotGeometry.poseForLaunchPoint(cell.originX + r * Math.cos(cell.facingHeading),
                    cell.originY + r * Math.sin(cell.facingHeading), cell.originX, cell.originY,
                    probe.plannerCfg.launchForwardIn, probe.plannerCfg.launchLeftIn);
            ShootWorld s = new ShootWorld(Alliance.RED, stand);
            s.ctrlCfg.standPose = stand;
            s.held = true;
            s.step();
            ScoringPlanner.Solution sol = s.controller.solution();
            boolean kept = sol.pose.distanceTo(stand) < 1e-6;
            assertTrue(r + " in: range " + sol.rangeIn + " is in the band",
                    sol.rangeIn >= s.plannerCfg.rangeMinIn - 1e-6 && sol.rangeIn <= s.plannerCfg.rangeMaxIn + 1e-6);
            assertEquals(r + " in: route spot kept only inside the band", r > s.plannerCfg.rangeMinIn, kept);
        }
    }

    /** TeleOp (feedUntilRelease), only 2 balls, RT held 20 s: far past the hopper-empty time and the volley time limit. */
    @Test
    public void teleOpKeepsFeedingUntilReleaseWithAnEmptyHopper() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.balls = 2;
        s.shoot(20);
        assertEquals(s.last.message, FEED, s.controller.state());
        assertTrue("feeder still on", s.last.feederOn);
        assertEquals(2, s.shotsFired);
        s.held = false;
        s.step();
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        assertFalse(s.last.feederOn);
    }

    /** TeleOp (feedUntilRelease), 4 balls, RT held 25 s. */
    @Test
    public void teleOpBuzzesOnceAtFourShotsAndKeepsFeeding() {
        ShootWorld s = teleOpAtC1();
        int doneCues = 0;
        while (s.t < 25 && s.controller.state() != FAULT) {
            s.step();
            if (s.last.cue == AutoShootController.Cue.DONE) {
                doneCues++;
            }
        }
        assertEquals(s.last.message, FEED, s.controller.state());
        assertEquals(4, s.shotsFired);
        assertEquals(4, s.controller.shotsFired());
        assertEquals(1, doneCues);
        assertTrue(s.last.message, s.last.message.contains("4 counted: let go when empty"));
    }

    /** TeleOp (feedUntilRelease), the flywheel only reaches half speed, RT held 30 s (past SPINUP_TIMEOUT_SEC). */
    @Test
    public void teleOpWaitsForTheFlywheelInsteadOfTimingOut() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.flyMaxFrac = 0.5;
        s.shoot(30);
        assertEquals(s.last.message, FEED, s.controller.state());
        assertFalse(s.last.feederOn);
        assertEquals(0, s.shotsFired);
        assertEquals("Waiting: flywheel speeding up", s.last.message);
    }

    /** The gate's still limits used by these tests: speed (in/s), turn rate (deg/s), time (s); never above the feeder's limits. */
    private static double stillSpeed() {
        return Math.min(BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S);
    }

    private static double stillTurn() {
        return Math.min(BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
    }

    /** True if the robot's speed and turn rate (what the controller reads on the next step) are inside the gate's still limits. */
    private static boolean stillNow(ShootWorld s) {
        return Math.hypot(s.vx, s.vy) <= stillSpeed() && Math.toDegrees(Math.abs(s.omega)) <= stillTurn();
    }

    /** RED robot at the C1 start, RT held through a full volley, then let go. */
    @Test
    public void theGateOpensOnlyWhileStillAndTheFeederWaitsForIt() {
        ShootWorld s = redAtC1();
        s.held = true;
        double stillSince = Double.NaN;
        boolean wasOpen = false;
        double lastOpenedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < 25 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            boolean still = stillNow(s);
            s.step();
            stillSince = !still ? Double.NaN : Double.isNaN(stillSince) ? s.t : stillSince;
            if (s.last.gateOpen) {
                assertTrue("the gate opens only in ALIGN or FEED: " + s.last.state,
                        s.last.state == ALIGN || s.last.state == FEED);
                if (!wasOpen) {
                    lastOpenedAt = s.t;
                    assertTrue("opens only after standing still for STILL_SEC (t = " + s.t + ")",
                            !Double.isNaN(stillSince) && s.t - stillSince >= BioBuzzConstants.Gate.STILL_SEC - 1e-9);
                }
            }
            if (s.last.feederOn && Double.isNaN(firstFeedAt)) {
                firstFeedAt = s.t;
                assertTrue("the feeder never runs with the gate closed", s.last.gateOpen);
                assertTrue("the feeder runs only at speed", s.last.flywheelAtSpeed);
                assertGateHadTime(lastOpenedAt, firstFeedAt);
            }
            wasOpen = s.last.gateOpen;
        }
        s.assertDone();
        assertFalse("DONE closes the gate", s.last.gateOpen);
        assertFalse(Double.isNaN(firstFeedAt));
        assertEquals(4, s.shotsIntoUpCell);

        ShootWorld t = redAtC1();
        t.ctrlCfg.feedUntilRelease = true;
        t.held = true;
        t.step();
        while (t.t < 25 && !t.last.feederOn) {
            t.step();
        }
        assertTrue(t.last.gateOpen);
        t.held = false;
        t.step();
        assertFalse("let go: the gate closes", t.last.gateOpen);
        assertFalse(t.last.feederOn);
    }

    /** TeleOp RT held from C1. */
    @Test
    public void aTeleOpShotWaitsWhileTheRobotStillMoves() {
        ShootWorld s = teleOpAtC1();
        while (s.t < 25 && s.controller.state() != ALIGN && s.controller.state() != FEED) {
            s.step();
        }
        double pushEnd = s.t + 1.5;
        int tick = 0;
        while (s.t < pushEnd) {
            s.vx = (tick++ / 10) % 2 == 0 ? 6.0 : -6.0;    // in/s, back and forth so it stays near its spot
            s.step();
            assertFalse("moving: the gate stays closed (t = " + s.t + ")", s.last.gateOpen);
            assertFalse("moving: no feed", s.last.feederOn);
        }
        double openedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < pushEnd + 10 && Double.isNaN(firstFeedAt)) {
            s.step();
            if (s.last.gateOpen && Double.isNaN(openedAt)) {
                openedAt = s.t;
            }
            if (s.last.feederOn) {
                firstFeedAt = s.t;
            }
        }
        assertFalse("it shoots once it stands still", Double.isNaN(firstFeedAt));
        assertTrue("opens STILL_SEC after the push at the earliest", openedAt - pushEnd >= BioBuzzConstants.Gate.STILL_SEC - 1e-9);
        assertGateHadTime(openedAt, firstFeedAt);
    }

    /** RT held from C1. */
    @Test
    public void aPushBeforeTheFirstPollenClosesTheGateAndTheOpeningStartsOver() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.step();
        while (s.t < 25 && !s.last.gateOpen) {
            s.step();
        }
        assertTrue("the gate opened early", s.last.gateOpen);
        assertFalse("no POLLEN fed yet", s.last.feederOn);
        assertEquals(0, s.shotsFired);
        for (int i = 0; i < 5; i++) {
            s.vx = 6.0;
            s.step();
            assertFalse("pushed before the first POLLEN: closed", s.last.gateOpen);
            assertFalse(s.last.feederOn);
        }
        double reopenedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        double end = s.t + 15;
        while (s.t < end && Double.isNaN(firstFeedAt)) {
            s.step();
            if (s.last.gateOpen && Double.isNaN(reopenedAt)) {
                reopenedAt = s.t;
            }
            if (!s.last.gateOpen) {
                reopenedAt = Double.NaN;            // closed again: the next opening counts
            }
            if (s.last.feederOn) {
                firstFeedAt = s.t;
            }
        }
        assertFalse(Double.isNaN(firstFeedAt));
        assertGateHadTime(reopenedAt, firstFeedAt);
    }

    /** RT held from C1; the gate opened early in ALIGN, then one loop with no trusted speed (a Pinpoint fault). */
    @Test
    public void anOdometryFaultWhileAimingClosesAnEarlyGate() {
        assertOneBadLoopWhileAimingClosesAnEarlyGate(false);
    }

    /** As above, but the bad loop has no speed reading at all (NaN speed and turn rate) while the odometry says it works. */
    @Test
    public void noSpeedReadingWhileAimingClosesAnEarlyGate() {
        assertOneBadLoopWhileAimingClosesAnEarlyGate(true);
    }

    /** One loop with no trusted speed in ALIGN after an early opening: {@code nan} = NaN speeds, else motionKnown false. */
    private static void assertOneBadLoopWhileAimingClosesAnEarlyGate(boolean nan) {
        ShootWorld s = redAtC1();
        s.held = true;
        s.step();
        while (s.t < 25 && !(s.last.gateOpen && s.last.state == ALIGN)) {
            s.step();
        }
        assertTrue("the gate opened early in ALIGN", s.last.gateOpen && s.last.state == ALIGN);
        s.motionKnown = nan;
        s.speedUnknown = nan;
        s.step();
        s.motionKnown = true;
        s.speedUnknown = false;
        if (s.last.state == ALIGN) {
            assertFalse("no speed reading while aiming: closed", s.last.gateOpen);
        }
        double reopenedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < 25 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            if (!s.last.gateOpen) {
                reopenedAt = Double.NaN;
            } else if (Double.isNaN(reopenedAt)) {
                reopenedAt = s.t;
            }
            if (s.last.feederOn && Double.isNaN(firstFeedAt)) {
                firstFeedAt = s.t;
                assertGateHadTime(reopenedAt, firstFeedAt);
            }
        }
        s.assertDone();
        assertEquals(4, s.shotsIntoUpCell);
    }

    /** RED from C1, RT held: the flywheel spins up during the approach and the aim, so it may be at speed when FEED starts. */
    @Test
    public void theGateNeverHoldsTheFirstPollenLongerThanThePlanCounts() {
        ShootWorld s = redAtC1();
        s.held = true;
        double feedStart = Double.NaN;
        double atSpeedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < 25 && Double.isNaN(firstFeedAt) && s.controller.state() != FAULT) {
            s.step();
            if (s.last.state == FEED && Double.isNaN(feedStart)) {
                feedStart = s.t;
            }
            if (s.last.state == FEED && s.last.flywheelAtSpeed && Double.isNaN(atSpeedAt)) {
                atSpeedAt = s.t;
            }
            if (s.last.feederOn) {
                firstFeedAt = s.t;
            }
        }
        assertFalse(Double.isNaN(firstFeedAt));
        double planWait = new TimingModel().gateWaitSeconds(1e9);
        double latest = Math.max(feedStart + planWait, atSpeedAt) + 2 * ShootWorld.DT + 1e-9;
        assertTrue("first feed " + firstFeedAt + " s, FEED start " + feedStart + " s, at speed " + atSpeedAt + " s, plan gate wait "
                + planWait + " s", firstFeedAt <= latest);
    }

    /** The heading (rad) that points the shooter of the TRUE pose this many degrees off the UP cell's aim point. */
    private static double headingOffAim(ShootWorld s, double offDeg) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return ShotGeometry.aimHeading(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn, cell.originX, cell.originY)
                + Math.toRadians(offDeg);
    }

    /** Holds the robot still, turned {@code offDeg} off the aim (as a pinning robot would), for {@code seconds}; counts ARRIVED cues. */
    private static int pinOffAim(ShootWorld s, double offDeg, double seconds) {
        int arrived = 0;
        double end = s.t + seconds;
        while (s.t < end - 1e-9) {
            s.heading = headingOffAim(s, offDeg);
            s.vx = 0.0;
            s.vy = 0.0;
            s.omega = 0.0;
            s.step();
            if (s.last.cue == AutoShootController.Cue.ARRIVED) {
                arrived++;
            }
        }
        return arrived;
    }

    /** TeleOp (feedUntilRelease), RT held. */
    @Test
    public void aTeleOpReaimKeepsTheGateOpenAndGivesNoArrivedBuzz() {
        ShootWorld s = teleOpAtC1();
        while (s.t < 25 && s.shotsFired < 2) {
            s.step();
        }
        assertEquals(s.last.message, FEED, s.controller.state());
        assertTrue("the gate is open mid-volley", s.last.gateOpen);
        int arrived = pinOffAim(s, 6.0, 0.5);
        assertEquals("aim lost 0.5 s: aims again. " + s.last.message, ALIGN, s.controller.state());
        assertTrue("re-aim: the gate stays open", s.last.gateOpen);
        assertFalse("re-aim: feeder off", s.last.feederOn);
        assertEquals("re-aim: no ARRIVED buzz", 0, arrived);
        s.run(10, FAULT);
        assertEquals(4, s.shotsFired);
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertEquals(s.last.message, FEED, s.controller.state());
    }

    /** TeleOp (feedUntilRelease), RT held. */
    @Test
    public void aPinnedTeleOpReaimWaitsInsteadOfFaulting() {
        ShootWorld s = teleOpAtC1();
        while (s.t < 25 && s.shotsFired < 2) {
            s.step();
        }
        assertEquals(s.last.message, FEED, s.controller.state());
        pinOffAim(s, 6.0, 4.0);
        assertFalse("pinned: no fault. " + s.last.message, s.visited.contains(FAULT));
        assertTrue("still shooting: " + s.controller.state(),
                s.controller.state() == ALIGN || s.controller.state() == FEED);
        assertTrue("the flywheel keeps its shot speed", s.last.flywheelTargetTps > 0.9 * s.table.velocityAt(39.0));
        s.run(10, FAULT);
        assertEquals(4, s.shotsFired);
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
    }

    /**
     * Runs to DONE or FAULT (up to {@code seconds}); returns the seconds the feeder was on. The ending loop counts its 20 ms in the
     * controller but shows the feeder off, so this is one loop (ShootWorld.DT) under the controller's own feeder time.
     */
    private static double feederSecondsToTheEnd(ShootWorld s, double seconds) {
        double on = 0.0;
        double end = s.t + seconds;
        while (s.t < end && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            if (s.last.feederOn) {
                on += ShootWorld.DT;
            }
        }
        return on;
    }

    /** AUTO volley, an empty robot (an empty FLOWER collect): the feeder runs and no dip ever comes. */
    @Test
    public void anEmptyRobotEndsTheVolleyAfterTheFirstBallWait() {
        ShootWorld s = redAtC1();
        s.balls = 0;
        s.held = true;
        double on = feederSecondsToTheEnd(s, 25);
        double wait = s.ctrlCfg.emptyAfterLastShotSec + 0.5;
        s.assertDone();
        assertTrue("ended empty", s.controller.endedEmpty());
        assertEquals(0, s.shotsFired);
        assertTrue("feeder ran " + on + " s, wait " + wait + " s",
                on >= wait - ShootWorld.DT - 1e-9 && on <= wait + ShootWorld.DT + 1e-9);
    }

    /** AUTO volley, one slow first POLLEN: it leaves after 1.6 s of feeder time (just inside the 1.7 s wait). */
    @Test
    public void aSlowFirstBallJustInsideTheWaitStillCounts() {
        ShootWorld s = redAtC1();
        s.balls = 1;
        s.feedSecPerBall = 1.6;
        s.held = true;
        double on = feederSecondsToTheEnd(s, 25);
        double expected = 1.6 + s.ctrlCfg.emptyAfterLastShotSec;
        s.assertDone();
        assertEquals(1, s.shotsFired);
        assertEquals(1, s.controller.shotsFired());
        assertTrue("ended empty", s.controller.endedEmpty());
        assertTrue("feeder ran " + on + " s, expected about " + expected + " s",
                on >= expected - ShootWorld.DT - 1e-9 && on <= expected + 2 * ShootWorld.DT + 1e-9);
    }

    /** After a collect (emptyBetweenBallsSec 2.0 s) the 2nd ball takes 1.8 s, longer than emptyAfterLastShotSec (1.2 s). */
    @Test
    public void theBetweenBallsWindowAfterACollectWaitsForASlowBall() {
        for (double between : new double[]{2.0, 0.0}) {
            ShootWorld s = redAtC1();
            s.ctrlCfg.emptyBetweenBallsSec = between;
            s.balls = 2;
            s.feedSecPerBall = 0.45;
            s.held = true;
            double end = s.t + 25;
            double sinceShot = 0.0;
            while (s.t < end && s.controller.state() != DONE && s.controller.state() != FAULT) {
                int before = s.shotsFired;
                s.step();
                s.feedSecPerBall = s.shotsFired == 1 ? 1.8 : 0.45;     // the 2nd ball is slow
                sinceShot = s.shotsFired > before ? 0.0 : sinceShot + (s.last.feederOn ? ShootWorld.DT : 0.0);
            }
            s.assertDone();
            assertTrue("ended empty", s.controller.endedEmpty());
            double window = between > 0.0 ? between : s.ctrlCfg.emptyAfterLastShotSec;
            assertEquals("between " + between + ": shots", between > 0.0 ? 2 : 1, s.controller.shotsFired());
            assertTrue("between " + between + ": fed " + sinceShot + " s after the last ball, window " + window + " s",
                    sinceShot >= window - 3 * ShootWorld.DT && sinceShot <= window + 3 * ShootWorld.DT);
        }
    }

    /** After a collect: 4 POLLEN at a slow 1.4 s each, 5.6 s of feeding, past the "dips missed" cap (5 x FEED_SECONDS_PER_SHOT). */
    @Test
    public void aSlowFourBallVolleyAfterACollectIsNotCutByTheDipsMissedCap() {
        for (boolean afterCollect : new boolean[]{true, false}) {
            ShootWorld s = redAtC1();
            s.ctrlCfg.firstBallMoreSec = afterCollect ? 1.5 : 0.0;
            s.ctrlCfg.emptyBetweenBallsSec = afterCollect ? 2.0 : 0.0;
            s.balls = 4;
            s.feedSecPerBall = 1.4;
            s.held = true;
            double on = feederSecondsToTheEnd(s, 25);
            s.assertDone();
            if (afterCollect) {
                assertEquals(4, s.shotsFired);
                assertEquals(4, s.controller.shotsFired());
                assertFalse("ended empty after " + on + " s of feeding", s.controller.endedEmpty());
                assertTrue("fed " + on + " s, past the 4.5 s cap", on > 5 * BioBuzzConstants.Shooter.FEED_SECONDS_PER_SHOT);
            } else {
                assertEquals(1, s.controller.shotsFired());
                assertTrue("ended empty", s.controller.endedEmpty());
            }
        }
    }
}
