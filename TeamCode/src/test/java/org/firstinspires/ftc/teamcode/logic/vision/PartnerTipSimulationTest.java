package org.firstinspires.ftc.teamcode.logic.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;

/**
 * Closed-loop test of a partner-tips-first route: the robot waits at the HIVE rear; the partner tips at 4 s, 12 s, 20 s or never.
 * Asserts: no POLLEN before the camera confirms the cell UP (G417); a late or no tip skips the volley but still ends in AUTO.
 */
public class PartnerTipSimulationTest {
    /** Time the cell must be seen UP and steady before the tip counts, in s. */
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
    /** Simulation step, in s. */
    private static final double DT = 0.02;
    /** Time between camera frames, in s. */
    private static final double FRAME_PERIOD = 0.04;
    /** Latest allowed end of the route, in s (AUTO length minus the safety margin). */
    private static final double BUDGET = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
    /** How long the HIVE swings up before it is at rest, in s (its tags blink in and out of view). */
    private static final double SWING_SEC = 1.2;

    /** Park pose, in inches: back edge 2 in off the red wall, middle of the LOADING ZONE, so LEAVE is kept too (QA21). */
    private static final double PARK_X = BioBuzzConstants.Robot.REAR_EXTENT_IN + 2.0;
    private static final double PARK_Y = 106.0;

    /** The route under test: wait for the tip (up to {@code giveUp}, in s), fire 4 at the cell that comes up, then leave and PARK. */
    private static AutoRoute route(double giveUp) {
        return AutoRoute.builder("partner_rear").start(61.5, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().waitForTip(giveUp).shootUp(61.5, 130.0, 90, 4).driveConstant(61.5, 112.0, 90).driveLinear(PARK_X, PARK_Y, 0.0)
                .park(PARK_X, PARK_Y, 0.0).build();
    }

    /** What a run produced. */
    private static final class Result {
        /** Route-clock times at which a POLLEN left the robot, in s. */
        final List<Double> shotTimes = new ArrayList<Double>();
        /** POLLEN fired while the HIVE was not yet at rest (a foul). */
        int firedBeforeTheTipWasDone;
        /** Route time the camera confirmed the tip, in s; NaN if never. */
        double confirmedAt = Double.NaN;
        TipWait.Outcome outcome;
        /** Route time the safe steps (leave the wall, PARK) were finished, in s. */
        double safeStepDoneAt;
        /** True if the robot ended parked in the LOADING ZONE, off every wall (it earns LEAVE and PARK). */
        boolean parked;
    }

    /** One simulated match from the start of the wait to the end of the safe step (dropouts use a fixed seed). */
    private static Result run(double tipDoneAt, boolean cameraDead, double dropoutRate, double giveUp) {
        return run(tipDoneAt, cameraDead, dropoutRate, giveUp, 5);
    }

    /** Same, with the seed of the random dropouts given. */
    private static Result run(double tipDoneAt, boolean cameraDead, double dropoutRate, double giveUp, long seed) {
        FieldModel field = new FieldModel();
        CameraModel camera = CameraModel.fromConstants();
        ClusterAnalyzer analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        HiveTracker tracker = new HiveTracker(field, Alliance.RED, HiveTracker.Config.fromConstants());
        TipConfirmation confirmation = new TipConfirmation(tracker, Side.REAR, TipConfirmation.Config.fromConstants());

        // from the route analysis: give-up deadline, move to the volley pose, safe-step times with and without the volley
        AutoRoute route = route(giveUp);
        RouteAnalysis plan = route.analyze();
        double deadline = plan.effectiveGiveUpSec(plan.step(1));
        RouteAnalysis.StepInfo volleyStep = plan.step(2);
        double approachSec = volleyStep.launchSec - volleyStep.startSec;
        RouteAnalysis giveUpPlan = plan.giveUpPlan();
        double safeAfterVolley = plan.totalSeconds() - volleyStep.endSec();
        double safeAfterGiveUp = giveUpPlan.totalSeconds() - giveUpPlan.step(2).endSec();
        TipWait wait = new TipWait(confirmation, deadline);

        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        Pose2 pose = RouteShotGeometry.nominalPose(rear);              // where the camera looks from
        Random rng = new Random(seed);
        Result out = new Result();

        double t = 0.0;
        double lastFrameAt = -1.0;
        int frameIndex = 0;
        double volleyStartsAt = Double.NaN;
        int fired = 0;
        while (t < 60.0) {
            t += DT;
            // ---- the camera
            VisionFrame frame;
            if (cameraDead) {
                frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, t);
            } else {
                boolean newFrame = t - lastFrameAt >= FRAME_PERIOD - 1e-9;
                List<TagObservation> tags = new ArrayList<TagObservation>();
                if (newFrame) {
                    lastFrameAt = t;
                    frameIndex++;
                    boolean atRest = t >= tipDoneAt;
                    // swinging: in view two frames of three, never in the last one before rest (no early confirm); at rest: always in view
                    boolean swinging = !atRest && t >= tipDoneAt - SWING_SEC && t < tipDoneAt - FRAME_PERIOD;
                    boolean visible = atRest || (swinging && frameIndex % 3 != 0);
                    if (visible && rng.nextDouble() >= dropoutRate) {
                        for (int i = 0; i < rear.tagCount(); i++) {
                            double wx = rear.tagFieldX(i);
                            double f = pose.forwardOf(wx, rear.tagRowY);
                            double l = pose.leftOf(wx, rear.tagRowY);
                            double u = rear.tagRowZ;
                            double[] tt = camera.txTyOf(f, l, u);
                            tags.add(TagObservation.withPosition(rear.baseTagId + i, tt[0], tt[1], 0.4, camera.azimuthOf(tt[0], tt[1]), f, l, u));
                        }
                    }
                }
                frame = new VisionFrame(VisionFrame.Status.OK, newFrame, 0.05, t, tags);
            }
            List<ClusterView> views = analyzer.analyze(Alliance.RED, pose.heading, frame.tags);
            tracker.update(t, frame, views, Side.REAR);

            // ---- the robot: wait, volley only if the tip was confirmed in time, then the safe step
            if (wait.outcome() == TipWait.Outcome.WAITING) {
                wait.update(t, frame, views);
                if (wait.volleyMayStart()) {
                    out.confirmedAt = confirmation.confirmedAtSec();
                    volleyStartsAt = t + approachSec;
                } else if (wait.gaveUp()) {
                    out.safeStepDoneAt = t + safeAfterGiveUp;
                }
            }
            if (wait.volleyMayStart() && !Double.isNaN(volleyStartsAt)) {
                // aim and spin-up, then one POLLEN per feed time
                double next = volleyStartsAt + BioBuzzConstants.Auto.AIM_SPINUP_SEC + (fired + 1) * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
                if (fired < 4 && t >= next - 1e-9) {
                    fired++;
                    out.shotTimes.add(t);
                    if (t < tipDoneAt) {
                        out.firedBeforeTheTipWasDone++;
                    }
                    if (fired == 4) {
                        out.safeStepDoneAt = t + safeAfterVolley;
                    }
                }
            }
            if (out.safeStepDoneAt > 0.0 && t >= out.safeStepDoneAt) {
                break;
            }
        }
        out.outcome = wait.outcome();
        // the plan followed: normal after a confirmed tip, otherwise the give-up plan (no volley)
        RouteAnalysis followed = out.outcome == TipWait.Outcome.CONFIRMED ? plan : giveUpPlan;
        out.parked = followed.park() && followed.leave();
        return out;
    }

    /**
     * Situation: the test route with give-up times 16 s and 20 s.
     * Expected: runnable, no "never confirmed" complaint; it parks with LEAVE, and the give-up plan earns the same points.
     */
    @Test
    public void theRouteUnderTestIsLegalAndItsSafePointsDoNotDependOnTheTip() {
        // the route is valid: no ERROR, and no complaint about the tip never coming
        for (double giveUp : new double[] {16.0, 20.0}) {
            List<Issue> issues = RouteValidator.check(route(giveUp));
            assertTrue(issues.toString(), RouteValidator.isRunnable(issues));
            for (Issue i : issues) {
                assertFalse(i.toString(), i.message.contains("never confirmed"));
            }
        }
        RouteAnalysis plan = route(20.0).analyze();
        assertTrue(plan.park() && plan.leave());
        assertTrue("the give-up plan earns the same safe points: " + plan.giveUpPlan().points(), plan.giveUpPlan().points() == plan.points());
    }

    // ---- partner tips at 4 s, 12 s, 20 s or never ----

    /**
     * Situation: the partner tips at 4 s.
     * Expected: confirmed within a few frames after tip + settle time; 4 POLLEN, all after it; safe step in time; parked.
     */
    @Test
    public void aTipAt4SecondsIsConfirmedAfterTheSettleTimeAndOnlyThenTheVolleyStarts() {
        double tipAt = 4.0;
        Result r = run(tipAt, false, 0.0, 20.0);
        assertEquals(TipWait.Outcome.CONFIRMED, r.outcome);
        assertEquals("four POLLEN", 4, r.shotTimes.size());
        assertTrue("confirmed no earlier than the tip is done plus the settle time: " + r.confirmedAt, r.confirmedAt >= tipAt + SETTLE - 1e-9);
        assertTrue("and within a few camera frames of it: " + r.confirmedAt, r.confirmedAt <= tipAt + SETTLE + 0.2);
        assertEquals("not one POLLEN before the camera had confirmed it", 0, r.firedBeforeTheTipWasDone);
        for (double shot : r.shotTimes) {
            assertTrue("a POLLEN left at " + shot + " s, before the confirmation at " + r.confirmedAt, shot > r.confirmedAt);
        }
        assertTrue(r.safeStepDoneAt <= BUDGET);
        assertTrue("parked in the zone with LEAVE too", r.parked);
    }

    /**
     * Situation: the partner tips at 12 s.
     * Expected: confirmed after tip + settle time; 4 POLLEN, none early; safe step in time.
     */
    @Test
    public void aTipAt12SecondsIsHandledTheSameWay() {
        Result r = run(12.0, false, 0.0, 20.0);
        assertEquals(TipWait.Outcome.CONFIRMED, r.outcome);
        assertEquals(4, r.shotTimes.size());
        assertTrue(r.confirmedAt >= 12.0 + SETTLE - 1e-9);
        assertEquals(0, r.firedBeforeTheTipWasDone);
        assertTrue(r.safeStepDoneAt <= BUDGET);
    }

    /**
     * Situation: the partner tips at 20 s; the wait deadline is a little before 20 s.
     * Expected: GAVE_UP, no POLLEN; LEAVE and PARK still done inside AUTO.
     */
    @Test
    public void aTipAt20SecondsComesTooLateSoTheRobotSkipsTheVolleyAndStillFinishesItsSafeStep() {
        // the wait deadline is a little before 20 s (the rest of the route needs time before the AUTO limit)
        Result r = run(20.0, false, 0.0, 20.0);
        assertEquals("gave up before the late tip", TipWait.Outcome.GAVE_UP, r.outcome);
        assertEquals("no POLLEN left the robot", 0, r.shotTimes.size());
        assertTrue("the safe steps (leave the wall, PARK) were done inside the AUTO limit: " + r.safeStepDoneAt, r.safeStepDoneAt > 0.0 && r.safeStepDoneAt <= BUDGET);
        assertTrue("and the robot parks with LEAVE: it gave the volley up, not the points it can always earn", r.parked);
    }

    /**
     * Situation: the partner never tips.
     * Expected: GAVE_UP, no POLLEN, never confirmed; safe step in time; parked.
     */
    @Test
    public void whenThePartnerNeverTipsTheRobotSkipsTheVolleyAndStillFinishesItsSafeStep() {
        Result r = run(Double.POSITIVE_INFINITY, false, 0.0, 20.0);
        assertEquals(TipWait.Outcome.GAVE_UP, r.outcome);
        assertEquals(0, r.shotTimes.size());
        assertTrue("never confirmed", Double.isNaN(r.confirmedAt));
        assertTrue("safe step done at " + r.safeStepDoneAt, r.safeStepDoneAt > 0.0 && r.safeStepDoneAt <= BUDGET);
        assertTrue("the robot still parks", r.parked);
    }

    // ---- no camera, no shot ----

    /**
     * Situation: the cell is up from 4 s but the camera is not connected.
     * Expected: GAVE_UP, no POLLEN, never confirmed; safe step in time; parked.
     */
    @Test
    public void withADeadCameraTheRobotDoesNotShootEvenThoughTheCellReallyIsUp() {
        // the cell is up from 4 s; only the camera is missing
        Result r = run(4.0, true, 0.0, 20.0);
        assertEquals(TipWait.Outcome.GAVE_UP, r.outcome);
        assertEquals("no camera, no shot", 0, r.shotTimes.size());
        assertTrue(Double.isNaN(r.confirmedAt));
        assertTrue(r.safeStepDoneAt > 0.0 && r.safeStepDoneAt <= BUDGET);
        assertTrue("it still parks", r.parked);
    }

    // ---- a flaky camera: nothing is fired before the confirmation ----

    /**
     * Situation: 12 seeds x frame dropouts 10, 30, 60 % x tips at 3 s and 10 s.
     * Expected: no POLLEN before tip + settle time; 4 POLLEN if confirmed, else 0; always in time and parked; both outcomes occur.
     */
    @Test
    public void aCameraThatDropsFramesNeverMakesTheRobotShootBeforeTheTipIsConfirmed() {
        int confirmed = 0;
        int gaveUp = 0;
        for (int seed = 0; seed < 12; seed++) {
            for (double dropout : new double[] {0.1, 0.3, 0.6}) {
                for (double tipAt : new double[] {3.0, 10.0}) {
                    Result r = run(tipAt, false, dropout, 20.0, seed);
                    assertEquals("dropout " + dropout + ", tip at " + tipAt, 0, r.firedBeforeTheTipWasDone);
                    for (double shot : r.shotTimes) {
                        assertTrue(shot > tipAt + SETTLE);
                    }
                    if (r.outcome == TipWait.Outcome.CONFIRMED) {
                        confirmed++;
                        assertEquals(4, r.shotTimes.size());
                    } else {
                        gaveUp++;
                        assertEquals(0, r.shotTimes.size());
                    }
                    assertTrue(r.safeStepDoneAt > 0.0 && r.safeStepDoneAt <= BUDGET);
                    assertTrue(r.parked);
                }
            }
        }
        assertTrue("some runs confirm and some give up: " + confirmed + " / " + gaveUp, confirmed > 0 && gaveUp > 0);
    }

    // ---- route analysis against the closed loop ----

    /**
     * Situation: give-up 16, 20, 28 s; tips 0.15 s before and after the latest tip time the analysis promises.
     * Expected: just before: confirmed, 4 POLLEN, plan and loop agree on the end; just after: GAVE_UP, no POLLEN; both park.
     */
    @Test
    public void theLatestPartnerTipTheAnalysisPromisesIsReallyTheLastOneTheClosedLoopCanUse() {
        for (double giveUp : new double[] {16.0, 20.0, 28.0}) {
            RouteAnalysis plan = route(giveUp).analyze();
            double latest = plan.latestPartnerTipSec();
            assertTrue(giveUp + ": " + latest, latest > 0.0 && latest < giveUp);
            // a tip just before the latest: confirmed, volley fired, done inside the budget
            Result before = run(latest - 0.15, false, 0.0, giveUp);
            assertEquals("giveUp " + giveUp + ", tip " + (latest - 0.15), TipWait.Outcome.CONFIRMED, before.outcome);
            assertEquals(4, before.shotTimes.size());
            assertTrue("done at " + before.safeStepDoneAt + " of " + BUDGET, before.safeStepDoneAt <= BUDGET + 0.2);
            // the plan and the loop agree on when the route ends (within a frame period)
            double planned = RouteAnalysis.ofWithPartnerTipAt(route(giveUp), latest - 0.15).totalSeconds();
            assertEquals("the plan and the closed loop agree on the end of the route", planned, before.safeStepDoneAt, 0.15);
            // a tip just after it: the robot gives up, no volley
            Result after = run(latest + 0.15, false, 0.0, giveUp);
            assertEquals("giveUp " + giveUp + ", tip " + (latest + 0.15), TipWait.Outcome.GAVE_UP, after.outcome);
            assertEquals(0, after.shotTimes.size());
            assertTrue(after.safeStepDoneAt <= BUDGET + 0.2);
            assertTrue(after.parked && before.parked);
        }
    }

    /**
     * Situation: tip times from 0.5 s to 40 s in 1.7 s steps.
     * Expected: never fires before the tip is done; 4 POLLEN only if confirmed; always finishes in time, parks, and leaves WAITING.
     */
    @Test
    public void aSweepOfTipTimesNeverFiresIntoACellThatIsNotAtRestAndAlwaysFinishesInTime() {
        for (double tipAt = 0.5; tipAt <= 40.0; tipAt += 1.7) {
            Result r = run(tipAt, false, 0.0, 20.0);
            assertEquals("tip at " + tipAt, 0, r.firedBeforeTheTipWasDone);
            assertTrue("tip at " + tipAt + ": done at " + r.safeStepDoneAt, r.safeStepDoneAt > 0.0 && r.safeStepDoneAt <= BUDGET + 0.2);
            assertEquals("tip at " + tipAt, r.outcome == TipWait.Outcome.CONFIRMED ? 4 : 0, r.shotTimes.size());
            assertTrue("tip at " + tipAt + ": it parks whether or not it fired", r.parked);
            assertFalse(r.outcome == TipWait.Outcome.WAITING);
        }
    }
}
