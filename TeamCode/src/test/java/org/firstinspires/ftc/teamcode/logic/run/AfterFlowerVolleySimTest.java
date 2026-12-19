package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * The volley after a FLOWER collect on the simulated robot (field 2026-12-18: the second volley fed 1.7 s with no dip and ended "the
 * hopper ran empty after 0 counted shot(s)" with all 4 POLLEN still inside; the log audit: 2 more ended 1.18-1.19 s after a counted
 * shot). Route 1 (pre-loads, the red-wall FLOWER, its POLLEN into the cell that came up), RED and BLUE; route 2 for the GARDEN. A
 * volley holding POLLEN from a collect waits Shooter.AFTER_FLOWER_FIRST_BALL_EXTRA_SEC longer for its first ball and
 * Shooter.AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC between balls, and runs the intake IN while it feeds until the counted shots reach the
 * POLLEN it held; the pre-load volley keeps the old rules and the intake off. Also: a hopper that ran empty with a missed dip still
 * counts the missed ball in the HIVE count.
 */
public class AfterFlowerVolleySimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC + 1.0;
    /** The no-first-ball window of a volley without FLOWER POLLEN (s): Shooter.EMPTY_AFTER_LAST_SHOT_SEC + 0.5. */
    private static final double OLD_WINDOW_SEC = BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC + 0.5;
    /** The window after a FLOWER collect (s). */
    private static final double FLOWER_WINDOW_SEC = OLD_WINDOW_SEC + BioBuzzConstants.Shooter.AFTER_FLOWER_FIRST_BALL_EXTRA_SEC;
    /** The between-balls windows (s): a pre-load volley's, and one after a collect. */
    private static final double OLD_BETWEEN_SEC = BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC;
    private static final double COLLECT_BETWEEN_SEC = BioBuzzConstants.Shooter.AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC;
    /** The field gap (s of feeding) between the 2nd and 3rd ball after a collect: longer than the old window, shorter than the new. */
    private static final double SLOW_GAP_SEC = 1.8;
    /** The text of the event a volley after a collect logs at its start. */
    private static final String LONGER_WAIT = "POLLEN from a collect: the first ball gets";

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static RouteAnalysis plan(Alliance a) {
        return RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK).forAlliance(a).analyze();
    }

    /** The step indices of the route's volleys, in order. */
    private static List<Integer> volleys(RouteAnalysis plan) {
        List<Integer> out = new ArrayList<Integer>();
        for (RouteAnalysis.StepInfo s : plan.steps()) {
            if (s.step instanceof Step.Shoot) {
                out.add(s.index);
            }
        }
        return out;
    }

    /** What happened during one volley step. */
    private static final class Volley {
        /** Seconds the feeder ran, and the seconds the intake ran (and of those, with the feeder off). */
        double feederSec;
        double intakeSec;
        double intakeWithoutFeederSec;
        /** Balls that left the robot, and the time of the first one (NaN = none). */
        int shots;
        double firstShotSec = Double.NaN;
        /** Seconds the intake ran later than 0.3 s after the first ball left (the counter has seen it by then). */
        double intakeAfterFirstShotSec;
        /** Seconds the intake ran later than 0.3 s after the last ball left; seconds the feeder ran with the intake off. */
        double intakeAfterLastShotSec;
        double feederWithoutIntakeSec;
        double lastShotSec = Double.NaN;
    }

    /** Watches volley step {@code step} until it is over (or the run is). */
    private static Volley watch(RouteWorld w, int step, double untilSec) {
        return watch(w, step, untilSec, null);
    }

    /**
     * The same; {@code gapSec} (null = none): after the k-th ball of the volley left, the next one needs {@code gapSec[k]} s of feeding
     * (NaN = the sim's usual pace).
     */
    private static Volley watch(RouteWorld w, int step, double untilSec, double[] gapSec) {
        Volley v = new Volley();
        double usual = w.feedSecPerBall;
        while (w.t < untilSec && !w.executor.finished() && w.executor.stepIndex() <= step) {
            int before = w.shotTimes.size();
            w.tick();
            if (gapSec != null && w.executor.stepIndex() == step && w.shotTimes.size() > before) {
                int k = v.shots + w.shotTimes.size() - before;
                w.feedSecPerBall = k < gapSec.length && !Double.isNaN(gapSec[k]) ? gapSec[k] : usual;
            }
            if (w.executor.stepIndex() != step) {
                continue;
            }
            boolean feeder = w.lastOut.feederOn;
            boolean intake = w.lastOut.intakeOn;
            v.feederSec += feeder ? RouteWorld.DT : 0.0;
            v.intakeSec += intake ? RouteWorld.DT : 0.0;
            v.intakeWithoutFeederSec += intake && !feeder ? RouteWorld.DT : 0.0;
            v.feederWithoutIntakeSec += feeder && !intake ? RouteWorld.DT : 0.0;
            if (w.shotTimes.size() > before) {
                v.shots += w.shotTimes.size() - before;
                v.lastShotSec = w.t;
                v.intakeAfterLastShotSec = 0.0;    // a later ball: only the time after the last one counts
                if (Double.isNaN(v.firstShotSec)) {
                    v.firstShotSec = w.t;
                }
            }
            if (intake && !Double.isNaN(v.firstShotSec) && w.t > v.firstShotSec + 0.3) {
                v.intakeAfterFirstShotSec += RouteWorld.DT;
            }
            if (intake && !Double.isNaN(v.lastShotSec) && w.t > v.lastShotSec + 0.3) {
                v.intakeAfterLastShotSec += RouteWorld.DT;
            }
        }
        w.feedSecPerBall = usual;
        return v;
    }

    /** Runs to the start of step {@code step}; at the first FLOWER POLLEN taken, the next ball needs {@code firstBallSec} of feeding. */
    private static void runTo(RouteWorld w, int step, double firstBallSec) {
        boolean set = false;
        while (w.t < LIMIT && !w.executor.finished() && w.executor.stepIndex() < step) {
            w.tick();
            if (!set && w.takenFromFlowers > 0 && !Double.isNaN(firstBallSec)) {
                set = true;
                w.feedProgress = w.feedSecPerBall - firstBallSec;   // the POLLEN reach the feeder late (they sat in the hopper)
            }
        }
    }

    private static boolean said(RouteWorld w, String text) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.contains(text)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Situation: after the FLOWER collect the first ball needs 2.5 s of feeding to reach the flywheel (more than the old 1.7 s window,
     * less than the new 3.2 s). Expected: the volley is NOT called empty: every POLLEN fires, the counts agree. The intake runs IN while
     * it feeds for the whole volley (until the 4th shot is counted), never with the feeder off, and is off after the last. Control: with
     * Config.afterFlowerFirstBallExtraSec 0 (the old rule) the same volley ends "empty" with no shot (the field bug).
     */
    @Test
    public void aLateFirstBallAfterAFlowerCollectIsNotCalledEmpty() {
        assertTrue("test premise: 2.5 s is between the windows", OLD_WINDOW_SEC < 2.5 && 2.5 < FLOWER_WINDOW_SEC);
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = plan(a);
            int second = volleys(plan).get(1);
            int wanted = Math.min(((Step.Shoot) plan.step(second).step).count(), GameRules.FLOWER_POLLEN);
            String what = plan.route().id() + "/" + a;
            assertTrue(what + ": test premise: the second volley fires the FLOWER's POLLEN", wanted > 0);

            RouteWorld w = new RouteWorld(plan);
            runTo(w, second, 2.5);
            Volley v = watch(w, second, LIMIT);
            assertEquals(what + ": every FLOWER POLLEN fired", wanted, v.shots);
            assertFalse(what + ": not called empty", said(w, "the hopper ran empty"));
            assertTrue(what + ": logged the longer wait", said(w, LONGER_WAIT));
            assertTrue(what + ": the intake pushed while it fed (" + v.intakeSec + " s)", v.intakeSec >= 2.0);
            // 2026-12-18: the intake carry (Shooter.AUTO_INTAKE_CARRY_TO_VOLLEY) runs it from the FLOWER through the aim and spin-up
            assertTrue(what + ": the intake carried from the FLOWER into the volley", v.intakeWithoutFeederSec > 0.0);
            // the carry keeps the intake on between feeds too, until the last shot is counted
            assertEquals(what + ": the intake pushed whenever the feeder ran", 0.0, v.feederWithoutIntakeSec, 1e-9);
            assertTrue(what + ": still pushing after the first shot (" + v.intakeAfterFirstShotSec + " s)", v.intakeAfterFirstShotSec > 0.0);
            assertEquals(what + ": the intake is off once the last shot is counted", 0.0, v.intakeAfterLastShotSec, 1e-9);
            w.runUntilFinished(LIMIT);
            assertTrue(what + ": finished", w.executor.finished());
            assertEquals(what + ": the runner's POLLEN count is the simulation's", w.balls, w.executor.pollenHeld());
            assertTrue(what + ": never more than 4 POLLEN held (G407)", w.maxHeld <= GameRules.POLLEN_CAPACITY);

            RouteExecutor.Config old = RouteExecutor.Config.fromConstants();
            old.afterFlowerFirstBallExtraSec = 0.0;
            old.intakeCarryToVolley = false;   // the old rule had no intake carry either (2026-12-18)
            RouteWorld o = new RouteWorld(plan, old);
            runTo(o, second, 2.5);
            Volley ov = watch(o, second, LIMIT);
            assertEquals(what + ": control: the old rule fires nothing", 0, ov.shots);
            assertTrue(what + ": control: the old rule calls it empty", said(o, "the hopper ran empty after 0 counted shot(s)"));
            assertEquals(what + ": control: no intake push", 0.0, ov.intakeSec, 1e-9);
        }
    }

    /**
     * Situation: the FLOWER is empty, so the collect takes nothing (the runner still counts 4). Expected: the volley after it feeds for
     * the longer window (Shooter.EMPTY_AFTER_LAST_SHOT_SEC + 0.5 + AFTER_FLOWER_FIRST_BALL_EXTRA_SEC = 3.2 s), intake on the whole time,
     * then ends "the hopper ran empty after 0 counted shot(s)": the robot holds 0 and still finishes the route.
     */
    @Test
    public void aTrulyEmptyCollectStillEndsEmptyAfterTheLongerWindow() {
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = plan(a);
            int second = volleys(plan).get(1);
            String what = plan.route().id() + "/" + a;
            RouteWorld w = new RouteWorld(plan);
            w.emptyAllFlowers();
            runTo(w, second, Double.NaN);
            Volley v = watch(w, second, LIMIT);
            assertEquals(what + ": nothing to fire", 0, v.shots);
            assertTrue(what + ": called empty", said(w, "the hopper ran empty after 0 counted shot(s)"));
            assertEquals(what + ": fed for the longer window", FLOWER_WINDOW_SEC, v.feederSec, 2.5 * RouteWorld.DT);
            // 2026-12-18: plus the intake carry before the feeding (the aim and spin-up); while it fed, it pushed the whole time
            assertEquals(what + ": the intake pushed the whole time it fed", 0.0, v.feederWithoutIntakeSec, 2.5 * RouteWorld.DT);
            assertTrue(what + ": and carried before", v.intakeSec > v.feederSec);
            assertEquals(what + ": holds none after the volley", 0, w.executor.pollenHeld());
            w.runUntilFinished(LIMIT);
            assertTrue(what + ": finished", w.executor.finished());
        }
    }

    /**
     * Situation: the pre-load volley's first ball needs 2.0 s of feeding (more than the old 1.7 s window). Expected: the pre-loads hold
     * no FLOWER POLLEN, so the old rule: it ends "empty" after 1.7 s of feeding, and the intake never runs during the volley.
     */
    @Test
    public void thePreloadVolleyKeepsTheOldWindowAndTheIntakeOff() {
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = plan(a);
            int first = volleys(plan).get(0);
            String what = plan.route().id() + "/" + a;
            RouteWorld w = new RouteWorld(plan);
            w.feedProgress = w.feedSecPerBall - 2.0;
            runTo(w, first, Double.NaN);
            Volley v = watch(w, first, LIMIT);
            assertEquals(what + ": nothing fired in the old window", 0, v.shots);
            assertTrue(what + ": called empty", said(w, "the hopper ran empty after 0 counted shot(s)"));
            assertEquals(what + ": fed for the old window", OLD_WINDOW_SEC, v.feederSec, 2.5 * RouteWorld.DT);
            assertEquals(what + ": no intake during the pre-load volley", 0.0, v.intakeSec, 1e-9);
            assertFalse(what + ": no longer wait", said(w, LONGER_WAIT));
        }
    }

    /**
     * Situation (field audit 2026-12-18, 12:15:44 and 12:24:06: "ran empty" 1.18-1.19 s after a counted shot): after the FLOWER collect
     * the 3rd ball needs 1.8 s of feeding after the 2nd (longer than the old 1.2 s window, shorter than the new 2.0 s). Expected: all 4
     * fire and count, not called empty; the intake pushes whenever the feeder runs until the 4th shot is counted, then is off; the
     * runner holds what the simulation holds. Control: the between-balls window set back to Shooter.EMPTY_AFTER_LAST_SHOT_SEC ends
     * "empty after 2 counted shot(s)" with 2 left inside (the field bug), its line naming the feeder time and the intake.
     */
    @Test
    public void aSlowThirdBallAfterAFlowerCollectStillCounts() {
        assertTrue("test premise: 1.8 s is between the windows", OLD_BETWEEN_SEC < SLOW_GAP_SEC && SLOW_GAP_SEC < COLLECT_BETWEEN_SEC);
        double[] gaps = {Double.NaN, Double.NaN, SLOW_GAP_SEC};          // after the 2nd ball the 3rd needs 1.8 s
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = plan(a);
            int second = volleys(plan).get(1);
            String what = plan.route().id() + "/" + a;
            assertEquals(what + ": test premise: the second volley fires 4", GameRules.FLOWER_POLLEN,
                    Math.min(((Step.Shoot) plan.step(second).step).count(), GameRules.FLOWER_POLLEN));

            RouteWorld w = new RouteWorld(plan);
            runTo(w, second, Double.NaN);
            Volley v = watch(w, second, LIMIT, gaps);
            assertEquals(what + ": all 4 fired", 4, v.shots);
            assertFalse(what + ": not called empty", said(w, "the hopper ran empty"));
            assertTrue(what + ": all 4 counted", said(w, "volley done: 4 shot(s)"));
            assertTrue(what + ": logged the longer wait", said(w, LONGER_WAIT));
            assertEquals(what + ": the intake pushed whenever the feeder ran", 0.0, v.feederWithoutIntakeSec, 1e-9);
            // 2026-12-18: the intake carry (Shooter.AUTO_INTAKE_CARRY_TO_VOLLEY) runs it from the FLOWER through the aim and spin-up,
            // and between feeds, until the last shot is counted
            assertTrue(what + ": the intake carried from the FLOWER into the volley", v.intakeWithoutFeederSec > 0.0);
            assertEquals(what + ": the intake is off once the 4th shot is counted", 0.0, v.intakeAfterLastShotSec, 1e-9);
            assertTrue(what + ": pushed through the slow gap (" + v.intakeSec + " s)", v.intakeSec >= SLOW_GAP_SEC);
            assertEquals(what + ": the runner's POLLEN count is the simulation's", w.balls, w.executor.pollenHeld());
            w.runUntilFinished(LIMIT);
            assertTrue(what + ": finished", w.executor.finished());
            assertEquals(what + ": no other intake push while holding 4 (G407)", 0.0, w.intakeOnWhenFullSec, RouteWorld.DT + 1e-9);

            RouteExecutor.Config old = RouteExecutor.Config.fromConstants();
            old.afterCollectEmptyAfterShotSec = BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC;
            RouteWorld o = new RouteWorld(plan, old);
            runTo(o, second, Double.NaN);
            Volley ov = watch(o, second, LIMIT, gaps);
            assertEquals(what + ": control: 2 fired", 2, ov.shots);
            assertTrue(what + ": control: called empty after 2", said(o, "the hopper ran empty after 2 counted shot(s): the robot holds 0, not 2"));
            assertTrue(what + ": control: the line names the feeder time and the intake", said(o, "s since the last counted shot; intake pushing IN)"));
        }
    }

    /**
     * Situation: the pre-load volley's 3rd ball needs 1.5 s of feeding after the 2nd (longer than the 1.2 s window). Expected: the
     * pre-loads come from no collect, so the old rule: it ends "empty after 2 counted shot(s)" 1.2 s of feeding after the 2nd ball, the
     * intake never runs, and the line says so.
     */
    @Test
    public void thePreloadVolleyKeepsTheOldBetweenBallsWindow() {
        double gap = 1.5;
        assertTrue("test premise: 1.5 s is past the old window", OLD_BETWEEN_SEC < gap);
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = plan(a);
            int first = volleys(plan).get(0);
            String what = plan.route().id() + "/" + a;
            RouteWorld w = new RouteWorld(plan);
            runTo(w, first, Double.NaN);
            Volley v = watch(w, first, LIMIT, new double[]{Double.NaN, Double.NaN, gap});
            assertEquals(what + ": 2 fired in the old window", 2, v.shots);
            assertTrue(what + ": called empty after 2", said(w, "the hopper ran empty after 2 counted shot(s)"));
            assertTrue(what + ": the line names the intake off", said(w, "s since the last counted shot; intake off)"));
            assertEquals(what + ": no intake during the pre-load volley", 0.0, v.intakeSec, 1e-9);
            assertFalse(what + ": no longer wait", said(w, LONGER_WAIT));
        }
    }

    /**
     * Situation: route 2 (pre-loads, the GARDEN's 4, banked at the rear cell), RED and BLUE, the 3rd GARDEN ball needs 1.8 s of feeding
     * after the 2nd. Expected: the same as after a FLOWER: the longer windows, all 4 fire, the intake pushes whenever the feeder runs
     * until the 4th is counted and is off after; the pre-load volley before it has no push.
     */
    @Test
    public void theVolleyAfterAGardenPickupPushesToo() {
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = RouteCatalog.byId(SelfTipRoutes.GARDEN_BANK_PARK).forAlliance(a).analyze();
            List<Integer> shots = volleys(plan);
            String what = plan.route().id() + "/" + a;
            assertTrue(what + ": test premise: a volley after the GARDEN", shots.size() >= 2);
            RouteWorld w = new RouteWorld(plan);
            Volley pre = watchFrom(w, shots.get(0));
            assertEquals(what + ": no push in the pre-load volley", 0.0, pre.intakeSec, 1e-9);
            runTo(w, shots.get(1), Double.NaN);
            assertTrue(what + ": test premise: took GARDEN POLLEN", w.takenFromGarden > 0);
            int held = w.executor.pollenHeld();
            Volley v = watch(w, shots.get(1), LIMIT, new double[]{Double.NaN, Double.NaN, SLOW_GAP_SEC});
            assertEquals(what + ": all fired", held, v.shots);
            assertFalse(what + ": not called empty", said(w, "the hopper ran empty"));
            assertTrue(what + ": logged the longer wait", said(w, LONGER_WAIT));
            assertEquals(what + ": the intake pushed whenever the feeder ran", 0.0, v.feederWithoutIntakeSec, 1e-9);
            assertEquals(what + ": the intake is off once the last shot is counted", 0.0, v.intakeAfterLastShotSec, 1e-9);
            w.runUntilFinished(LIMIT);
            assertEquals(what + ": no other intake push while holding 4 (G407)", 0.0, w.intakeOnWhenFullSec, RouteWorld.DT + 1e-9);
        }
    }

    /** Runs to volley step {@code step} and watches it. */
    private static Volley watchFrom(RouteWorld w, int step) {
        runTo(w, step, Double.NaN);
        return watch(w, step, LIMIT);
    }

    /**
     * Situation: in the volley after the FLOWER collect the shot counter misses the second ball's dip (all 4 leave the robot). Expected:
     * 3 counted, then the hopper runs empty: the robot holds 0, and the HIVE count credits the missed ball too, so it says 4 of our
     * POLLEN are in the cell (what the simulated HIVE got), not 3, and it never logs that its count is short for that volley.
     */
    @Test
    public void aMissedDipStillCountsInTheHiveWhenTheHopperRunsEmpty() {
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = plan(a);
            int second = volleys(plan).get(1);
            int wanted = Math.min(((Step.Shoot) plan.step(second).step).count(), GameRules.FLOWER_POLLEN);
            String what = plan.route().id() + "/" + a;
            assertEquals(what + ": test premise: the second volley fires 4", GameRules.FLOWER_POLLEN, wanted);
            RouteWorld w = new RouteWorld(plan);
            runTo(w, second, Double.NaN);
            int shotsBefore = w.shotTimes.size();
            int oursBefore = w.executor.hiveFill().pollenOurs();
            int eventsBefore = w.executor.events().size();
            boolean armed = false;
            while (w.t < LIMIT && !w.executor.finished() && w.executor.stepIndex() <= second) {
                w.tick();
                if (!armed && w.shotTimes.size() > shotsBefore) {
                    armed = true;
                    w.missNextDip = true;          // the second ball leaves without a dip
                }
            }
            assertEquals(what + ": all 4 left the robot", 4, w.shotTimes.size() - shotsBefore);
            assertTrue(what + ": 3 counted, then empty", said(w, "the hopper ran empty after 3 counted shot(s): the robot holds 0, not 1"));
            assertEquals(what + ": holds none", 0, w.executor.pollenHeld());
            assertEquals(what + ": the HIVE count has all 4 (" + w.executor.hiveFill() + ")", oursBefore + 4, w.executor.hiveFill().pollenOurs());
            // the missed ball is credited before the count is compared with the plan, so no false "short" line for this volley
            for (RouteExecutor.Event e : w.executor.events().subList(eventsBefore, w.executor.events().size())) {
                assertFalse(what + ": " + e.text, e.text.contains("our count is short"));
            }
        }
    }
}
