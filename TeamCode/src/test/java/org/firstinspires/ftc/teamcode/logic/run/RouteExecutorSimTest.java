package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.HeadingMode;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.WiggleTestRobot;
import org.firstinspires.ftc.teamcode.logic.routes.TestRoutes;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotGeometry;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Drives every route the checker accepts, for both alliances, with the real {@link RouteExecutor} on a simulated robot.
 * Checks: 30 s limit, G407 (max 4 POLLEN), UP cells only, field and HIVE limits, late or missing partner tip, dead camera, stuck robot.
 */
public class RouteExecutorSimTest {
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static boolean hasError(AutoRoute route) {
        for (Issue i : RouteValidator.check(route)) {
            if (i.isError()) {
                return true;
            }
        }
        return false;
    }

    /** Every catalog route (both alliances) that the route checker accepts. */
    private static List<AutoRoute> runnableRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                if (!hasError(r)) {
                    out.add(r);
                }
            }
        }
        return out;
    }

    private static RouteWorld worldFor(AutoRoute route) {
        return new RouteWorld(route.analyze());
    }

    private static String name(AutoRoute r) {
        return r.id() + "/" + r.alliance();
    }

    @Test
    public void theCatalogHasRunnableRoutesOfBothFamiliesForBothAlliances() {
        boolean self = false;
        boolean partner = false;
        int red = 0;
        int blue = 0;
        for (AutoRoute r : runnableRoutes()) {
            self |= r.firstTip() == FirstTip.SELF;
            partner |= r.firstTip() == FirstTip.PARTNER;
            red += r.alliance() == Alliance.RED ? 1 : 0;
            blue += r.alliance() == Alliance.BLUE ? 1 : 0;
        }
        assertTrue("a route that we tip first with, and one that the partner tips first with, both without ERROR", self && partner);
        assertTrue(red + " red and " + blue + " blue routes", red >= 3 && red == blue);
    }

    /** What every run must satisfy, whatever the route and whatever the partner does. */
    private static void assertSafeRun(String what, RouteWorld w) {
        assertTrue(what + ": the runner is over (finished or stopped by the clock) at " + w.t + " s: " + w.lastOut.status.line(), w.executor.finished());
        assertTrue(what + ": inside the AUTO limit, ended at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        assertTrue(what + ": never more than 4 POLLEN held (G407), the most was " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertEquals(what + ": the intake never ran while the robot held 4", 0.0, w.intakeOnWhenFullSec, 1e-9);
        assertEquals(what + ": the robot stayed on the field and out of the HIVE and the FLOWER plates; first clip " + w.firstClip, 0, w.clipTicks);
        assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
        assertEquals(what + ": no ball was badly aimed or too slow", 0, w.badShots);
        // One spare POLLEN of a tipping volley may enter the swinging cell (the plan counts it as spent); never more.
        assertTrue(what + ": " + w.shotsIntoSwingingCell + " balls into a swinging cell, the plan allows one per tip of ours", w.shotsIntoSwingingCell <= w.plan.tips());
        assertEquals(what + ": the runner's POLLEN count is the simulation's", w.balls, w.executor.pollenHeld());
    }

    @Test
    public void everyRunnableCatalogRouteFinishesSafelyForBothAlliances() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            w.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r), w);
            assertEquals(name(r) + ": the clock did not have to stop it", "", w.executor.stoppedBy());
            assertTrue(name(r) + ": no problem was recorded: " + w.executor.failures(), w.executor.failures().isEmpty());
            RouteAnalysis a = w.plan;
            // It ends where the plan says (within a few inches: the simulated follower stops short), parked if the plan parks.
            Pose2 planned = a.endPose();
            assertTrue(name(r) + ": ends within 5 in of the planned end " + planned + ", at " + w.pose(), w.pose().distanceTo(planned) < 5.0);
            assertTrue(name(r) + ": fired " + w.shotsFired + ", the plan fires " + a.pollenShot(), w.shotsFired <= a.pollenShot());
            assertTrue(name(r) + ": the volleys it planned happened", a.pollenShot() == 0 || w.shotsFired >= 3);
        }
    }

    /**
     * Situation: every runnable route whose SHOOT steps all name a pose inside the planner's range band, both alliances, partner tip on time.
     * Expected: every ball leaves within 1.5 in of one of those poses, turned at most 15 deg: the planner never moves the robot.
     */
    @Test
    public void aShootStepWithAPoseFiresFromThatPoseNotFromAPlannerSpot() {
        int checked = 0;
        for (AutoRoute r : runnableRoutes()) {
            List<Pose2> poses = new ArrayList<Pose2>();
            boolean allNamed = true;
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                if (info.step instanceof Step.Shoot) {
                    Pose2 p = ((Step.Shoot) info.step).poseOrNull();
                    // A pose outside the band is left to the planner (see the test_second_tip test below).
                    allNamed &= p != null && inPlannerBand(r, p, info.targetSide);
                    poses.add(p);
                }
            }
            if (poses.isEmpty() || !allNamed) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            int seen = 0;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                if (w.shotTimes.size() > seen) {
                    seen = w.shotTimes.size();
                    Pose2 at = w.pose();
                    boolean near = false;
                    for (Pose2 p : poses) {
                        near |= at.distanceTo(p) <= AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN
                                && Math.toDegrees(Angles.distance(at.heading, p.heading)) <= BioBuzzConstants.CameraServo.LEASH_TURN_DEG;
                    }
                    assertTrue(name(r) + ": shot " + seen + " left from " + at + ", not from a route pose " + poses, near);
                    checked++;
                }
            }
        }
        assertTrue("some shots were checked: " + checked, checked > 50);
    }

    /** True if the shooting sequence keeps this route pose: its range (aimed if the turn is safe) is inside the planner's band. */
    private static boolean inPlannerBand(AutoRoute r, Pose2 p, Side target) {
        RouteWorld w = worldFor(r);
        ScoringPlanner planner = new ScoringPlanner(w.field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        return planner.inBand(planner.standAt(p, w.field.cell(r.alliance(), target), p).rangeIn);
    }

    /**
     * Situation: test_second_tip, both alliances, partner tip on time. Its shooting pose is 30.1 in from the aim point, under the 31.5 in band.
     * Expected: 8 shots, each from a range inside the band (not 0.1 in above the shot table's end, where a small camera error refuses them).
     */
    @Test
    public void theSecondTipTestFiresFromInsideTheRangeBand() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(TestRoutes.SECOND_TIP).forAlliance(a);
            RouteWorld w = worldFor(r);
            ScoringPlanner planner = new ScoringPlanner(w.field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
            w.partnerTipAt = r.partnerTipSec();
            int seen = 0;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                if (w.shotTimes.size() > seen) {
                    seen = w.shotTimes.size();
                    CellSpec cell = w.field.cell(a, w.shotSides.get(seen - 1));
                    double range = ShotGeometry.rangeTo(w.pose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                            BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY);
                    assertTrue(name(r) + ": shot " + seen + " from " + range + " in", planner.inBand(range));
                }
            }
            assertEquals(name(r) + ": both volleys fired", 8, seen);
        }
    }

    @Test
    public void theRunTakesTheTimeThePlanSaysWithinTheSlowFollowerOfTheSimulation() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            w.runUntilFinished(LIMIT + 1.0);
            double planned = r.analyze().totalSeconds();
            double took = w.t;
            assertTrue(name(r) + ": planned " + planned + " s, took " + took + " s", took < planned * 1.6 + 2.0);
        }
    }

    private static List<AutoRoute> partnerRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() == FirstTip.PARTNER) {
                out.add(r);
            }
        }
        return out;
    }

    @Test
    public void thePartnerRoutesShootOnlyAfterTheCameraHasSeenTheCellUpForTheSettleTime() {
        assertFalse(partnerRoutes().isEmpty());
        for (AutoRoute r : partnerRoutes()) {
            // The latest tip the plan promises still works; 4 s and 12 s (or the route's own assumed time, if earlier: a TEST route) are inside it.
            int planned = r.analyze().pollenShot();
            for (double tipAt : new double[] {4.0, Math.min(12.0, r.partnerTipSec())}) {
                RouteWorld w = worldFor(r);
                w.partnerTipAt = tipAt;
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", tip at " + tipAt;
                assertSafeRun(what, w);
                assertEquals(what + ": the planned POLLEN were fired", planned, w.shotTimes.size());
                for (double shot : w.shotTimes) {
                    assertTrue(what + ": a POLLEN left at " + shot + " s, before the camera could have seen the cell UP for " + SETTLE + " s after " + tipAt,
                            shot >= tipAt + SETTLE);
                }
                assertEquals(what + ": every ball into the cell that came up", planned, w.shotsIntoUpCell);
                assertFalse(what, w.executor.tipNeverConfirmed());
                assertTrue(what + ": it parked in the zone and kept its LEAVE", w.executor.failures().isEmpty());
                assertParkedInTheZone(what, w);
            }
        }
    }

    @Test
    public void aTipThatComesAfterTheGiveUpDeadlineMakesTheRobotSkipTheVolleyAndStillPark() {
        for (AutoRoute r : partnerRoutes()) {
            // A tip one second after the latest tip the route can use (each route has its own deadline), and a tip that never comes.
            for (double tipAt : new double[] {r.analyze().latestPartnerTipSec() + 1.0, Double.POSITIVE_INFINITY}) {
                RouteWorld w = worldFor(r);
                w.partnerTipAt = tipAt;
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", tip at " + tipAt;
                assertSafeRun(what, w);
                assertEquals(what + ": no POLLEN left the robot", 0, w.shotTimes.size());
                assertTrue(what + ": the runner knows the tip was never confirmed", w.executor.tipNeverConfirmed());
                assertEquals(what + ": it still holds its 4 POLLEN (the volley was left out)", 4, w.balls);
                assertTrue(what + ": the reason is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("gave up waiting"));
                assertEquals(what + ": it did not wait past the end", "", w.executor.stoppedBy());
                assertParkedInTheZone(what, w);
            }
        }
    }

    @Test
    public void withADeadCameraTheRobotShootsNothingAtACellThatCameUpEvenThoughItReallyIsUp() {
        for (AutoRoute r : partnerRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = 4.0;
            w.cameraAlive = false;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", dead camera";
            assertSafeRun(what, w);
            assertEquals(what + ": no camera, no shot", 0, w.shotTimes.size());
            assertTrue(what, w.executor.tipNeverConfirmed());
            assertParkedInTheZone(what, w);
        }
    }

    @Test
    public void aCameraThatDiesAfterTheTipStopsTheVolleyAtOnce() {
        for (AutoRoute r : partnerRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = 4.0;
            w.cameraDeadFrom = 6.0;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", camera lost at 6 s";
            assertSafeRun(what, w);
            for (double shot : w.shotTimes) {
                assertTrue(what + ": a ball left at " + shot + " s, after the camera was gone", shot < 6.0 + RouteWorld.DT);
            }
            assertParkedInTheZone(what, w);
        }
    }

    @Test
    public void whateverTheTimeOfThePartnersTipNoPollenIsFiredBeforeTheCameraConfirmsAndTheRobotAlwaysParks() {
        for (AutoRoute r : partnerRoutes()) {
            for (double tipAt = 0.5; tipAt <= 26.0; tipAt += 2.3) {
                RouteWorld w = worldFor(r);
                w.partnerTipAt = tipAt;
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", tip at " + tipAt;
                assertSafeRun(what, w);
                for (double shot : w.shotTimes) {
                    assertTrue(what + ": a ball at " + shot, shot >= tipAt + SETTLE);
                }
                // whole volleys of 4 only, never more than the plan fires
                int planned = r.analyze().pollenShot();
                assertTrue(what + ": " + w.shotTimes.size() + " balls", w.shotTimes.size() % 4 == 0 && w.shotTimes.size() <= planned);
                assertParkedInTheZone(what, w);
            }
        }
    }

    /** The robot ended off every wall and overlapping its own LOADING ZONE: the plan earns LEAVE and PARK. */
    private static void assertParkedInTheZone(String what, RouteWorld w) {
        Pose2 p = w.pose();
        Footprint f = Footprint.of(p);
        Rect zone = w.plan.field().ownLoadingZone();
        assertNotNull(what + ": in the LOADING ZONE at " + p, f.clippedBounds(zone));
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        assertTrue(what + ": off every wall (LEAVE) at " + p, b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m);
    }

    @Test
    public void aRouteWeTipFirstWithShootsItsVolleyAndTheHiveTipsOnTheThirdPollen() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() != FirstTip.SELF || r.analyze().tips() == 0) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r);
            assertSafeRun(what, w);
            // "Finished" comes when the last POLLEN leaves; let the balls in the air land and the HIVE swing.
            w.runFor(w.flightSec + w.swingSec + 0.5);
            // The first volley fires 3 or 4 (4th = spare); a later volley at the cell that came up with our tip fires its own count.
            int most = 4;
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                if (info.step.kind() == StepKind.SHOOT && info.tipDependent) {
                    most += ((Step.Shoot) info.step).count();
                }
            }
            assertTrue(what + ": the volley happened: " + w.shotsFired, w.shotsFired >= 3 && w.shotsFired <= most);
            assertTrue(what + ": the 3rd POLLEN tipped the HIVE, so the other cell is up", w.trueUp != w.field.initialUpSide(w.alliance));
        }
    }

    @Test
    public void aTopUpVolleyFiresOnlyWhenTheFirstVolleyDidNotTipAndTheCameraStillSeesTheCellUp() {
        int topUps = 0;
        for (AutoRoute r : runnableRoutes()) {
            int wanted = 0;
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                if (info.step.kind() == StepKind.SHOOT && !info.tipDependent && !info.targetWasUp) {
                    wanted += ((Step.Shoot) info.step).count();
                }
            }
            if (r.firstTip() != FirstTip.SELF || wanted == 0) {
                continue;
            }
            topUps++;
            // The first volley misses the tip (the HIVE never tips): the camera still sees the cell UP, so the second volley goes into it.
            RouteWorld miss = worldFor(r);
            miss.tipAfterHits = 1000;
            miss.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", the first volley did not tip";
            assertSafeRun(what, miss);
            assertEquals(what + ": the second volley fired as well", 4 + wanted, miss.shotsFired);
            assertEquals(what + ": every ball into the cell that is up", 4 + wanted, miss.shotsIntoUpCell);
            // The first volley tips (normal case): the camera sees the cell fall, the second volley is left out, no problem recorded.
            RouteWorld tipped = worldFor(r);
            tipped.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r), tipped);
            assertTrue(name(r) + ": the second volley was left out: " + tipped.shotsFired, tipped.shotsFired <= 4);
            assertTrue(name(r) + ": nothing went wrong: " + tipped.executor.failures(), tipped.executor.failures().isEmpty());
            RouteWorld blind = worldFor(r);
            blind.tipAfterHits = 1000;
            blind.cameraDeadFrom = 1.0;
            blind.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r) + ", the camera lost at 1 s", blind);
            assertTrue(name(r) + ": no second volley without a camera: " + blind.shotsFired, blind.shotsFired <= 4);
        }
        assertTrue("the catalog has self routes with a top-up", topUps >= 2);
    }

    @Test
    public void ifThePartnerTipsBeforeOurVolleyTheRobotDoesNotFireAtTheCellThatNowFacesDown() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() != FirstTip.SELF || r.analyze().tips() == 0) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.partnerTipAt = 0.8;                       // long before the first POLLEN could leave (aiming and spinning up take seconds)
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", the partner tipped at 0.8 s";
            assertTrue(what + ": finished", w.executor.finished());
            assertEquals(what + ": nothing fired at a cell that faces down", 0, w.shotsAtDownCell);
            // The first volley wants the cell that was UP, but the partner tipped it: skip it. Only a LATER volley at the OTHER cell fires.
            Side wanted = w.field.initialUpSide(w.alliance);
            int atTheCellThatIsDown = 0;
            for (Side side : w.shotSides) {
                atTheCellThatIsDown += side == wanted ? 1 : 0;
            }
            assertEquals(what + ": no POLLEN at the cell the route wants, it is down", 0, atTheCellThatIsDown);
            int allowed = 0;
            boolean first = true;
            for (RouteAnalysis.StepInfo info : w.plan.steps()) {
                if (info.step.kind() != StepKind.SHOOT) {
                    continue;
                }
                if (!first && info.targetSide == wanted.opposite()) {
                    allowed += ((Step.Shoot) info.step).count();
                }
                first = false;
            }
            assertTrue(what + ": " + w.shotTimes.size() + " POLLEN fired, the plan has " + allowed + " for a later volley at the cell that comes up", w.shotTimes.size() <= allowed);
            assertTrue(what + ": inside the field", w.clipTicks == 0);
        }
    }

    @Test
    public void theFinalPoseTheAllianceAndTheHiveBeliefAreSavedForTheTeleOp() {
        for (AutoRoute r : runnableRoutes()) {
            PoseStore.clear();
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            w.runUntilFinished(LIMIT + 1.0);
            long now = System.nanoTime();
            w.executor.saveForTeleOp(w.pose(), now);
            PoseStore.Snapshot s = PoseStore.load(now, AutoAimSettings.Positioning.POSE_CARRYOVER_MAX_AGE_SEC);
            assertNotNull(name(r), s);
            assertEquals(name(r), r.alliance(), s.alliance);
            assertEquals(name(r), w.pose().x, s.pose.x, 1e-9);
            assertEquals(name(r), w.pose().y, s.pose.y, 1e-9);
            assertEquals(name(r) + ": the belief the TeleOp starts with is the runner's", w.executor.tracker().upSide(), s.hiveUpSide);
        }
    }

    @Test
    public void theBlueRunIsTheHalfTurnOfTheRedRun() {
        for (AutoRoute red : RouteCatalog.all()) {
            AutoRoute r = red.forAlliance(Alliance.RED);
            AutoRoute b = red.forAlliance(Alliance.BLUE);
            if (hasError(r) || hasError(b)) {
                continue;
            }
            RouteWorld wr = worldFor(r);
            RouteWorld wb = worldFor(b);
            wr.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            wb.partnerTipAt = wr.partnerTipAt;
            wr.runUntilFinished(LIMIT + 1.0);
            wb.runUntilFinished(LIMIT + 1.0);
            Pose2 turned = Alliance.BLUE.fromRed(wr.pose(), FieldGeometry.SIZE_IN);
            assertEquals(red.id(), turned.x, wb.x, 1.0);
            assertEquals(red.id(), turned.y, wb.y, 1.0);
            assertEquals(red.id(), wr.shotTimes.size(), wb.shotTimes.size());
        }
    }

    private static final double[] FLOWER = {FieldGeometry.FLOWER_CENTERS_IN[0][0], FieldGeometry.FLOWER_CENTERS_IN[0][1]};

    /** Shoot 4 (tips the HIVE), wait for the spill, take 3 POLLEN from the red-wall FLOWER (wheels reach 4 in, see WiggleTestRobot). */
    private static AutoRoute flowerRoute() {
        return AutoRoute.builder("flower_run").start(35, FRONT, -90).shootUp(4).waitSeconds(5).intakeFlower(FLOWER[0], FLOWER[1], 3).build();
    }

    private static RouteWorld flowerWorld(AutoRoute route) {
        RouteWorld w = new RouteWorld(WiggleTestRobot.analyze(route));
        w.setIntakeReach(WiggleTestRobot.REACH_IN);
        return w;
    }

    @Test
    public void theFlowerPickUpIsExecutedAsAWiggleWithTheChosenWheelAndTakesThePollenThePlanSays() {
        for (Alliance a : Alliance.values()) {
            AutoRoute route = flowerRoute().forAlliance(a);
            assertTrue("the route is valid for the robot with the longer wheels", RouteValidator.isRunnable(WiggleTestRobot.check(route)));
            RouteWorld w = flowerWorld(route);
            w.runUntilFinished(LIMIT + 1.0);
            String what = "flower/" + a;
            assertTrue(what + ": finished", w.executor.finished());
            assertEquals(what + ": no clip: " + w.firstClip, 0, w.clipTicks);
            assertEquals(what + ": 3 POLLEN came out of the FLOWER", 3, w.takenFromFlowers);
            assertTrue(what + ": never more than 4: " + w.maxHeld, w.maxHeld <= 4);
            assertEquals(what + ": the runner counts what the simulation holds", w.balls, w.executor.pollenHeld());
            List<RouteExecutor.Phase> p = w.phases;
            int lineUp = p.indexOf(RouteExecutor.Phase.FLOWER_LINE_UP);
            int approach = p.indexOf(RouteExecutor.Phase.FLOWER_APPROACH);
            int wiggle = p.indexOf(RouteExecutor.Phase.FLOWER_WIGGLE);
            int retreat = p.indexOf(RouteExecutor.Phase.FLOWER_RETREAT);
            assertTrue(what + ": " + p, lineUp >= 0 && lineUp < approach && approach < wiggle && wiggle < retreat);
            // The heading target ALTERNATES between straight at the wall and turned toward the ball, once per POLLEN.
            RouteAnalysis.StepInfo info = w.plan.step(3);
            double straight = info.press.start.heading;
            double pushed = info.press.pushed.heading;
            int runs = 0;
            Boolean previousWasPushed = null;
            for (double target : w.wiggleTargets) {
                boolean isPushed = Math.abs(Angles.error(target, pushed)) < 1e-9;
                boolean isStraight = Math.abs(Angles.error(target, straight)) < 1e-9;
                assertTrue(what + ": a target that is neither straight nor pushed: " + target, isPushed || isStraight);
                if (previousWasPushed == null || previousWasPushed != isPushed) {
                    runs++;
                    if (previousWasPushed == null) {
                        assertTrue(what + ": the first target is the push", isPushed);
                    }
                }
                previousWasPushed = isPushed;
            }
            assertEquals(what + ": 3 cycles = 3 pushes and 3 releases, alternating", 2 * info.press.cycles, runs);
            assertTrue(what + ": ends at the retreat pose " + info.press.retreat + ", is at " + w.pose(), w.pose().distanceTo(info.press.retreat) < 3.0);
            assertEquals(what + ": the wheel is the one the shared function chose", info.choice.wheel(), info.press.wheel);
        }
    }

    @Test
    public void aHeadingControllerThatNeverGetsThereMakesTheWiggleGiveUpBackOutAndCarryOn() {
        AutoRoute route = flowerRoute();
        RouteWorld w = flowerWorld(route);
        // Run until the wiggle starts, then kill the heading controller: the turns never reach their heading.
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.FLOWER_WIGGLE) {
            w.tick();
        }
        assertEquals(RouteExecutor.Phase.FLOWER_WIGGLE, w.executor.phase());
        w.headingFrozen = true;
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue("finished", w.executor.finished());
        assertEquals("no POLLEN were taken: the first turn never got there", 0, w.takenFromFlowers);
        assertTrue("the failure is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("never reached its pose"));
        assertTrue("it backed out and the route went on", w.phases.contains(RouteExecutor.Phase.FLOWER_RETREAT));
        assertEquals(4 - w.shotsFired, w.executor.pollenHeld());
    }

    @Test
    public void aRobotThatIsStuckGivesUpOnEachMoveRecordsWhyAndIsStoppedByTheClockNeverFiringBlind() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.alliance() != Alliance.RED) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            w.frozen = true;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", stuck";
            assertTrue(what + ": over (finished or stopped by the clock)", w.executor.finished());
            assertTrue(what + ": inside the AUTO limit " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
            assertEquals(what, 0, w.shotsAtDownCell);
            assertTrue(what + ": never more than 4", w.maxHeld <= 4);
            // A stuck robot never arrives; each give-up is recorded with its reason (a route that only shoots has none).
            boolean hasAMove = false;
            for (Step s : r.steps()) {
                hasAMove |= s.kind() == StepKind.DRIVE || s.kind() == StepKind.INTAKE || s.kind() == StepKind.PARK;
            }
            if (hasAMove) {
                assertFalse(what + ": the problems are recorded", w.executor.failures().isEmpty());
            }
        }
    }

    @Test
    public void aRouteThatWouldTakeAFifthPollenTakesNone() {
        // The robot holds 4 and shoots nothing: it must not touch the GARDEN (G407). The checker flags it; the runner is the last net.
        AutoRoute r = AutoRoute.builder("fifth").start(35, FRONT, -90)
                .intakeGarden(5.7, 1.4, 9.0, FRONT + 0.8, -90, 3).build();
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue(w.executor.finished());
        assertEquals(0, w.takenFromGarden);
        assertEquals(4, w.maxHeld);
        assertEquals(4, w.executor.pollenHeld());
        assertTrue(w.executor.failures().toString(), w.executor.failures().toString().contains("holds 4"));
    }

    @Test
    public void aRouteLongerThanTheAutoIsStoppedByTheClockAndEverythingIsSwitchedOff() {
        AutoRoute r = AutoRoute.builder("long").start(35, FRONT, -90).shootUp(4).waitSeconds(60).build();
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 5.0);
        assertTrue(w.executor.finished());
        assertTrue("stopped by the clock: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("clock"));
        assertEquals("it stopped at the AUTO limit, not later", LIMIT, w.t, 2 * RouteWorld.DT);
        RouteExecutor.Outputs out = w.lastOut;
        assertEquals(0.0, out.flywheelTps, 0.0);
        assertFalse(out.feederOn);
        assertFalse(out.intakeOn);
        assertTrue(out.finished);
        assertEquals("the drive only holds", DriveCommand.Kind.HOLD, out.drive.kind);
        w.runFor(1.0);
        assertEquals(0.0, w.lastOut.flywheelTps, 0.0);
        assertFalse(w.lastOut.feederOn);
    }

    /**
     * Situation: the wall shoot-and-park route; the robot was set down 3 degrees off, but the odometry is told the planned heading (so
     * every pose-based check believes it is aimed). The camera sees the UP cell.
     * Expected: the camera turns the robot onto the cell (a ROBOT drive command), the true aim error ends small, no ball is badly aimed.
     */
    @Test
    public void inAutonomousTheCameraTurnsARobotThatWasSetDownCrookedOntoTheCell() {
        AutoRoute r = RouteCatalog.byId(RouteCatalog.WALL_SHOOT_PARK);
        RouteWorld w = worldFor(r);
        w.odoHeadingErrorRad = Math.toRadians(3.0);
        double worstAimWhileFeedingDeg = 0.0;
        CellSpec cell = w.field.cell(r.alliance(), w.trueUp);
        while (!w.executor.finished() && w.t < LIMIT + 5.0) {
            w.tick();
            if (w.lastOut.feederOn) {
                double aim = Math.toDegrees(Math.abs(ShotGeometry.aimError(w.pose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                        BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY)));
                worstAimWhileFeedingDeg = Math.max(worstAimWhileFeedingDeg, aim);
            }
        }
        assertTrue("the camera steered the aim", w.cameraSteered);
        assertTrue("shots were fired", w.shotTimes.size() >= 3);
        assertEquals("no badly aimed ball", 0, w.badShots);
        assertTrue("true aim error while feeding was " + worstAimWhileFeedingDeg + " deg (the robot started 3 deg off)", worstAimWhileFeedingDeg < 1.5);
    }

    @Test
    public void theFirstLoopOnlySetsThePoseAndTheStartStepIsNeverRunTwice() {
        AutoRoute r = RouteCatalog.byId(RouteCatalog.WALL_SHOOT_PARK);
        RouteAnalysis plan = r.analyze();
        RouteExecutor ex = new RouteExecutor(plan);
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = new Pose2(0, 0, 0);               // garbage: the odometry has not been told yet
        in.nowSec = 0.02;
        RouteExecutor.Outputs first = ex.update(in);
        assertNotNull(first.setPose);
        assertEquals(r.startPose().x, first.setPose.x, 1e-9);
        assertEquals(DriveCommand.Kind.HOLD, first.drive.kind);
        assertFalse(first.finished);
        assertEquals("the first loop is the START step", 1, first.status.stepNumber);
        assertEquals(4, first.status.pollenHeld);
        in.pose = r.startPose();
        in.nowSec = 0.04;
        RouteExecutor.Outputs second = ex.update(in);
        assertNull(second.setPose);
        assertTrue(second.status.stepNumber >= 2);
    }

    @Test
    public void theStatusSaysWhichStepWhatItDoesHowManyPollenAndHowMuchTimeIsLeft() {
        AutoRoute r = RouteCatalog.byId(RouteCatalog.WALL_SHOOT_PARK);
        RouteWorld w = worldFor(r);
        w.runFor(3.0);
        RouteExecutor.Status s = w.lastOut.status;
        assertEquals(r.size(), s.stepCount);
        assertTrue(s.stepNumber >= 2 && s.stepNumber <= s.stepCount);
        assertTrue(s.pollenHeld >= 0 && s.pollenHeld <= 4);
        assertEquals(LIMIT - w.t, s.timeLeftSec, 2 * RouteWorld.DT);
        assertFalse(s.doing.isEmpty());
        assertTrue(s.line(), s.line().contains("step " + s.stepNumber + "/" + s.stepCount) && s.line().contains("POLLEN") && s.line().contains("s left"));
    }

    @Test
    public void aRouteThatNeedsNoCameraStillShootsItsFirstVolleyAndParksWithoutOne() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() != FirstTip.SELF || r.analyze().pollenShot() == 0) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.cameraAlive = false;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", dead camera";
            assertSafeRun(what, w);
            assertTrue(what + ": the volley at the cell that is up from the start needs no camera: " + w.shotsFired, w.shotsFired >= 3);
            assertEquals(what, "", w.executor.stoppedBy());
            if (r.analyze().dependsOnTipConfirmation()) {
                // A later volley at the cell that came up with our own tip needs the camera: with none it is left out.
                assertTrue(what + ": the volley that needs a camera was left out", w.executor.tipNeverConfirmed());
                assertTrue(what + ": only the first volley was fired: " + w.shotsFired, w.shotsFired <= 4);
            } else {
                assertFalse(what + ": nothing was left out for want of a tip", w.executor.tipNeverConfirmed());
            }
        }
    }

    @Test
    public void aCameraThatWorksButSeesNoTagsStillLetsTheFirstVolleyGoAfterTheWaitAndNeverFlipsTheBelief() {
        String[] ids = {SelfTipRoutes.SHOOT_ONLY, SelfTipRoutes.ANCHOR_SHOOT_PARK};
        for (String id : ids) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = RouteCatalog.byId(id).forAlliance(a);
                RouteWorld w = worldFor(r);
                w.dropoutRate = 1.0;                      // the camera is healthy (status OK) but never sees a tag
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", camera OK but blind";
                assertTrue(what + ": finished", w.executor.finished());
                assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
                assertTrue(what + ": the first volley was fired: " + w.shotsFired + " " + w.executor.failures(), w.shotsFired >= 3);
                assertTrue(what + ": it waited the unseen time before the first POLLEN: " + w.shotTimes.get(0),
                        w.shotTimes.get(0) >= AutoAimSettings.AutoShoot.HIVE_UNSEEN_FLIP_SEC);
                assertEquals(what + ": the belief was never flipped", 0, w.executor.tracker().changeCount());
                for (RouteExecutor.Event e : w.executor.events()) {
                    assertFalse(what + ": a false claim in the log: " + e.text, e.text.contains("saw the HIVE tip") || e.text.contains("changed its mind"));
                }
            }
        }
    }

    @Test
    public void aRunnerThatLosesTheOdometryStopsEverythingAndSaysWhy() {
        RouteExecutor ex = new RouteExecutor(RouteCatalog.byId(RouteCatalog.WALL_SHOOT_PARK).analyze());
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = RouteCatalog.byId(RouteCatalog.WALL_SHOOT_PARK).startPose();
        in.nowSec = 0.02;
        ex.update(in);
        in.nowSec = 0.04;
        in.pose = null;
        RouteExecutor.Outputs out = ex.update(in);
        assertTrue(out.finished);
        assertTrue(ex.stoppedBy(), ex.stoppedBy().contains("odometry"));
        assertEquals(0.0, out.flywheelTps, 0.0);
        assertFalse(out.feederOn || out.intakeOn);
    }

    @Test
    public void everyHeadingModeOfADriveIsHandedToTheDriveAsTheLegTheValidatorSweepsAfterATurnOnTheSpot() {
        AutoRoute r = AutoRoute.builder("modes").start(58, 22, -90)
                .driveConstant(58, 30, 0)                 // CONSTANT: turn 90 degrees first, then strafe
                .driveTangent(40, 30)                     // TANGENT: faces the way it drives (180 degrees: a 180 degree turn first)
                .driveReverseTangent(40, 20)              // REVERSE_TANGENT: drives backwards down the field
                .driveLinear(55, 20, 0)                   // LINEAR: turns evenly while it drives
                .driveFacing(55, 28, 70.0, 70.0)          // FACE_POINT: keeps its front toward the HIVE
                .build();
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue(w.executor.finished());
        assertTrue("no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
        assertEquals("no clip: " + w.firstClip, 0, w.clipTicks);
        List<HeadingMode> modes = new ArrayList<HeadingMode>();
        for (DrivePath leg : w.legsFollowed) {
            modes.add(leg.mode());
        }
        assertEquals(Arrays.asList(HeadingMode.CONSTANT, HeadingMode.TANGENT, HeadingMode.REVERSE_TANGENT, HeadingMode.LINEAR,
                HeadingMode.FACE_POINT), modes);
        assertTrue("it turned on the spot before a leg that starts with a big turn: " + w.phases, w.phases.contains(RouteExecutor.Phase.TURNING));
        double towardThePoint = Math.atan2(70.0 - w.y, 70.0 - w.x);
        assertEquals("it ends facing the point", 0.0, Math.toDegrees(Angles.error(w.heading, towardThePoint)), 6.0);
        assertEquals(55.0, w.x, 2.0);
        assertEquals(28.0, w.y, 2.0);
    }

    @Test
    public void aVolleyAtTheCellThatCameUpWithOurOwnTipWaitsAtItsPoseForTheCameraAndFiresOnlyAfterTheSettleTime() {
        // 3 POLLEN tip the HIVE, the robot takes 3 from the GARDEN, then shoots 4 into the far cell that came up.
        AutoRoute r = AutoRoute.builder("own_tip").start(35, FRONT, -90).shootUp(3)
                .driveConstant(9.0, 18.0, -90).driveConstant(9.0, FRONT + 0.8, -90).intakeGarden(5.7, 1.4, 9.0, FRONT + 0.8, -90, 3)
                .shootUp(4).build();
        RouteAnalysis plan = r.analyze();
        assertTrue("the second volley is the one that depends on our own tip", plan.step(plan.steps().size() - 1).tipDependent);
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue("finished: " + w.lastOut.status.line(), w.executor.finished());
        assertEquals("no clip: " + w.firstClip, 0, w.clipTicks);
        assertEquals("no ball at a cell that faces down", 0, w.shotsAtDownCell);
        assertTrue("the HIVE tipped once from our 3 POLLEN: " + w.flipTimes, w.flipTimes.size() >= 1);
        double tipped = w.flipTimes.get(0);
        int second = 0;
        for (double shot : w.shotTimes) {
            if (shot > tipped) {
                second++;
                assertTrue("a ball at " + shot + " s before the camera could have seen the new cell steady (tip done at " + tipped + " s)", shot >= tipped + SETTLE);
            }
        }
        assertEquals("the volley at the cell that came up fired its 4", 4, second);
        assertTrue("it stood at the far side to wait: " + w.phases, w.phases.contains(RouteExecutor.Phase.CONFIRMING_TIP) || w.executor.events().toString().contains("up and steady"));
        assertTrue("the far side of the HIVE: y " + w.y, w.y > w.field.center());
        assertEquals(w.balls, w.executor.pollenHeld());
        assertTrue(w.maxHeld <= 4);
    }
}
