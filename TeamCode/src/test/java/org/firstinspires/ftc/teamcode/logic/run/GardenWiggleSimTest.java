package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.StartShortcuts;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;

/**
 * The GARDEN front-back wiggle on the simulated robot (the runner the robot uses): after the drive in it backs up and drives in again
 * to where the drive in ended, with the intake on, never deeper toward the wall. It runs INSIDE the dwell: the dwell clock starts when
 * the drive in ends, then the robot stands for the rest of it and backs out as before.
 */
public class GardenWiggleSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private final int shippedCount = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
    private final double shippedDwell = BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC;

    @After
    public void restore() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = shippedCount;
        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = shippedDwell;
        PoseStore.clear();
    }

    private static RouteAnalysis.StepInfo firstGarden(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                return info;
            }
        }
        throw new AssertionError("no GARDEN INTAKE in " + plan.route().id());
    }

    /** What one run did at the GARDEN, measured along the straight line in (in: 0 = line-up pose, 7 = pick-up pose). */
    private static final class Watch {
        double deepestOnDriveIn = Double.NEGATIVE_INFINITY;
        double deepestAfter = Double.NEGATIVE_INFINITY;
        double deepestInDwell = Double.NEGATIVE_INFINITY;
        double shallowestInWiggle = Double.POSITIVE_INFINITY;
        double deepestAfterBackUp = Double.NEGATIVE_INFINITY;
        int wiggleTicks;
        int wiggleTicksIntakeOff;
        double wiggleStartSec = Double.NaN;
        double dwellStartSec = Double.NaN;
        double retreatStartSec = Double.NaN;
    }

    private static Watch run(RouteWorld w, StraightPickup line) {
        Watch n = new Watch();
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            RouteExecutor.Phase phase = w.lastOut.status.phase;
            double along = line.alongIn(w.pose());
            if (phase == RouteExecutor.Phase.INTAKE_APPROACH) {
                n.deepestOnDriveIn = Math.max(n.deepestOnDriveIn, along);
            } else if (phase == RouteExecutor.Phase.INTAKE_WIGGLE) {
                n.deepestAfter = Math.max(n.deepestAfter, along);
            } else if (phase == RouteExecutor.Phase.INTAKING) {
                n.deepestInDwell = Math.max(n.deepestInDwell, along);
            }
            if (phase == RouteExecutor.Phase.INTAKE_WIGGLE) {
                if (Double.isNaN(n.wiggleStartSec)) {
                    n.wiggleStartSec = w.t;
                }
                n.wiggleTicks++;
                if (!w.lastOut.intakeOn) {
                    n.wiggleTicksIntakeOff++;
                }
                n.shallowestInWiggle = Math.min(n.shallowestInWiggle, along);
                if (n.shallowestInWiggle < n.deepestOnDriveIn - 1.0) {
                    // backed up more than 1 in: from here on it drives in again
                    n.deepestAfterBackUp = Math.max(n.deepestAfterBackUp, along);
                }
            }
            if (phase == RouteExecutor.Phase.INTAKING && Double.isNaN(n.dwellStartSec)) {
                n.dwellStartSec = w.t;
            }
            if (phase == RouteExecutor.Phase.INTAKE_RETREAT && Double.isNaN(n.retreatStartSec)) {
                n.retreatStartSec = w.t;
            }
        }
        return n;
    }

    /**
     * Situation: route 5 (shoot 4, GARDEN 4, park), RED and BLUE, on the simulated robot.
     * Expected: drive in, wiggle, dwell, back out, in that order; in the wiggle the robot backs up close to the 2 in asked (the loose
     * 4 in arrival must not end the leg early), drives in again to within 1 in of where the drive in ended, never deeper than that
     * (0.25 in for the simulated overshoot), then holds the planned pick-up pose for the rest of the dwell (never past it), with the intake on the whole time; it still takes all 4, finishes with no problem, the
     * wiggle is not longer than the plan says, and the time from the drive-in end to the back-out is the dwell (the wiggle is inside it).
     */
    @Test
    public void route5WigglesOnceWithTheIntakeOnAndNeverGoesDeeperThanTheDriveIn() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK).forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            RouteAnalysis.StepInfo g = firstGarden(w.plan);
            StraightPickup line = g.straightPickup;
            Watch n = run(w, line);
            String what = r.id() + "/" + a;
            assertTrue(what + ": finished", w.executor.finished());
            assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            int in = w.phases.indexOf(RouteExecutor.Phase.INTAKE_APPROACH);
            int wiggle = w.phases.indexOf(RouteExecutor.Phase.INTAKE_WIGGLE);
            int dwell = w.phases.indexOf(RouteExecutor.Phase.INTAKING);
            int out = w.phases.indexOf(RouteExecutor.Phase.INTAKE_RETREAT);
            assertTrue(what + ": drive in, wiggle, dwell, back out: " + w.phases, in >= 0 && in < wiggle && wiggle < dwell && dwell < out);
            assertEquals(what + ": one wiggle phase", 1, countOf(w, RouteExecutor.Phase.INTAKE_WIGGLE));
            assertTrue(what + ": the drive in reached the pick-up pose: " + n.deepestOnDriveIn, n.deepestOnDriveIn > line.standoffIn - 1.5);
            double backed = n.deepestOnDriveIn - n.shallowestInWiggle;
            double asked = BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN;
            assertTrue(what + ": backed up close to the " + asked + " in asked: " + backed, backed >= asked - asked / 4 - 0.1);
            assertTrue(what + ": not much more than the 2 in asked: " + n.shallowestInWiggle,
                    n.shallowestInWiggle > n.deepestOnDriveIn - BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN - 1.0);
            assertTrue(what + ": drove in again: " + n.deepestAfterBackUp, n.deepestAfterBackUp > n.deepestOnDriveIn - 1.0);
            assertTrue(what + ": never deeper than the drive in got: " + n.deepestAfter + " vs " + n.deepestOnDriveIn,
                    n.deepestAfter <= n.deepestOnDriveIn + 0.25);
            // after the wiggle it holds the planned pick-up pose, as with no wiggle: never past it
            assertTrue(what + ": the dwell never goes past the pick-up pose: " + n.deepestInDwell, n.deepestInDwell <= line.standoffIn + 0.25);
            assertEquals(what + ": the intake is on during the whole wiggle", 0, n.wiggleTicksIntakeOff);
            assertEquals(what + ": took all 4", 4, w.takenFromGarden);
            assertEquals(what + ": the runner counts what the simulation took", w.balls, w.executor.pollenHeld());
            double planned = w.plan.timing().gardenWiggleSeconds(line, g.pollenBefore > 0);
            double actual = n.dwellStartSec - n.wiggleStartSec;
            // the plan counts a settle after each short leg, so it is never shorter than the wiggle the robot drives
            assertTrue(what + ": the wiggle took " + actual + " s, the plan " + planned + " s", actual > 0.3 && actual <= planned + 0.1);
            // the wiggle is inside the dwell: drive-in end to back-out start = the dwell (3.0 s), as the plan counts it
            double dwellSec = ((Step.Intake) g.step).dwellSec();
            assertTrue("test premise: the wiggle is shorter than the dwell", planned < dwellSec);
            double atPose = n.retreatStartSec - n.wiggleStartSec;
            assertEquals(what + ": time at the GARDEN " + atPose + " s", dwellSec, atPose, 2 * RouteWorld.DT);
        }
    }

    /**
     * Situation: a dwell (0.5 s) shorter than the planned wiggle (1.3 s), and a runner whose intake speed is a tenth of the plan's, so
     * the wiggle legs are much slower than planned (like a robot pushing on POLLEN).
     * Expected: the wiggle starts, but it is cut when the planned time at the GARDEN (the longer of dwell and wiggle) is used up: the
     * robot backs out right then (no standing dwell after it), so a slow wiggle never makes the robot later than the plan at the GARDEN.
     */
    @Test
    public void aSlowWiggleStopsWhenThePlannedTimeAtTheGardenIsUp() {
        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = 0.5;
        AutoRoute r = takeAll(4);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.intakeSpeedFraction = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION / 10;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        RouteAnalysis.StepInfo g = firstGarden(w.plan);
        assertEquals(0.5, ((Step.Intake) g.step).dwellSec(), 0.0);
        double atPosePlanned = w.plan.timing().pickupDwellSeconds(g.straightPickup, (Step.Intake) g.step, false);
        assertTrue("test premise: the wiggle is longer than the dwell: " + atPosePlanned, atPosePlanned > 1.0);
        Watch n = run(w, g.straightPickup);
        assertTrue("it wiggled: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
        double atPose = n.retreatStartSec - n.wiggleStartSec;
        assertEquals("time at the GARDEN " + atPose + " s, planned " + atPosePlanned + " s", atPosePlanned, atPose, 2 * RouteWorld.DT);
        assertFalse("cut in the wiggle, no standing dwell after it: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
        assertTrue("it backed out: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_RETREAT));
    }

    /**
     * Situation: the "take 3" GARDEN start shortcut on the simulated robot (holds 0, so room for 4, but it asks for 3).
     * Expected: no wiggle (the old straight pick-up), it takes 3 and the runner counts 3.
     */
    @Test
    public void theTakeThreeShortcutDoesNotWiggle() {
        int runs = 0;
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                AutoRoute r = s.template.build(start);
                RouteAnalysis plan = r.analyze();
                RouteAnalysis.StepInfo g = null;
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                        g = info;
                    }
                }
                if (g == null) {
                    continue;
                }
                RouteWorld w = new RouteWorld(plan);
                run(w, g.straightPickup);
                assertFalse(r.id() + ": no wiggle: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
                assertEquals(r.id() + ": took 3", 3, w.takenFromGarden);
                assertEquals(r.id() + ": the runner counts what the simulation took", w.balls, w.executor.pollenHeld());
                runs++;
            }
        }
        assertTrue("found the GARDEN shortcut", runs > 0);
    }

    /** Shoots 4 (holds 0), drives to the GARDEN line-up pose and takes {@code count} GARDEN POLLEN (RED frame, facing the wall). */
    private static AutoRoute takeAll(int count) {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        return AutoRoute.builder("take_" + count).start(FieldGeometry.RED_HIVE_AXIS_X_IN, front, -90).shootUp(4)
                .driveConstant(9.5, front + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, front + 0.8, -90, count).build();
    }

    /** Situation: Auto.GARDEN_WIGGLE_COUNT = 0. Expected: the old straight pick-up: no wiggle phase, all 4 taken. */
    @Test
    public void withNoWiggleTheRunnerDrivesStraightInAsBefore() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK);
        RouteWorld w = new RouteWorld(r.analyze());
        run(w, firstGarden(w.plan).straightPickup);
        assertTrue(w.executor.finished());
        assertFalse("no wiggle: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
        assertEquals(4, w.takenFromGarden);
    }

    /**
     * Situation: the robot shoots 3 (holds 1) and the route asks for all 4 GARDEN POLLEN. The intake clock (G407) starts with the drive in
     * and is short (dwell x 3 / 4).
     * Expected: no wiggle (it would use up that short time), in the plan and on the robot; the intake runs at most dwell x 3 / 4 in all,
     * the robot never holds more than 4 and ends backed out.
     */
    @Test
    public void holdingOneThereIsNoWiggleAndTheG407ClockStillHolds() {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        AutoRoute r = AutoRoute.builder("hold_one").start(FieldGeometry.RED_HIVE_AXIS_X_IN, front, -90).shootUp(3)
                .driveConstant(9.5, front + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, front + 0.8, -90, 4).build();
        RouteWorld w = new RouteWorld(r.analyze());
        assertEquals("no wiggle in the plan", 0, firstGarden(w.plan).straightPickup.wiggles);
        double intakeOnSec = 0.0;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            if (w.lastOut.intakeOn) {
                intakeOnSec += RouteWorld.DT;
            }
        }
        assertEquals("the volley fired 3", 3, w.shotsFired);
        assertFalse("no wiggle on the robot: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
        double limit = BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC * 3 / 4;
        assertTrue("the intake ran " + intakeOnSec + " s, at most " + limit + " s", intakeOnSec <= limit + RouteWorld.DT + 1e-9);
        assertTrue("never more than 4 held: " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertEquals(0.0, w.intakeOnWhenFullSec, 1e-9);
        Pose2 end = w.pose();
        assertTrue("it ends backed out: " + end, firstGarden(w.plan).straightPickup.alongIn(end) < 2.5);
    }

    private static int countOf(RouteWorld w, RouteExecutor.Phase phase) {
        int n = 0;
        for (RouteExecutor.Phase p : w.phases) {
            if (p == phase) {
                n++;
            }
        }
        return n;
    }
}
