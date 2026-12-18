package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The GARDEN side-wall seat on the simulated robot (field 2026-12-18: the GARDEN autos stopped 1-2 in off the side wall, so the wall-side
 * wedge hit the corner POLLEN). From the line-up the robot slides sideways onto its own side wall (RED x 0, BLUE x 144) until it is
 * stopped against it, resets its odometry x there, then drives in pressing lightly on the wall. The simulated side walls stop the robot
 * ({@link RouteWorld#sideWallsStop}); an odometry error is put in with {@link RouteWorld#odometryOffset}.
 */
public class GardenSideWallSeatSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC + 1.0;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    /** The robot x with its right side bumper on the side wall: RED (wall x 0) and BLUE (wall x 144, the half turn). */
    private static final double RED_CONTACT_X = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    private static final double BLUE_CONTACT_X = SIZE - BioBuzzConstants.Robot.RIGHT_EXTENT_IN;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static double contactX(Alliance a) {
        return a == Alliance.RED ? RED_CONTACT_X : BLUE_CONTACT_X;
    }

    /** The field x direction AWAY from the alliance's side wall: RED +1 (wall x 0), BLUE -1 (wall x 144). */
    private static double awayFromTheWall(Alliance a) {
        return a == Alliance.RED ? 1.0 : -1.0;
    }

    private static RouteAnalysis.StepInfo firstGarden(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                return info;
            }
        }
        throw new AssertionError("no GARDEN INTAKE in " + plan.route().id());
    }

    private static List<String> eventTexts(RouteWorld w) {
        List<String> out = new ArrayList<String>();
        for (RouteExecutor.Event e : w.executor.events()) {
            out.add(e.text);
        }
        return out;
    }

    private static boolean anyContains(List<String> lines, String key) {
        for (String s : lines) {
            if (s.contains(key)) {
                return true;
            }
        }
        return false;
    }

    /** What one run did around the GARDEN seat. */
    private static final class Watch {
        double seatStartSec = Double.NaN;
        double seatEndSec = Double.NaN;
        /** Odometry error (odometry minus truth, x in) as the drive in starts. */
        double errorAtDriveIn = Double.NaN;
        /** The true x as the drive in ends (the first wiggle tick). */
        double trueXAtWall = Double.NaN;
        /** The first drive in leg, the first wall-wait hold pose, the first back-out leg. */
        DrivePath driveIn;
        Pose2 wallHold;
        DrivePath backOut;
    }

    /** Runs the route; {@code odometryErrorX} (in) goes in once the first volley is over (the drive to the GARDEN starts). */
    private static Watch run(RouteWorld w, double odometryErrorX) {
        return run(w, odometryErrorX, 0.0);
    }

    /** The same; the robot cannot move for the first {@code stuckAtSeatStartSec} (s) of the seat (a slow start from rest). */
    private static Watch run(RouteWorld w, double odometryErrorX, double stuckAtSeatStartSec) {
        Watch n = new Watch();
        boolean shot = false;
        boolean offsetIn = false;
        while (w.t < LIMIT && !w.executor.finished()) {
            w.tick();
            RouteExecutor.Phase ph = w.lastOut.status.phase;
            shot |= ph == RouteExecutor.Phase.SHOOTING;
            if (shot && !offsetIn && ph == RouteExecutor.Phase.DRIVING) {
                offsetIn = true;
                if (odometryErrorX != 0.0) {
                    w.odometryOffset(odometryErrorX, 0.0);
                }
            }
            if (ph == RouteExecutor.Phase.INTAKE_SEAT && Double.isNaN(n.seatStartSec)) {
                n.seatStartSec = w.t;
            }
            w.frozen = ph == RouteExecutor.Phase.INTAKE_SEAT && w.t < n.seatStartSec + stuckAtSeatStartSec;
            if (ph == RouteExecutor.Phase.INTAKE_APPROACH && Double.isNaN(n.errorAtDriveIn)) {
                n.seatEndSec = w.t;
                n.errorAtDriveIn = w.realOdometryReset ? w.odometryErrorX() : 0.0;
            }
            DriveCommand d = w.lastOut.drive;
            if (ph == RouteExecutor.Phase.INTAKE_APPROACH && n.driveIn == null && d.kind == DriveCommand.Kind.LEG) {
                n.driveIn = d.leg;
            }
            if (ph == RouteExecutor.Phase.INTAKE_WIGGLE && Double.isNaN(n.trueXAtWall)) {
                n.trueXAtWall = w.pose().x;
            }
            if (ph == RouteExecutor.Phase.INTAKE_WIGGLE && n.wallHold == null && d.kind == DriveCommand.Kind.HOLD) {
                n.wallHold = d.pose;
            }
            if (ph == RouteExecutor.Phase.INTAKE_RETREAT && n.backOut == null && d.kind == DriveCommand.Kind.LEG) {
                n.backOut = d.leg;
            }
        }
        return n;
    }

    /**
     * Situation: the GARDEN pick-up (route 7 of the tests, side bumper planned ON the wall), RED and BLUE, with the Pinpoint 1.5 in off
     * toward the side wall: at the line-up the robot really stands 1.5 in off the wall (the field bug).
     * Expected: line-up, seat, drive in, in that order. The seat ends against the wall (well before Auto.GARDEN_SEAT_TIMEOUT_SEC) and
     * resets the odometry x by the 1.5 in (RED +1.5, BLUE -1.5, the half turn), so the odometry is right again; the bumper is on the wall
     * when the drive in ends. All 4 taken, no problem, never through a wall. The plan counts Auto.GARDEN_SEAT_PLAN_SEC for the seat.
     */
    @Test
    public void theSeatEndsAgainstTheSideWallAndResetsTheOdometryX() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RemovedRoutes.gardenCarryPark().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            RouteAnalysis.StepInfo g = firstGarden(w.plan);
            String what = r.id() + "/" + a;
            assertTrue(what + ": the plan seats", g.straightPickup.seats());
            assertEquals(what + ": the planned pick-up has the bumper on the wall", contactX(a), g.straightPickup.pickUp.x, 1e-9);
            assertEquals(what + ": the plan counts the planned seat", BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC,
                    w.plan.timing().gardenSeatSeconds(g.straightPickup), 1e-12);
            double error = -1.5 * awayFromTheWall(a);
            Watch n = run(w, error);
            List<String> events = eventTexts(w);
            assertTrue(what + ": finished", w.executor.finished());
            assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            int seat = w.phases.indexOf(RouteExecutor.Phase.INTAKE_SEAT);
            int in = w.phases.indexOf(RouteExecutor.Phase.INTAKE_APPROACH);
            assertTrue(what + ": seat, then drive in: " + w.phases, seat >= 0 && seat < in);
            double seatSec = n.seatEndSec - n.seatStartSec;
            assertTrue(what + ": the seat ended by the stall in " + seatSec + " s", seatSec < BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC - 0.1);
            String reset = String.format(java.util.Locale.ROOT, "odometry x reset by %+.1f in", -error);
            assertTrue(what + ": '" + reset + "' in " + events, anyContains(events, reset));
            assertEquals(what + ": the odometry is right again after the seat", 0.0, n.errorAtDriveIn, 0.05);
            assertEquals(what + ": the bumper is on the wall at the end of the drive in", contactX(a), n.trueXAtWall, 0.05);
            assertEquals(what + ": took the 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
            assertEquals(what + ": never through a wall: " + w.firstClip, 0, w.clipTicks);
        }
    }

    /**
     * Situation: as above (Pinpoint 1.5 in off), but the robot does not move for the first 0.25 s of the seat (a slow start from rest:
     * longer than the 0.2 s wall stop time Auto.GARDEN_WALL_STALL_SEC, inside the 0.3 s spin-up Auto.GARDEN_SEAT_SPINUP_SEC).
     * Expected: that stop does not end the seat (it would reset the odometry x 1.5 in off the wall): the robot slides on, ends the seat
     * against the wall after the spin-up, resets the odometry x by the 1.5 in, and the bumper is on the wall at the end of the drive in.
     */
    @Test
    public void aSlowStartDoesNotEndTheSeatEarly() {
        double stuck = 0.25;
        assertTrue("test premise: stuck longer than the wall stop time, inside the spin-up",
                stuck > BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC && stuck < BioBuzzConstants.Auto.GARDEN_SEAT_SPINUP_SEC);
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RemovedRoutes.gardenCarryPark().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            double error = -1.5 * awayFromTheWall(a);
            Watch n = run(w, error, stuck);
            List<String> events = eventTexts(w);
            String what = r.id() + "/" + a;
            double seatSec = n.seatEndSec - n.seatStartSec;
            assertTrue(what + ": the seat went on past the spin-up (" + seatSec + " s)", seatSec > BioBuzzConstants.Auto.GARDEN_SEAT_SPINUP_SEC);
            String reset = String.format(java.util.Locale.ROOT, "odometry x reset by %+.1f in", -error);
            assertTrue(what + ": '" + reset + "' in " + events, anyContains(events, reset));
            assertEquals(what + ": the odometry is right again after the seat", 0.0, n.errorAtDriveIn, 0.05);
            assertEquals(what + ": the bumper is on the wall at the end of the drive in", contactX(a), n.trueXAtWall, 0.05);
            assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertEquals(what + ": took the 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
        }
    }

    /**
     * Situation: as above, but the largest reset is 1.0 in (Config.gardenSeatMaxCorrectionIn) and the Pinpoint is 1.5 in off.
     * Expected: the seat ends against the wall, but the 1.5 in reset is refused with an event and the odometry stays 1.5 in off; the
     * pick-up goes on from there and takes all 4, with no problem.
     */
    @Test
    public void aTooBigCorrectionIsRefused() {
        for (Alliance a : Alliance.values()) {
            RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
            cfg.gardenSeatMaxCorrectionIn = 1.0;
            AutoRoute r = RemovedRoutes.gardenCarryPark().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze(), cfg);
            double error = -1.5 * awayFromTheWall(a);
            Watch n = run(w, error);
            List<String> events = eventTexts(w);
            String what = r.id() + "/" + a;
            assertTrue(what + ": refused: " + events, anyContains(events, "too far (more than 1.0 in), the odometry is kept"));
            assertFalse(what + ": no reset: " + events, anyContains(events, "odometry x reset by"));
            assertEquals(what + ": the odometry is still off", error, n.errorAtDriveIn, 1e-9);
            assertEquals(what + ": still against the wall", contactX(a), n.trueXAtWall, 0.05);
            assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertEquals(what + ": took the 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
        }
    }

    /**
     * Situation: a seat shorter than the stall time (Config.gardenSeatTimeoutSec 0.1 s, the stall needs 0.2 s), the Pinpoint 1.5 in off.
     * Expected: the seat times out after 0.1 s with an event, no odometry reset (it stays 1.5 in off), and the pick-up carries on from
     * where the robot stands: drive in, wiggle, back out, all 4 taken, no problem.
     */
    @Test
    public void aSeatThatTimesOutCarriesOnWithoutAReset() {
        for (Alliance a : Alliance.values()) {
            RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
            cfg.gardenSeatTimeoutSec = 0.1;
            AutoRoute r = RemovedRoutes.gardenCarryPark().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze(), cfg);
            double error = -1.5 * awayFromTheWall(a);
            Watch n = run(w, error);
            List<String> events = eventTexts(w);
            String what = r.id() + "/" + a;
            assertTrue(what + ": timed out: " + events, anyContains(events, "not stopped against the side wall after 0.1 s"));
            assertFalse(what + ": no reset: " + events, anyContains(events, "odometry x reset by"));
            assertEquals(what + ": the seat lasted the 0.1 s", 0.1, n.seatEndSec - n.seatStartSec, 2 * RouteWorld.DT);
            assertEquals(what + ": the odometry is kept", error, n.errorAtDriveIn, 1e-9);
            int in = w.phases.indexOf(RouteExecutor.Phase.INTAKE_APPROACH);
            int wiggle = w.phases.indexOf(RouteExecutor.Phase.INTAKE_WIGGLE);
            int out = w.phases.indexOf(RouteExecutor.Phase.INTAKE_RETREAT);
            assertTrue(what + ": the pick-up carries on: " + w.phases, in >= 0 && in < wiggle && wiggle < out);
            assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertEquals(what + ": took the 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
        }
    }

    /**
     * Situation: a floor pick-up beside the red side wall (side bumper 0.5 in off it, like a GARDEN), and the FLOWER collect route.
     * Expected: neither seats: no seat in the plan, no seat phase on the robot.
     */
    @Test
    public void floorAndFlowerPickUpsNeverSeat() {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        for (Alliance a : Alliance.values()) {
            AutoRoute floor = AutoRoute.builder("floor_by_the_wall").start(FieldGeometry.RED_HIVE_AXIS_X_IN, front, -90).shootUp(4)
                    .driveConstant(9.5, 48.0, -90).intakeFloor(9.5, 31.0, 9.5, 41.0, -90, 2).build().forAlliance(a);
            RouteAnalysis plan = floor.analyze();
            StraightPickup sp = null;
            for (RouteAnalysis.StepInfo info : plan.steps()) {
                if (info.step instanceof Step.Intake) {
                    sp = info.straightPickup;
                }
            }
            assertNotNull("a floor pick-up", sp);
            assertFalse(a + ": a floor pick-up never seats", sp.seats());
            assertEquals(a + ": no seat time", 0.0, plan.timing().gardenSeatSeconds(sp), 0.0);
            RouteWorld w = new RouteWorld(plan);
            w.runUntilFinished(LIMIT);
            assertTrue(a + ": it picked up from the floor: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_APPROACH));
            assertFalse(a + ": no seat: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_SEAT));

            RouteWorld f = new RouteWorld(RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK).forAlliance(a).analyze());
            f.runUntilFinished(LIMIT);
            assertTrue(a + ": it collected a FLOWER: " + f.phases, f.phases.contains(RouteExecutor.Phase.FLOWER_DRIVE_IN));
            assertFalse(a + ": a FLOWER collect never seats: " + f.phases, f.phases.contains(RouteExecutor.Phase.INTAKE_SEAT));
        }
    }

    /**
     * Situation: Auto.GARDEN_SEAT_TIMEOUT_SEC = 0 (the "no seat" switch, the runner skips the seat), then a planned seat longer than the
     * timeout (Auto.GARDEN_SEAT_PLAN_SEC 1.5 s, timeout 1.0 s).
     * Expected: the plan counts no seat time with the switch off, like the robot; with the longer planned seat it counts only the
     * timeout (the robot never slides longer).
     */
    @Test
    public void thePlanCountsNoSeatWhenTheSeatIsOffAndNeverMoreThanTheTimeout() {
        double savedTimeout = BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC;
        double savedPlan = BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC;
        try {
            BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC = 0.0;
            assertEquals("no seat switch: no seat in the plan", 0.0, new TimingModel.Params().gardenSeatSec, 0.0);
            BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC = 1.0;
            BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC = 1.5;
            assertEquals("never more than the timeout", 1.0, new TimingModel.Params().gardenSeatSec, 0.0);
            BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC = 0.5;
            assertEquals("the planned seat", 0.5, new TimingModel.Params().gardenSeatSec, 0.0);
        } finally {
            BioBuzzConstants.Auto.GARDEN_SEAT_TIMEOUT_SEC = savedTimeout;
            BioBuzzConstants.Auto.GARDEN_SEAT_PLAN_SEC = savedPlan;
        }
    }

    /**
     * Situation: the GARDEN pick-up, RED and BLUE, perfect odometry.
     * Expected: the drive in and the wait at the wall aim Auto.GARDEN_SIDE_PRESS_IN into the side wall (RED x below the wall contact,
     * BLUE above it), so the bumper keeps pushing lightly on it; the back-out does not press (it ends at the wall contact x).
     */
    @Test
    public void theDriveInAimsIntoTheSideWall() {
        double press = BioBuzzConstants.Auto.GARDEN_SIDE_PRESS_IN;
        assertTrue("test premise: a press", press > 0.0);
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RemovedRoutes.gardenCarryPark().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            Watch n = run(w, 0.0);
            String what = r.id() + "/" + a;
            double pressedX = contactX(a) - press * awayFromTheWall(a);
            assertNotNull(what + ": a drive in", n.driveIn);
            assertEquals(what + ": the drive in ends pressed into the wall", pressedX, n.driveIn.end().x, 1e-6);
            assertEquals(what + ": and starts pressed too (a straight line along the wall)", pressedX, n.driveIn.start().x, 1e-6);
            assertNotNull(what + ": a wait at the wall", n.wallHold);
            assertEquals(what + ": the wait at the wall holds pressed into it", pressedX, n.wallHold.x, 1e-6);
            assertNotNull(what + ": a back-out", n.backOut);
            assertEquals(what + ": the back-out does not press", contactX(a), n.backOut.end().x, 1e-6);
            assertEquals(what + ": the simulated wall held the robot: never through it: " + w.firstClip, 0, w.clipTicks);
            assertEquals(what + ": took the 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
        }
    }
}
