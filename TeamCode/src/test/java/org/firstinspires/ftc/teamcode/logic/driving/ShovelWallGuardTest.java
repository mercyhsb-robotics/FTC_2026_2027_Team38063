package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.ShovelClearance;

/**
 * The shovel wall guard (user 2026-12-19, Shovel.WALL_GUARD_MARGIN_IN): the shovel left out after backing clear of a FLOWER is
 * stowed before it, or its swing in, can reach a field wall, the HIVE or a FLOWER; and no route plans a stay-out inside the margin.
 * Every test runs with the CURRENT and the V2 shovel.
 */
public class ShovelWallGuardTest {
    private static final AllianceField RED = new AllianceField(new FieldModel(), Alliance.RED);
    private static final double DT = 0.02;

    @After
    public void backToCurrent() {
        BioBuzzConstants.Shovel.VERSION = BioBuzzConstants.Shovel.Version.CURRENT;
    }

    /** The result of {@link #drive}: when the guard stowed (NaN = never), the smallest gap seen while out or swinging in. */
    private static final class Run {
        double stowSec = Double.NaN;
        double leastGapIn = Double.POSITIVE_INFINITY;
        String note = "";
    }

    /**
     * A robot with the shovel out moves from {@code start} at a steady field velocity (in/s, rad/s) for up to 4 s; the guard runs every
     * 20 ms loop. Once it stows, the shovel swings in for Shovel.extendSec() while the robot keeps going. The gap of the swing envelope
     * (it holds the extended shovel) to everything but FLOWER {@code skip} is recorded until the swing has ended.
     */
    private static Run drive(Pose2 start, double vx, double vy, double omega, int skip) {
        ShovelWallGuard guard = new ShovelWallGuard(RED);
        double stow = BioBuzzConstants.Shovel.extendSec();
        Run r = new Run();
        for (double t = 0.0; t <= 4.0 + 1e-9; t += DT) {
            Pose2 p = new Pose2(start.x + vx * t, start.y + vy * t, start.heading + omega * t);
            guard.observe(t, p);
            if (!Double.isNaN(r.stowSec) && t > r.stowSec + stow) {
                break;          // the shovel is in
            }
            r.leastGapIn = Math.min(r.leastGapIn, ShovelClearance.nearest(RED, p, skip).gapIn);
            if (Double.isNaN(r.stowSec)) {
                ShovelClearance.Gap g = guard.check(p, skip, stow, BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN);
                if (g != null) {
                    r.stowSec = t;
                    r.note = ShovelWallGuard.logLine(g);
                }
            }
        }
        return r;
    }

    private static List<BioBuzzConstants.Shovel.Version> versions() {
        List<BioBuzzConstants.Shovel.Version> out = new ArrayList<BioBuzzConstants.Shovel.Version>();
        for (BioBuzzConstants.Shovel.Version v : BioBuzzConstants.Shovel.Version.values()) {
            out.add(v);
        }
        return out;
    }

    /**
     * Situation: the shovel still out after a FLOWER, the robot drives at 20 in/s straight at the red wall, facing it (as a leg that
     * leaves a FLOWER toward the wall would). Expected: the guard stows it early, with the line "shovel stowed early: ... from the
     * field wall", and neither the out shovel nor its swing in ever reaches the wall; without the guard it would (the robot gets
     * within the reach).
     */
    @Test
    public void drivingAtTheWallStowsTheShovelBeforeItCanReachIt() {
        for (BioBuzzConstants.Shovel.Version v : versions()) {
            BioBuzzConstants.Shovel.VERSION = v;
            Run r = drive(Pose2.ofDegrees(32.0, 100.0, 180.0), -20.0, 0.0, 0.0, -1);
            assertFalse(v + ": the guard stowed it", Double.isNaN(r.stowSec));
            assertTrue(v + ": " + r.note, r.note.startsWith("shovel stowed early: ") && r.note.endsWith(" in from the field wall"));
            assertTrue(v + ": never into the wall, least gap " + r.leastGapIn, r.leastGapIn > 0.0);
            // left out, the extended shovel would have hit the wall within half a second after its swing in would have ended
            double atStow = 32.0 - 20.0 * r.stowSec;
            assertTrue(v + ": stowed at x " + atStow + " in", atStow - 20.0 * (BioBuzzConstants.Shovel.extendSec() + 0.5)
                    - BioBuzzConstants.Shovel.extendedReachIn() < 0.0);
        }
    }

    /**
     * Situation: the same, toward the HIVE: facing it, 30 in short of its frame, at 20 in/s. Expected: stowed early ("... from the
     * HIVE"), never into it.
     */
    @Test
    public void drivingAtTheHiveStowsTheShovelBeforeItCanReachIt() {
        Rect hive = RED.hiveFrame();
        double y = 0.5 * (hive.minY + hive.maxY);
        for (BioBuzzConstants.Shovel.Version v : versions()) {
            BioBuzzConstants.Shovel.VERSION = v;
            Run r = drive(Pose2.ofDegrees(hive.minX - 30.0, y, 0.0), 20.0, 0.0, 0.0, -1);
            assertFalse(v + ": the guard stowed it", Double.isNaN(r.stowSec));
            assertTrue(v + ": " + r.note, r.note.endsWith(" in from the HIVE"));
            assertTrue(v + ": never into the HIVE, least gap " + r.leastGapIn, r.leastGapIn > 0.0);
        }
    }

    /**
     * Situation: backed clear of the red-wall FLOWER (front CLEAR_BEFORE_STOW_IN from its plate), the robot backs on out or strafes
     * along the wall at 10 in/s (the side-to-side wiggle), the collected FLOWER left out as the runners do. Expected: the guard never
     * stows the shovel: moving away or along a wall does not close the gap (only the velocity toward it counts).
     */
    @Test
    public void backingAwayOrStrafingAlongTheWallKeepsTheShovelOut() {
        for (BioBuzzConstants.Shovel.Version v : versions()) {
            BioBuzzConstants.Shovel.VERSION = v;
            Pose2 clear = FlowerCollectPlan.plan(RED, 0).clear;
            for (double[] vel : new double[][]{{10.0, 0.0}, {0.0, 10.0}, {0.0, -10.0}}) {
                Run r = new Run();
                ShovelWallGuard guard = new ShovelWallGuard(RED);
                for (double t = 0.0; t <= 0.3 + 1e-9; t += DT) {
                    Pose2 p = new Pose2(clear.x + vel[0] * t, clear.y + vel[1] * t, clear.heading);
                    guard.observe(t, p);
                    if (guard.check(p, 0, BioBuzzConstants.Shovel.extendSec(), BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN) != null) {
                        r.stowSec = t;
                    }
                }
                assertTrue(v + " moving " + vel[0] + ", " + vel[1] + ": no early stow", Double.isNaN(r.stowSec));
            }
        }
    }

    /**
     * Situation: the robot stands with the shovel out at the red-wall FLOWER's spot (front COLLECT_STANDOFF_IN from the plate).
     * Expected: counted, that FLOWER's plate is the nearest obstacle, the standoff minus the swing past the front away, and a margin
     * past that gap stows the shovel; left out (the runners leave out the FLOWER they watch the shovel at), only the field wall behind
     * it counts and the shovel stays. (The runners never call the guard in the drive in itself: there the shovel is meant to be at the
     * FLOWER, next to its wall.)
     */
    @Test
    public void theCollectedFlowerIsLeftOut() {
        for (BioBuzzConstants.Shovel.Version v : versions()) {
            BioBuzzConstants.Shovel.VERSION = v;
            Pose2 spot = FlowerCollectPlan.plan(RED, 0).spot;
            ShovelClearance.Gap nearest = ShovelClearance.nearest(RED, spot, -1);
            assertEquals(v + ": the FLOWER plate is the nearest", 0, nearest.obstacle);
            double swingPastFront = BioBuzzConstants.Shovel.swingReachIn() - BioBuzzConstants.Robot.FRONT_EXTENT_IN;
            assertEquals(v + ": standoff minus the swing past the front", BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN - swingPastFront,
                    nearest.gapIn, 1e-6);
            assertNotEquals(v + ": left out", 0, ShovelClearance.nearest(RED, spot, 0).obstacle);
            // standing still, with a margin just past that plate gap: counted it stows, left out it stays
            ShovelWallGuard guard = new ShovelWallGuard(RED);
            guard.observe(0.0, spot);
            double margin = nearest.gapIn + 0.5;
            assertTrue(v + ": counted", guard.check(spot, -1, BioBuzzConstants.Shovel.extendSec(), margin) != null);
            assertTrue(v + ": left out", guard.check(spot, 0, BioBuzzConstants.Shovel.extendSec(), margin) == null);
        }
    }

    /**
     * Situation: every AUTO route, RED and BLUE, with the CURRENT and the V2 shovel, with the shipped stay-down (0 s) and with
     * Kinetic's longest (2 s). Expected: no ERROR at all, so none of the shovel ones: the swing in on the next leg, the side-to-side
     * wiggle inside the wall guard margin, a stay-down the plan cannot end in time.
     */
    @Test
    public void everyRouteKeepsTheShovelOffTheWallsWithEitherShovel() {
        double stayDown = BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC;
        try {
            for (double s : new double[]{stayDown, 2.0}) {
                BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC = s;
                for (BioBuzzConstants.Shovel.Version v : versions()) {
                    BioBuzzConstants.Shovel.VERSION = v;
                    List<String> errors = new ArrayList<String>();
                    for (AutoRoute r : RouteCatalog.all()) {
                        for (Alliance a : Alliance.values()) {
                            for (Issue i : RouteValidator.check(r.forAlliance(a))) {
                                if (i.isError()) {
                                    errors.add(r.id() + " " + a + ": " + i);
                                }
                            }
                        }
                    }
                    assertTrue(v + ", stay-down " + s + " s: " + errors, errors.isEmpty());
                }
            }
        } finally {
            BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC = stayDown;
        }
    }

    /**
     * Situation: route 12's "up the wall" leg, from the side-wall FLOWER's clear pose diagonally toward the red wall. Expected: the
     * plan's longest stay-down there is short of Kinetic's 2 s (the leg brings the swing inside the margin), and 0 s for V2.
     */
    @Test
    public void thePlanEndsTheStayDownBeforeALegTowardTheWall() {
        for (BioBuzzConstants.Shovel.Version v : versions()) {
            BioBuzzConstants.Shovel.VERSION = v;
            FlowerCollectPlan c = FlowerCollectPlan.plan(RED, 0);
            AutoRoute leg = AutoRoute.builder("leg").start(c.clear.x, c.clear.y, 180.0)
                    .driveConstant(10.639, 92.088, 180.0).via(10.639, 70.0).via(10.639, 70.0).build();
            double max = ShovelClearance.stayDownMaxSec(RED, c.clear, leg.analyze().step(1).path, ShovelClearance.STAY_DOWN_CAP_SEC,
                    BioBuzzConstants.Shovel.WALL_GUARD_MARGIN_IN);
            assertTrue(v + ": " + max + " s", max < ShovelClearance.STAY_DOWN_CAP_SEC);
        }
    }
}
