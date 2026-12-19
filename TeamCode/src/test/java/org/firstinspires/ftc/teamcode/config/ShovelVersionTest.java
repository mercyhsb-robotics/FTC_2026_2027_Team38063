package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;

/**
 * Tests {@link BioBuzzConstants.Shovel#VERSION}: CURRENT keeps today's numbers, V2 swaps every shovel-dependent number at once, and
 * the INIT check, the AUTO collect plan and the TeleOp LT assist follow it.
 */
public class ShovelVersionTest {
    private static final double EPS = 1e-9;
    private static final AllianceField RED = new AllianceField(new FieldModel(), Alliance.RED);

    @After
    public void backToCurrent() {
        BioBuzzConstants.Shovel.VERSION = BioBuzzConstants.Shovel.Version.CURRENT;
    }

    private static void useV2() {
        BioBuzzConstants.Shovel.VERSION = BioBuzzConstants.Shovel.Version.V2;
    }

    /** Situation: the shipped code. Expected: CURRENT (the robot keeps today's shovel until v2 is installed), today's numbers. */
    @Test
    public void theDefaultIsTheCurrentShovelWithTodaysNumbers() {
        assertEquals(BioBuzzConstants.Shovel.Version.CURRENT, BioBuzzConstants.Shovel.VERSION);
        assertEquals(12.425, BioBuzzConstants.Shovel.extendedReachIn(), EPS);
        assertEquals(13.06, BioBuzzConstants.Shovel.swingReachIn(), EPS);
        assertEquals(6.60, BioBuzzConstants.Shovel.halfWidthIn(), EPS);
        assertEquals(BioBuzzConstants.Shovel.EXTEND_SEC, BioBuzzConstants.Shovel.extendSec(), EPS);
        assertEquals(7.0, BioBuzzConstants.Shovel.driveInMaxIn(), EPS);
        assertEquals(60.0, BioBuzzConstants.Shovel.jogDeg(), EPS);
        assertEquals(2, BioBuzzConstants.Shovel.jogCount());
        assertEquals(0.3, BioBuzzConstants.Shovel.jogHalfSec(), EPS);
        assertEquals(2.0, BioBuzzConstants.Shovel.wiggleIn(), EPS);
        assertEquals(1, BioBuzzConstants.Shovel.wiggleCount());
        assertEquals(1.0, BioBuzzConstants.Shovel.sideWiggleIn(), EPS);
        assertEquals(4.5, ConstantsCheck.collectSwingGapMinIn(), EPS);
        assertEquals("Shovel.COLLECT_JOG_DEG", BioBuzzConstants.Shovel.settingName("COLLECT_JOG_DEG"));
    }

    /** Situation: VERSION = V2. Expected: every accessor gives its V2_* value (the CAD numbers of shovel-v2.md). */
    @Test
    public void v2SwapsEveryShovelNumber() {
        useV2();
        assertEquals(BioBuzzConstants.Shovel.V2_EXTENDED_REACH_IN, BioBuzzConstants.Shovel.extendedReachIn(), EPS);
        assertEquals(12.60, BioBuzzConstants.Shovel.extendedReachIn(), EPS);
        assertEquals(13.83, BioBuzzConstants.Shovel.swingReachIn(), EPS);
        assertEquals(BioBuzzConstants.Shovel.V2_HALF_WIDTH_IN, BioBuzzConstants.Shovel.halfWidthIn(), EPS);
        assertEquals(BioBuzzConstants.Shovel.V2_EXTEND_SEC, BioBuzzConstants.Shovel.extendSec(), EPS);
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN, BioBuzzConstants.Shovel.driveInMaxIn(), EPS);
        assertEquals(8.0, BioBuzzConstants.Shovel.jogDeg(), EPS);
        assertEquals(4, BioBuzzConstants.Shovel.jogCount());
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_JOG_HALF_SEC, BioBuzzConstants.Shovel.jogHalfSec(), EPS);
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_WIGGLE_IN, BioBuzzConstants.Shovel.wiggleIn(), EPS);
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_WIGGLE_COUNT, BioBuzzConstants.Shovel.wiggleCount());
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_SIDE_WIGGLE_IN, BioBuzzConstants.Shovel.sideWiggleIn(), EPS);
        assertEquals(5.7, ConstantsCheck.collectSwingGapMinIn(), EPS);
        assertEquals("Shovel.V2_COLLECT_JOG_DEG", BioBuzzConstants.Shovel.settingName("COLLECT_JOG_DEG"));
        // the jog servo position follows the V2 jog; the servo angles themselves stay
        assertEquals(BioBuzzConstants.Shovel.positionFromStop(BioBuzzConstants.Shovel.EXTENDED_DEG - 8.0),
                BioBuzzConstants.Shovel.jogPosition(), EPS);
    }

    /**
     * Situation: V2 drives in V2_COLLECT_DRIVE_IN_MAX_IN. Expected: its longer tip stops where the CURRENT tip stops with 7.0 in (about
     * 2.75 in from the wall at the power cut), and the planned end stays the INIT check's 0.25 in in front of the FLOWER bar.
     */
    @Test
    public void theV2TipStopsWhereTheCurrentTipStops() {
        double roll = BioBuzzConstants.Shovel.COLLECT_ROLL_ALLOWANCE_IN;
        double standoff = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
        double current = ConstantsCheck.shovelTipFromWallAfterDriveIn(standoff, BioBuzzConstants.Shovel.driveInMaxIn() - roll);
        useV2();
        double v2 = ConstantsCheck.shovelTipFromWallAfterDriveIn(standoff, BioBuzzConstants.Shovel.driveInMaxIn() - roll);
        assertEquals(current, v2, 1e-6);
        assertEquals("about 2.75 in from the wall", 2.75, v2, 0.01);
        double plannedEnd = ConstantsCheck.shovelTipFromWallAfterDriveIn(standoff, BioBuzzConstants.Shovel.driveInMaxIn());
        assertTrue(plannedEnd + " in", plannedEnd >= ConstantsCheck.FLOWER_BAR_FACE_FROM_WALL_IN + ConstantsCheck.SHOVEL_BAR_GAP_MIN_IN);
    }

    /** Situation: V2 with the shipped settings. Expected: the FLOWER collect check (bar, swing gap, ranges) and both INIT checks pass. */
    @Test
    public void theInitChecksPassWithV2() {
        useV2();
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkShovelCollect(r);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
        assertTrue(ConstantsCheck.run().errors.toString(), ConstantsCheck.run().errors.isEmpty());
        assertTrue(ConstantsCheck.runBioBuzz().errors.toString(), ConstantsCheck.runBioBuzz().errors.isEmpty());
    }

    /**
     * Situation: V2 with the standoff at 5.0 in (inside Kinetic's 4.5 in floor) or the drive in 0.5 in past its value (the tip into
     * the bar). Expected: an error for each, naming the V2 setting where it is the V2 one.
     */
    @Test
    public void v2CatchesAGapTooSmallForItsSwingAndATipIntoTheBar() {
        useV2();
        double standoff = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
        double driveIn = BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN;
        try {
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = 5.0;
            BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN = 4.0;
            ConstantsCheck.Report gap = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(gap);
            assertTrue(gap.errors.toString(), gap.errors.toString().contains("Shovel.COLLECT_STANDOFF_IN ("));
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = standoff;
            BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN = driveIn + 0.5;
            ConstantsCheck.Report bar = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(bar);
            assertTrue(bar.errors.toString(), bar.errors.toString().contains("Lower V2_COLLECT_DRIVE_IN_MAX_IN"));
        } finally {
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = standoff;
            BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN = driveIn;
        }
    }

    /** Situation: V2. Expected: the TeleOp LT assist and the AUTO collect (RouteExecutor) take the V2 numbers. */
    @Test
    public void theTeleOpAssistAndTheAutoCollectUseV2() {
        useV2();
        for (FlowerAssist.Config c : new FlowerAssist.Config[]{FlowerAssist.Config.fromConstants(), RouteExecutor.Config.fromConstants().collect}) {
            assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN, c.driveInMaxIn, EPS);
            assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_WIGGLE_IN, c.wiggleIn, EPS);
            assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_SIDE_WIGGLE_IN, c.sideWiggleIn, EPS);
            assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_JOG_COUNT, c.jogCount);
            assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_WIGGLE_COUNT, c.wiggleCount);
            assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_JOG_HALF_SEC, c.jogHalfSec, EPS);
            assertEquals(BioBuzzConstants.Shovel.V2_EXTEND_SEC, c.extendSec, EPS);
        }
    }

    /** Situation: V2. Expected: the AUTO collect plan drives in the V2 distance and wiggles the V2 way; the plan time follows. */
    @Test
    public void theAutoCollectPlanUsesV2() {
        FlowerCollectPlan current = FlowerCollectPlan.plan(RED, 0);
        TimingModel.Params currentTiming = new TimingModel.Params();
        useV2();
        FlowerCollectPlan v2 = FlowerCollectPlan.plan(RED, 0);
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_DRIVE_IN_MAX_IN, v2.driveIn.length(), 1e-6);
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_WIGGLE_IN, v2.wiggleIn, EPS);
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_SIDE_WIGGLE_IN, v2.sideWiggleIn, EPS);
        assertEquals("the same spot", current.spot.x, v2.spot.x, EPS);
        assertNotEquals(current.driveIn.length(), v2.driveIn.length(), 1e-6);
        TimingModel.Params v2Timing = new TimingModel.Params();
        assertEquals(BioBuzzConstants.Shovel.V2_COLLECT_WIGGLE_COUNT, v2Timing.collectWiggleCount);
        assertEquals(BioBuzzConstants.Shovel.V2_EXTEND_SEC, v2Timing.shovelExtendSec, EPS);
        assertEquals(2.0 * BioBuzzConstants.Shovel.V2_COLLECT_JOG_COUNT * BioBuzzConstants.Shovel.V2_COLLECT_JOG_HALF_SEC,
                v2Timing.collectJogSec, 1e-6);
        assertEquals(1, currentTiming.collectWiggleCount);
    }

    /**
     * Situation: every AUTO route, both alliances, with the CURRENT shovel and with the v2 shovel (it reaches 0.175 in and swings
     * 0.77 in farther). Expected: no route ERROR at all with either (2026-12-19: route 12's "up the wall" no longer starts while the
     * longer V2 swing could reach the red wall: the V2 plan stows the shovel at the clear pose first).
     */
    @Test
    public void everyRouteHasNoErrorWithEitherShovel() {
        assertTrue(routeErrors().toString(), routeErrors().isEmpty());
        useV2();
        assertTrue(routeErrors().toString(), routeErrors().isEmpty());
    }

    /**
     * Situation: route 12 (M&Ms FIRST), both alliances: after the side-wall FLOWER collect "up the wall" heads toward the red wall
     * (CURRENT: the swing stays 0.44 in inside it at worst; V2 would reach 0.33 in past it). Expected: CURRENT swings in on the way
     * (no stow first, the plan and the pictures unchanged); V2 stows standing at the clear pose first, Shovel.V2_EXTEND_SEC more.
     * No other route stows first with either shovel.
     */
    @Test
    public void onlyRoute12StowsFirstAndOnlyWithV2() {
        List<String> current = stowFirstCollects();
        assertTrue(current.toString(), current.isEmpty());
        double currentSec = RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS_FIRST).forAlliance(Alliance.RED).analyze().totalSeconds();
        useV2();
        assertEquals(Arrays.asList(PartnerTeamRoutes.M_AND_MS_FIRST + " RED step 4", PartnerTeamRoutes.M_AND_MS_FIRST + " BLUE step 4"),
                stowFirstCollects());
        RouteAnalysis v2 = RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS_FIRST).forAlliance(Alliance.RED).analyze();
        assertTrue(v2.totalSeconds() + " s", v2.totalSeconds() <= 30.0);
        assertTrue("V2 adds the swing in standing still: " + currentSec + " -> " + v2.totalSeconds(),
                v2.totalSeconds() > currentSec + BioBuzzConstants.Shovel.V2_EXTEND_SEC - 0.3);
    }

    /** "id ALLIANCE step N" of every FLOWER collect (main plan) whose plan stows the shovel before the next step. */
    private static List<String> stowFirstCollects() {
        List<String> out = new ArrayList<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                for (RouteAnalysis.StepInfo info : r.forAlliance(a).analyze().steps()) {
                    if (info.collect != null && info.collect.stowFirst) {
                        out.add(r.id() + " " + a + " step " + (info.index + 1));
                    }
                }
            }
        }
        return out;
    }

    /** "id ALLIANCE RULE step N: message" of each route ERROR. */
    private static List<String> routeErrors() {
        List<String> out = new ArrayList<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                for (Issue i : RouteValidator.check(r.forAlliance(a))) {
                    if (i.isError()) {
                        out.add(r.id() + " " + a + " " + i.rule + " step " + i.stepNumber() + ": " + i.message);
                    }
                }
            }
        }
        return out;
    }

    /** Situation: the INIT screens and the match log. Expected: one short line per shovel (at most 42 characters), the numbers in the log. */
    @Test
    public void theScreenLineAndTheLogNameTheShovel() {
        assertEquals("Shovel: CURRENT", BioBuzzConstants.Shovel.screenLine());
        assertTrue(BioBuzzConstants.Shovel.describe(), BioBuzzConstants.Shovel.describe().startsWith("CURRENT: reach 12.43 in"));
        useV2();
        assertTrue(BioBuzzConstants.Shovel.screenLine().length() <= 42);
        assertEquals("Shovel: V2 (new CAD)", BioBuzzConstants.Shovel.screenLine());
        assertTrue(BioBuzzConstants.Shovel.describe(), BioBuzzConstants.Shovel.describe().contains("V2: reach 12.60 in (swing 13.83)"));
        assertTrue(BioBuzzConstants.Shovel.describe(), BioBuzzConstants.Shovel.describe().contains("jog 8 deg x 4"));
    }
}
