package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.KineticTunable;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;

/** The GARDEN pick-up of all 4 in the plan. */
public class GardenWiggleTest {
    private static final double EPS = 1e-9;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double FRAC = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION;
    private final int shippedCount = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
    private final double shippedBack = BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN;
    private final double shippedDwell = BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC;

    @After
    public void restore() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = shippedCount;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = shippedBack;
        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = shippedDwell;
    }

    private static Step.Intake garden() {
        return (Step.Intake) AutoRoute.builder("g").start(9.5, 30, -90).intakeGarden(5.9, 1.4, 9.5, FRONT + 0.2, -90, 4).build().step(1);
    }

    private static RouteAnalysis.StepInfo firstGarden(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                return info;
            }
        }
        throw new AssertionError("no GARDEN INTAKE in " + plan.route().id());
    }

    /** Situation: the shipped settings. Expected: one wiggle of 6.0 in, a 0.2 s wall stop (the mentor's ask). */
    @Test
    public void theShippedWiggleIsOnceAndSixInches() {
        assertEquals(1, BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT);
        assertEquals(6.0, BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, 0.0);
        assertEquals(0.2, BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC, 0.0);
        assertTrue("6 in stays in front of the 7 in line-up pose", BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN < BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
    }

    @Test
    public void theWiggleBacksUpAlongTheLineAndComesBackToThePickUpPoseNeverDeeper() {
        StraightPickup sp = StraightPickup.of(garden());
        assertFalse("no standing dwell", sp.dwells);
        assertEquals(1, sp.wiggles);
        assertEquals(6.0, sp.wiggleBackIn, EPS);
        assertTrue("starts at the pick-up pose", sp.wiggleOut.start().distanceTo(sp.pickUp) < EPS);
        assertTrue("ends at the pick-up pose", sp.wiggleIn.end().distanceTo(sp.pickUp) < EPS);
        Pose2 backed = sp.wiggleOut.end();
        assertEquals("backed up 6 in, away from the wall (facing it: up the field)", sp.pickUp.y + 6.0, backed.y, EPS);
        assertEquals(sp.pickUp.x, backed.x, EPS);
        for (DrivePath leg : new DrivePath[] {sp.wiggleOut, sp.wiggleIn}) {
            for (int i = 0; i <= 20; i++) {
                Pose2 p = leg.poseAt(leg.length() * i / 20.0);
                assertTrue("never deeper than the pick-up pose: " + p, sp.alongIn(p) <= sp.standoffIn + EPS);
                assertTrue("never behind the line-up pose: " + p, sp.alongIn(p) >= -EPS);
                assertEquals("on the line in", 0.0, sp.offLineIn(p), 1e-6);
                assertEquals("never turns", sp.pickUp.heading, p.heading, 1e-9);
            }
        }
        // the copies the runner makes keep the wiggle and the no-dwell rule
        assertEquals(1, sp.startingAt(sp.lineUp).wiggles);
        assertEquals(1, sp.alongside(sp.lineUp).wiggles);
        assertFalse(sp.startingAt(sp.lineUp).dwells);
    }

    /** The floor one stands for its dwell (as before). */
    @Test
    public void aFloorPickUpStandsAndAZeroSettingGardenGoesInAndOutAtOnce() {
        Step.Intake floor = (Step.Intake) AutoRoute.builder("f").start(40, 40, -90).intakeFloor(40, 20, 40, 30, -90, 1).build().step(1);
        StraightPickup f = StraightPickup.of(floor);
        assertTrue(f.dwells);
        assertEquals(0, f.wiggles);
        assertNull(f.wiggleOut);
        TimingModel m = new TimingModel();
        assertEquals(floor.dwellSec(), m.atPickupSeconds(f, floor, false), 0.0);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        assertEquals(0, StraightPickup.of(garden()).wiggles);
        double pause = BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC;
        assertEquals("only the wait at the wall", pause, m.atPickupSeconds(StraightPickup.of(garden()), garden(), false), 1e-12);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 1;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 0.0;
        assertEquals(0, StraightPickup.of(garden()).wiggles);
        assertEquals(0.0, m.gardenWiggleSeconds(StraightPickup.of(garden()), false), 0.0);
        assertEquals("only the wait at the wall", pause, m.atPickupSeconds(StraightPickup.of(garden()), garden(), false), 1e-12);
    }

    /** BOTH wiggle with no standing (drive in + wiggle + back-out): the GARDEN always wiggles (2026-12-09); holding 1. */
    @Test
    public void withoutRoomForAllTheGardenPollenItStillWiggles() {
        RouteAnalysis.StepInfo empty = firstGarden(holding(4).analyze());
        RouteAnalysis.StepInfo one = firstGarden(holding(3).analyze());
        assertEquals(0, empty.pollenBefore);
        assertEquals(1, one.pollenBefore);
        assertEquals(1, empty.straightPickup.wiggles);
        assertFalse(empty.straightPickup.dwells);
        assertEquals(1, one.straightPickup.wiggles);
        assertFalse(one.straightPickup.dwells);
        TimingModel m = new TimingModel();
        StraightPickup e = empty.straightPickup;
        // the slide onto the side wall first (2026-12-18)
        assertEquals("no standing", m.gardenSeatSeconds(e) + m.legSeconds(e.approach, FRAC) + m.gardenWiggleSeconds(e, false) + m.gardenWallPauseSeconds(e)
                + m.legSeconds(e.retreatPath, FRAC, true), empty.pickupSec, 1e-9);
        StraightPickup o = one.straightPickup;
        Step.Intake in = (Step.Intake) one.step;
        assertEquals("no standing either", m.gardenSeatSeconds(o) + m.legSeconds(o.approach, FRAC, true) + m.gardenWiggleSeconds(o, true)
                + m.gardenWallPauseSeconds(o) + m.legSeconds(o.retreatPath, FRAC, true), one.pickupSec, 1e-9);
        assertEquals(m.gardenWallPauseSeconds(o), m.atPickupSeconds(o, in, true) - m.gardenWiggleSeconds(o, true), 1e-12);
    }

    /** It wiggles too (the GARDEN always wiggles); its time is the wiggle, not the dwell. */
    @Test
    public void theGardenShortcutWigglesToo() {
        int seen = 0;
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                RouteAnalysis plan = s.template.build(start).analyze();
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                        Step.Intake in = (Step.Intake) info.step;
                        assertEquals("test premise: the shortcut takes 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, in.expectedCount());
                        assertEquals("test premise: it holds 0", 0, info.pollenBefore);
                        assertEquals(plan.route().id() + ": it wiggles", 1, info.straightPickup.wiggles);
                        assertFalse(plan.route().id() + ": no standing", info.straightPickup.dwells);
                        assertEquals(plan.route().id() + ": the wiggle and the waits are its time", plan.timing().gardenWiggleSeconds(info.straightPickup, false)
                                + plan.timing().gardenWallPauseSeconds(info.straightPickup), plan.timing().atPickupSeconds(info.straightPickup, in, false), 1e-12);
                        seen++;
                    }
                }
            }
        }
        assertTrue("found the GARDEN shortcut", seen > 0);
    }

    /** Shoots {@code shots} of the 4 pre-loads, drives to the GARDEN line-up pose and takes the GARDEN. */
    private static AutoRoute holding(int shots) {
        return AutoRoute.builder("hold").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(shots)
                .driveConstant(9.5, FRONT + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build();
    }

    /** It stops at the line-up pose; Kinetic's max never goes behind it. */
    @Test
    public void theBackUpNeverGoesBehindTheLineUpPose() throws Exception {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 20.0;
        StraightPickup sp = StraightPickup.of(garden());
        assertEquals(sp.standoffIn, sp.wiggleBackIn, EPS);
        assertTrue(sp.wiggleOut.end().distanceTo(sp.lineUp) < 1e-9);
        KineticTunable back = BioBuzzConstants.Auto.class.getField("GARDEN_WIGGLE_BACK_IN").getAnnotation(KineticTunable.class);
        assertTrue("Kinetic max " + back.max() + " <= the standoff", back.max() <= BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
    }

    /** Drive in + the wiggle (back-up leg and drive-in leg of 6 in, each with its settle) + back-out: no dwell at all. */
    @Test
    public void aFullGardenPickUpHasNoStandingDwell() {
        TimingModel m = new TimingModel();
        Step.Intake in = garden();
        StraightPickup sp = StraightPickup.of(in);
        double wiggle = m.legSeconds(sp.wiggleOut, FRAC) + m.legSeconds(sp.wiggleIn, FRAC);
        assertEquals(wiggle, m.gardenWiggleSeconds(sp, false), EPS);
        assertEquals(wiggle + m.gardenWallPauseSeconds(sp), m.atPickupSeconds(sp, in, false), EPS);
        assertTrue("about 1.4 s: " + wiggle, wiggle > 1.2 && wiggle < 1.6);
        // 6 in at 30 % of the cruise speed, twice, each with its settle
        assertEquals(2 * (m.translationSeconds(6.0, FRAC) + BioBuzzConstants.Auto.SETTLE_SEC), wiggle, 1e-9);
        double inOut = m.legSeconds(sp.approach, FRAC) + m.legSeconds(sp.retreatPath, FRAC);
        // and the slide onto the side wall before the drive in (2026-12-18)
        double waits = m.gardenWallPauseSeconds(sp) + m.gardenSeatSeconds(sp);
        assertEquals("no dwell, only the waits at the wall", inOut + wiggle + waits, m.straightPickupSeconds(sp, in, false, false), EPS);
        assertTrue("shorter than the old stand", wiggle < in.dwellSec());
        for (double dwell : new double[] {0.5, 5.0}) {
            BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = dwell;
            Step.Intake other = garden();
            assertEquals(dwell, other.dwellSec(), 0.0);
            assertEquals("the dwell " + dwell + " s changes nothing", inOut + wiggle + waits, m.straightPickupSeconds(StraightPickup.of(other), other, false, false), EPS);
        }
    }

    /** The GARDEN step takes drive in + wiggle + back-out (none: drive in + back-out), never a dwell. */
    @Test
    public void route5HasNoDwellAndItsStepListNamesTheWiggle() {
        AutoRoute r = RemovedRoutes.gardenCarryPark();
        RouteAnalysis with = r.analyze();
        RouteAnalysis.StepInfo g = firstGarden(with);
        TimingModel m = with.timing();
        StraightPickup sp = g.straightPickup;
        double wiggle = m.gardenWiggleSeconds(sp, g.pollenBefore > 0);
        assertTrue("wiggle " + wiggle, wiggle > 1.2);
        double waits = m.gardenWallPauseSeconds(sp);
        double seat = m.gardenSeatSeconds(sp);        // the slide onto the side wall first (2026-12-18)
        assertEquals(seat + m.legSeconds(sp.approach, FRAC) + wiggle + waits + m.legSeconds(sp.retreatPath, FRAC, true), g.pickupSec, 1e-9);
        boolean listed = false;
        for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
            listed |= line.text.equals("Take 4 POLLEN at GARDEN (wiggle)");
        }
        assertTrue("the step list names the wiggle", listed);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        RouteAnalysis without = r.analyze();
        RouteAnalysis.StepInfo g0 = firstGarden(without);
        assertEquals(0, g0.straightPickup.wiggles);
        double oneWait = m.gardenWallPauseSeconds(g0.straightPickup);
        assertEquals("seat, in, one wait, out", seat + m.legSeconds(sp.approach, FRAC) + oneWait + m.legSeconds(sp.retreatPath, FRAC, true), g0.pickupSec, 1e-9);
        assertEquals("the wiggle and its wait are the only difference", with.totalSeconds() - wiggle - (waits - oneWait), without.totalSeconds(), 1e-6);
        for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
            assertFalse("no wiggle, no wiggle words: " + line.text, line.text.contains("wiggle"));
        }
    }

    /** Every route with a GARDEN pick-up: the catalog, the GARDEN start shortcut from its standard starts. */
    private static List<AutoRoute> gardenRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        List<AutoRoute> red = new ArrayList<AutoRoute>(RouteCatalog.all());
        red.addAll(RemovedRoutes.all());
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                red.add(s.template.build(start));
            }
        }
        for (AutoRoute r : red) {
            for (Step s : r.steps()) {
                if (s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.GARDEN) {
                    out.add(r);
                    break;
                }
            }
        }
        return out;
    }

    /** The wiggle is still shorter than the old 3.0 s stand, and no route gets a time ERROR (over 30 s). */
    @Test
    public void theLongestWiggleKineticAcceptsNeverRefusesAGardenRoute() throws Exception {
        List<AutoRoute> routes = gardenRoutes();
        assertTrue("some GARDEN routes: " + routes.size(), routes.size() >= 5);
        KineticTunable back = BioBuzzConstants.Auto.class.getField("GARDEN_WIGGLE_BACK_IN").getAnnotation(KineticTunable.class);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = back.max();
        StraightPickup longest = StraightPickup.of(garden());
        assertTrue("the longest wiggle is shorter than the old stand", new TimingModel().gardenWiggleSeconds(longest, false) < shippedDwell);
        for (AutoRoute red : routes) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                RouteAnalysis plan = r.analyze();
                assertTrue(r.id() + "/" + a + " fits the 30 s AUTO: " + plan.totalSeconds(), plan.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                for (Issue i : RouteValidator.check(r)) {
                    assertFalse(r.id() + "/" + a + ": " + i, i.isError() && i.rule == Issue.Rule.TIME_G401);
                }
            }
        }
    }
}
