package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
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
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;

/**
 * The GARDEN front-back wiggle in the plan (robot day: the POLLEN stayed on the wall when the robot only drove straight in).
 * After the drive in the robot backs up {@code Auto.GARDEN_WIGGLE_BACK_IN} and drives in again to the same pose, never deeper. It runs
 * INSIDE the GARDEN dwell (intake on), so with the shipped numbers no route gets longer.
 */
public class GardenWiggleTest {
    private static final double EPS = 1e-9;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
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

    /** Situation: the shipped settings. Expected: one wiggle of 2.0 in (the robot-day ask: "once"). */
    @Test
    public void theShippedWiggleIsOnceAndTwoInches() {
        assertEquals(1, BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT);
        assertEquals(2.0, BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, 0.0);
    }

    /**
     * Situation: a GARDEN pick-up facing the audience wall.
     * Expected: the wiggle backs up 2 in straight along the heading from the pick-up pose and drives in again to exactly that pose:
     * no pose of it is deeper (closer to the wall) than the pick-up pose, none is beside the line in.
     */
    @Test
    public void theWiggleBacksUpAlongTheLineAndComesBackToThePickUpPoseNeverDeeper() {
        StraightPickup sp = StraightPickup.of(garden());
        assertEquals(1, sp.wiggles);
        assertEquals(2.0, sp.wiggleBackIn, EPS);
        assertTrue("starts at the pick-up pose", sp.wiggleOut.start().distanceTo(sp.pickUp) < EPS);
        assertTrue("ends at the pick-up pose", sp.wiggleIn.end().distanceTo(sp.pickUp) < EPS);
        Pose2 backed = sp.wiggleOut.end();
        assertEquals("backed up 2 in, away from the wall (facing it: up the field)", sp.pickUp.y + 2.0, backed.y, EPS);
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
        // the copies the runner makes keep the wiggle
        assertEquals(1, sp.startingAt(sp.lineUp).wiggles);
        assertEquals(1, sp.alongside(sp.lineUp).wiggles);
    }

    /** Situation: a floor pick-up, and a GARDEN one with the count or the back-up at 0. Expected: no wiggle (the old straight pick-up). */
    @Test
    public void aFloorPickUpOrAZeroSettingHasNoWiggle() {
        Step.Intake floor = (Step.Intake) AutoRoute.builder("f").start(40, 40, -90).intakeFloor(40, 20, 40, 30, -90, 1).build().step(1);
        StraightPickup f = StraightPickup.of(floor);
        assertEquals(0, f.wiggles);
        assertNull(f.wiggleOut);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        assertEquals(0, StraightPickup.of(garden()).wiggles);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 1;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 0.0;
        assertEquals(0, StraightPickup.of(garden()).wiggles);
        assertEquals(0.0, new TimingModel().gardenWiggleSeconds(StraightPickup.of(garden()), false), 0.0);
    }

    /**
     * Situation: the plan of a GARDEN pick-up after a volley of 4 (holds 0) and after a volley of 3 (holds 1, room for only 3 of 4).
     * Expected: the first wiggles, inside the dwell (its time is the same as with no wiggle); the second does not wiggle (the G407
     * intake clock is short, the wiggle would use it up).
     */
    @Test
    public void noWiggleWithoutRoomForAllTheGardenPollen() {
        RouteAnalysis.StepInfo empty = firstGarden(holding(4).analyze());
        RouteAnalysis.StepInfo one = firstGarden(holding(3).analyze());
        assertEquals(0, empty.pollenBefore);
        assertEquals(1, one.pollenBefore);
        assertEquals(1, empty.straightPickup.wiggles);
        assertEquals(0, one.straightPickup.wiggles);
        TimingModel m = new TimingModel();
        Step.Intake in = (Step.Intake) empty.step;
        assertEquals(m.straightPickupSeconds(empty.straightPickup.withoutWiggle(), in, false, true), empty.pickupSec, 1e-9);
    }

    /**
     * Situation: the "take 3" GARDEN start shortcut (holds 0, room for 4, asks for 3), and the rule itself.
     * Expected: no wiggle: the intake must stop after 3, and a wiggle would change how many come in. The rule needs all 4 asked AND
     * room for all 4.
     */
    @Test
    public void noWiggleWhenTheStepTakesFewerThanAllFour() {
        assertTrue(StraightPickup.wiggleFits(GameRules.GARDEN_POLLEN, GameRules.POLLEN_CAPACITY));
        assertFalse(StraightPickup.wiggleFits(GameRules.GARDEN_POLLEN - 1, GameRules.POLLEN_CAPACITY));
        assertFalse(StraightPickup.wiggleFits(GameRules.GARDEN_POLLEN, GameRules.GARDEN_POLLEN - 1));
        int seen = 0;
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                RouteAnalysis plan = s.template.build(start).analyze();
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                        Step.Intake in = (Step.Intake) info.step;
                        assertEquals("test premise: the shortcut takes 3", 3, in.expectedCount());
                        assertEquals("test premise: it holds 0", 0, info.pollenBefore);
                        assertEquals(plan.route().id() + ": no wiggle", 0, info.straightPickup.wiggles);
                        seen++;
                    }
                }
            }
        }
        assertTrue("found the GARDEN shortcut", seen > 0);
    }

    /** Shoots {@code shots} of the 4 pre-loads, drives to the GARDEN line-up pose and takes the GARDEN (RED frame, facing the wall). */
    private static AutoRoute holding(int shots) {
        return AutoRoute.builder("hold").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(shots)
                .driveConstant(9.5, FRONT + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build();
    }

    /** Situation: a back-up longer than the 7 in line-up standoff (only possible past Kinetic's range). Expected: it stops at the line-up pose. */
    @Test
    public void theBackUpNeverGoesBehindTheLineUpPose() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 20.0;
        StraightPickup sp = StraightPickup.of(garden());
        assertEquals(sp.standoffIn, sp.wiggleBackIn, EPS);
        assertTrue(sp.wiggleOut.end().distanceTo(sp.lineUp) < 1e-9);
    }

    /**
     * Situation: the time of a GARDEN pick-up, with the shipped 3.0 s dwell and with a dwell (0.5 s) shorter than the wiggle.
     * Expected: drive in + the longer of the dwell and the wiggle (back-up leg and drive-in leg, each with its settle) + back-out.
     * Shipped: the 1.3 s wiggle fits inside the dwell and adds nothing. Short dwell: only the extra wiggle time counts.
     */
    @Test
    public void theWiggleRunsInsideTheDwell() {
        TimingModel m = new TimingModel();
        Step.Intake in = garden();
        StraightPickup sp = StraightPickup.of(in);
        double frac = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION;
        double wiggle = m.legSeconds(sp.wiggleOut, frac) + m.legSeconds(sp.wiggleIn, frac);
        assertEquals(wiggle, m.gardenWiggleSeconds(sp, false), EPS);
        assertTrue("about 1.3 s: " + wiggle, wiggle > 1.0 && wiggle < 1.6);
        // 2 in at 30 % of the cruise speed, twice, each with its settle
        assertEquals(2 * (m.translationSeconds(2.0, frac) + BioBuzzConstants.Auto.SETTLE_SEC), wiggle, 1e-9);
        double inOut = m.legSeconds(sp.approach, frac) + m.legSeconds(sp.retreatPath, frac);
        assertEquals(3.0, in.dwellSec(), 0.0);
        assertEquals("fits inside the dwell", inOut + in.dwellSec(), m.straightPickupSeconds(sp, in), EPS);
        assertEquals(m.straightPickupSeconds(sp.withoutWiggle(), in), m.straightPickupSeconds(sp, in), EPS);

        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = 0.5;
        Step.Intake shortDwell = garden();
        assertEquals(0.5, shortDwell.dwellSec(), 0.0);
        assertEquals("the wiggle is longer: it counts", inOut + wiggle, m.straightPickupSeconds(StraightPickup.of(shortDwell), shortDwell), EPS);
    }

    /**
     * Situation: route 5 (shoot 4, GARDEN 4, park), planned with and without the wiggle.
     * Expected: the GARDEN step and the whole route take the same time (the wiggle is inside the dwell); the step list says
     * "front-back wiggle".
     */
    @Test
    public void route5KeepsItsTimeAndItsStepListNamesTheWiggle() {
        AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK);
        RouteAnalysis with = r.analyze();
        RouteAnalysis.StepInfo g = firstGarden(with);
        double wiggle = with.timing().gardenWiggleSeconds(g.straightPickup, g.pollenBefore > 0);
        assertTrue(wiggle > 1.0);
        boolean listed = false;
        for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
            listed |= line.text.equals("Take 4 POLLEN at GARDEN (front-back wiggle)");
        }
        assertTrue("the step list names the wiggle", listed);
        assertTrue("the route note names the wiggle", r.step(g.index).note().contains("WIGGLES front-back once"));
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        RouteAnalysis without = r.analyze();
        assertEquals(0, firstGarden(without).straightPickup.wiggles);
        assertEquals(firstGarden(without).durationSec, firstGarden(with).durationSec, 1e-6);
        assertEquals(without.totalSeconds(), with.totalSeconds(), 1e-6);
        for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
            assertFalse("no wiggle, no wiggle words: " + line.text, line.text.contains("wiggle"));
        }
    }

    /** Every route the robot can run with a GARDEN pick-up: the catalog and the GARDEN start shortcut from its standard starts. */
    private static List<AutoRoute> gardenRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        List<AutoRoute> red = new ArrayList<AutoRoute>(RouteCatalog.all());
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

    /**
     * Situation: the longest wiggle Kinetic accepts (1 wiggle of 3 in), every GARDEN route, RED and BLUE.
     * Expected: it still fits inside the shipped GARDEN dwell, so every route takes the same time as with no wiggle; no route gets a
     * time ERROR (over 30 s), so no wiggle value Kinetic saves can refuse a route at INIT.
     */
    @Test
    public void theLongestWiggleKineticAcceptsNeverMakesAGardenRouteLonger() {
        List<AutoRoute> routes = gardenRoutes();
        assertTrue("some GARDEN routes: " + routes.size(), routes.size() >= 5);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        List<Double> noWiggle = new ArrayList<Double>();
        for (AutoRoute red : routes) {
            for (Alliance a : Alliance.values()) {
                noWiggle.add(red.forAlliance(a).analyze().totalSeconds());
            }
        }
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 1;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 3.0;
        int k = 0;
        for (AutoRoute red : routes) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                RouteAnalysis plan = r.analyze();
                assertEquals(r.id() + "/" + a + ": same time as with no wiggle", noWiggle.get(k++), plan.totalSeconds(), 1e-6);
                assertTrue(r.id() + "/" + a + " fits the 30 s AUTO: " + plan.neededSeconds(), plan.neededSeconds() <= GameRules.AUTO_DURATION_SEC);
                for (Issue i : RouteValidator.check(r)) {
                    assertFalse(r.id() + "/" + a + ": " + i, i.isError() && i.rule == Issue.Rule.TIME_G401);
                }
            }
        }
        assertTrue("test premise: a 3 in back-up stays on the line in", BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN >= 3.0);
    }
}
