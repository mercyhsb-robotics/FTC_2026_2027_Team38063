package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The GARDEN SWEEP siblings (user, 2026-12-18): route 10 (of route 2) and route 11 (of route 5) take the GARDEN from the side, driving
 * along the POLLEN row with the left bumper seated on the audience wall, instead of straight down onto it with the side bumper on the red
 * wall. They are for a side-by-side comparison on the field; the 4 POLLEN past one wedge is unproven.
 */
public class GardenSweepTest {
    private static final double EPS = 1e-9;

    /** The GARDEN INTAKE step of a route (RED or BLUE). */
    private static Step.Intake garden(AutoRoute r) {
        for (Step s : r.steps()) {
            if (s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.GARDEN) {
                return (Step.Intake) s;
            }
        }
        throw new AssertionError(r.id() + " has no GARDEN pick-up");
    }

    /**
     * Situation: the GARDEN pick-ups of routes 2, 5, 10 and 11, both alliances. Expected: routes 10 and 11 sweep (heading along the row,
     * the end-wall seat, strafing to the robot's left, the sweep's own standoff); routes 2 and 5 do not (the red-wall seat, the usual
     * standoff).
     */
    @Test
    public void routesTenAndElevenSeatOnTheAudienceWallAndRoutesTwoAndFiveOnTheRedWall() {
        String[] sweeps = {SelfTipRoutes.GARDEN_SIDE_BANK_PARK, PartnerTipRoutes.B6_GARDEN_SIDE_TIP_PARK};
        String[] straight = {SelfTipRoutes.GARDEN_BANK_PARK, PartnerTipRoutes.B6_GARDEN_TIP_PARK};
        for (Alliance al : Alliance.values()) {
            for (String id : sweeps) {
                Step.Intake g = garden(RouteCatalog.byId(id).forAlliance(al));
                assertTrue(id + " " + al, StraightPickup.isSweep(g));
                StraightPickup p = StraightPickup.of(g);
                assertNotNull(p);
                assertTrue(id + " " + al + ": seats", p.seats());
                assertTrue(id + " " + al + ": on the end wall", p.seatsOnEndWall());
                assertEquals(id + " " + al + ": the audience wall is on the robot's left", 1, p.seatStrafeSign());
                assertEquals(BioBuzzConstants.Auto.GARDEN_SIDE_LINEUP_STANDOFF_IN, p.standoffIn, EPS);
                // the seat moves y only, onto the wall: the left bumper on it (RED y 0, BLUE the far end wall)
                Pose2 off = new Pose2(g.robotPose().x, g.robotPose().y, g.robotPose().heading);
                Pose2 on = p.onSeatWall(off);
                assertEquals(off.x, on.x, EPS);
                double wallY = al == Alliance.RED ? BioBuzzConstants.Robot.LEFT_EXTENT_IN : FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN;
                assertEquals(id + " " + al, wallY, on.y, 1e-6);
                assertEquals("toward the wall is y", off.x, p.towardSeatWall(off, 1.0).x, EPS);
                assertEquals("toward the wall", al == Alliance.RED ? off.y - 1.0 : off.y + 1.0, p.towardSeatWall(off, 1.0).y, 1e-6);
            }
            for (String id : straight) {
                Step.Intake g = garden(RouteCatalog.byId(id).forAlliance(al));
                assertFalse(id + " " + al, StraightPickup.isSweep(g));
                StraightPickup p = StraightPickup.of(g);
                assertTrue(id + " " + al + ": seats", p.seats());
                assertFalse(id + " " + al + ": on the side wall", p.seatsOnEndWall());
                assertEquals(BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, p.standoffIn, EPS);
            }
        }
    }

    /**
     * Situation: routes 10 and 11, both alliances. Expected: no ERROR; the menu word "GARDEN SWEEP"; the same steps as their straight
     * siblings except the pick-up; 28 points; the description says they are for comparison and the sweep is unproven; the sweep speed
     * is the Kinetic-tunable 0.3.
     */
    @Test
    public void theSweepRoutesAreValidNamedAndSayTheyAreUnproven() {
        assertEquals(0.3, BioBuzzConstants.Auto.GARDEN_SIDE_SPEED_FRACTION, EPS);
        String[][] pairs = {{SelfTipRoutes.GARDEN_SIDE_BANK_PARK, SelfTipRoutes.GARDEN_BANK_PARK},
                {PartnerTipRoutes.B6_GARDEN_SIDE_TIP_PARK, PartnerTipRoutes.B6_GARDEN_TIP_PARK}};
        assertEquals(10, RouteCatalog.menuNumber(pairs[0][0]));
        assertEquals(11, RouteCatalog.menuNumber(pairs[1][0]));
        for (String[] pair : pairs) {
            AutoRoute sweep = RouteCatalog.byId(pair[0]);
            AutoRoute straight = RouteCatalog.byId(pair[1]);
            assertEquals(RouteSet.of(straight), RouteSet.of(sweep));
            assertEquals(RouteMenuNames.of(straight).replace("GARDEN", "GARDEN SWEEP"), RouteMenuNames.of(sweep));
            assertTrue(sweep.description(), sweep.description().contains("UNPROVEN"));
            assertTrue(sweep.description(), sweep.description().contains("side-by-side"));
            for (Alliance al : Alliance.values()) {
                List<Issue> issues = RouteValidator.check(sweep.forAlliance(al));
                for (Issue i : issues) {
                    assertFalse(pair[0] + " " + al + ": " + i, i.isError());
                }
                RouteAnalysis a = sweep.forAlliance(al).analyze();
                assertEquals(pair[0] + " " + al, straight.forAlliance(al).analyze().points(), a.points());
                assertTrue(pair[0] + " " + al + ": " + a.totalSeconds(), a.totalSeconds() <= RouteAnalysis.timeBudgetSec());
            }
        }
    }
}
