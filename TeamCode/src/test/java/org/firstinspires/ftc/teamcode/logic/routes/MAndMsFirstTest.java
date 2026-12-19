package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;

/**
 * Route 12, M&Ms FIRST (user, 2026-12-18): route 8's sibling for TEAM 18233 MERCY MECHS with the tips flipped. We shoot the FIRST tip from
 * the anchor start, collect our side-wall FLOWER and park at route 8's park end; MERCY MECHS (timers only, no failsafes) shoot the SECOND
 * tip into the rear cell and park at the corner end, as in route 8. Their timer cannot react, so the route tells them a fixed clock time
 * before which they must not fire: our tip complete plus 1.0 s.
 */
public class MAndMsFirstTest {
    private static final double EPS = 1e-9;

    private static AutoRoute route() {
        return RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS_FIRST);
    }

    /** Situation: the menu. Expected: route 12, a TEAM ROUTE named for MERCY MECHS' route, the one team route where we tip first. */
    @Test
    public void itIsRouteTwelveATeamRouteWhereWeTipFirst() {
        AutoRoute r = route();
        assertEquals(12, RouteCatalog.menuNumber(r.id()));
        assertTrue(PartnerTeamRoutes.isTeamRoute(r.id()));
        assertEquals(RouteSet.TEAM_ROUTES, RouteSet.of(r));
        assertEquals(FirstTip.SELF, r.firstTip());
        String name = RouteMenuNames.of(r);
        assertTrue(name, name.startsWith("M&Ms FIRST: "));
        assertTrue(name, name.length() <= RouteMenuNames.MAX_LENGTH);
        assertTrue(r.description(), r.description().startsWith("MADE FOR MERCY MECHS, ROUTE 8 WITH THE TIPS FLIPPED"));
    }

    /**
     * Situation: the plan, both alliances. Expected: no ERROR; our 4 pre-loads tip the HIVE from the anchor start, the side-wall FLOWER
     * is collected and kept (no second volley: the rear cell is MERCY MECHS' second tip), LEAVE and PARK: 28 points, well inside 30 s.
     */
    @Test
    public void weTipFirstCollectOurFlowerAndPark() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = route().forAlliance(al);
            List<Issue> issues = RouteValidator.check(r);
            for (Issue i : issues) {
                assertFalse(al + ": " + i, i.isError());
            }
            RouteAnalysis a = r.analyze();
            assertTrue(al + ": LEAVE and PARK", a.leave() && a.park());
            assertEquals(al + " points", 28, a.points());
            assertTrue(al + ": our tip completes at " + a.lastTipCompleteSec(), a.lastTipCompleteSec() < 12.0);
            assertTrue(al + ": " + a.totalSeconds(), a.totalSeconds() <= RouteAnalysis.timeBudgetSec());
            int volleys = 0;
            int collects = 0;
            for (Step s : r.steps()) {
                volleys += s instanceof Step.Shoot ? 1 : 0;
                collects += s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.FLOWER ? 1 : 0;
            }
            assertEquals(al + ": one volley, ours", 1, volleys);
            assertEquals(al + ": one FLOWER collect", 1, collects);
            assertEquals(al + ": the FLOWER's 4 kept for TELEOP", 4, a.step(r.size() - 1).pollenAfter);
            assertEquals(al + ": the wedge tips 2.0 in off the wall", ParkPoses.WALL_GAP_IN, a.endWallGapIn(), 0.05);
        }
    }

    /**
     * Situation: MERCY MECHS' robot in route 8's corner-end park, and their way in from the rear (the rear part of our half). Expected:
     * our outline never comes within 3 in of their parked robot, never reaches up to it along the wall, and never enters the rear cell's
     * spill zone (their second tip has no latest time from our side).
     */
    @Test
    public void ourRobotStaysOutOfMercyMechsWayAndTheRearSpillZone() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = route().forAlliance(al).analyze();
            assertTrue(al + ": gap to their park " + PartnerTeamRoutes.t18233Gap(a),
                    PartnerTeamRoutes.t18233Gap(a) >= PartnerTeamRoutes.T18233_CLEARANCE_IN - 1e-6);
            Rect rearSpill = a.field().spillZone(a.field().alliance(), a.field().initialUpSide().opposite());
            for (RouteAnalysis.StepInfo info : a.steps()) {
                for (double t = info.startSec; t <= info.endSec() + EPS; t += 0.05) {
                    for (Pose2 p : a.posesDuring(info, t, t)) {
                        assertFalse(al + ": in the rear spill zone at " + t + " s " + p, Footprint.of(p).overlaps(rearSpill));
                    }
                }
            }
        }
        RouteAnalysis red = route().analyze();
        assertTrue("below their park along the wall: " + PartnerTeamRoutes.mmfTopY(red),
                PartnerTeamRoutes.mmfTopY(red) + PartnerTeamRoutes.T18233_CLEARANCE_IN <= PartnerTeamRoutes.T18233_PARKED.minY + 1e-6);
        assertTrue("their park reaches PARK depth into the zone", FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - PartnerTeamRoutes.T18233_PARKED.minY
                >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN);
    }

    /**
     * Situation: MERCY MECHS' brief. Expected: the earliest time they may fire into the rear cell is our tip complete plus
     * T18233_SAFETY_MARGIN_SEC (1.0 s), a tenth up; the route description, its step list (the render) and the brief all quote it.
     */
    @Test
    public void theBriefTellsMercyMechsWhenTheyMayFire() {
        RouteAnalysis a = route().analyze();
        double tipDone = a.lastTipCompleteSec();
        double from = PartnerTeamRoutes.mmfRearVolleyFromSec(a);
        assertTrue(from + " vs " + tipDone, from >= tipDone + PartnerTeamRoutes.T18233_SAFETY_MARGIN_SEC - EPS);
        assertTrue(from + " vs " + tipDone, from < tipDone + PartnerTeamRoutes.T18233_SAFETY_MARGIN_SEC + 0.1 + EPS);
        String text = String.format(Locale.ROOT, "do NOT fire into the rear cell before %.1f s on the AUTO clock", from);
        assertTrue(route().description(), route().description().contains(text));
        assertTrue(route().description(), route().description().contains(String.format(Locale.ROOT, "the tip is COMPLETE at %.1f s", tipDone)));
        assertTrue(route().description().contains("NO latest time from our side"));
        for (Alliance al : Alliance.values()) {
            String note = RouteStepList.of(route(), al).partnerNote();
            assertTrue(al + ": " + note, note.contains(String.format(Locale.ROOT, "not into the rear cell before %.1f s", from)));
        }
    }

    /** Situation: the two parks. Expected: route 8's, ours at the HIVE end below MERCY MECHS' (4 in gap: 3 in clearance + 1 in). */
    @Test
    public void theParksAreRouteEightsParks() {
        RouteAnalysis a = route().analyze();
        Rect ours = Footprint.of(a.endPose()).bounds();
        assertEquals(PartnerTeamRoutes.T18233_PARK_GAP_IN, PartnerTeamRoutes.T18233_PARKED.minY - ours.maxY, 0.05);
        Rect route8 = Footprint.of(RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS).analyze().endPose()).bounds();
        assertEquals("the same end of the zone as route 8", route8.maxY, ours.maxY, 0.05);
    }
}
