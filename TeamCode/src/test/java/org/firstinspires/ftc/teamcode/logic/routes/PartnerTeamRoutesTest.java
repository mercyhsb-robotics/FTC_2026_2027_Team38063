package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.junit.Test;

/**
 * The two PARTNER TEAMS routes: M^2 (for TEAM M) and WATER BEARS (for COASTSIDE CIRCUITS) do what the user asked, in that order, legally,
 * in time, and fit the partners' real match timelines (user's match videos, 2026-12-05).
 */
public class PartnerTeamRoutesTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double SEAM_3 = TileGrid.seamIn(3);
    private static final double EPS = 1e-6;

    private static AutoRoute m2() {
        return RouteCatalog.byId(PartnerTeamRoutes.M2);
    }

    private static AutoRoute waterBears() {
        return RouteCatalog.byId(PartnerTeamRoutes.WATER_BEARS);
    }

    private static List<AutoRoute> both() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        out.add(m2());
        out.add(waterBears());
        return out;
    }

    private static String kinds(AutoRoute r) {
        StringBuilder b = new StringBuilder();
        for (Step s : r.steps()) {
            b.append(s.kind()).append(' ');
        }
        return b.toString().trim();
    }

    /** The FLOWER release steps of a route, in order. */
    private static List<RouteAnalysis.StepInfo> releases(RouteAnalysis a) {
        List<RouteAnalysis.StepInfo> out = new ArrayList<RouteAnalysis.StepInfo>();
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.press != null) {
                out.add(info);
            }
        }
        return out;
    }

    private static RouteAnalysis.StepInfo waitStep(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip) {
                return info;
            }
        }
        throw new AssertionError("no WAIT_FOR_TIP");
    }

    private static List<Issue> issuesOf(AutoRoute r, Issue.Rule rule) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : RouteValidator.check(r)) {
            if (i.rule == rule) {
                out.add(i);
            }
        }
        return out;
    }

    /** Situation: the menu. Expected: both routes are the last two (35 and 36), each named for its route, M^2 first. */
    @Test
    public void bothRoutesAreTheLastTwoOfTheMenuAndNamedForTheirTeam() {
        int n = RouteCatalog.all().size();
        assertEquals(n - 1, RouteCatalog.menuNumber(PartnerTeamRoutes.M2));
        assertEquals(n, RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS));
        assertTrue(RouteMenuNames.of(m2()).startsWith("M^2:"));
        assertTrue(RouteMenuNames.of(waterBears()).startsWith("WATER BEARS:"));
        assertTrue(m2().title().startsWith("M^2:"));
        assertTrue(waterBears().title().startsWith("WATER BEARS:"));
        for (AutoRoute r : both()) {
            assertEquals(r.id() + ": the partner tips first", FirstTip.PARTNER, r.firstTip());
            assertTrue(r.id(), RouteMenuNames.of(r).length() <= RouteMenuNames.MAX_LENGTH);
        }
        // the partners are Team M and Coastside Circuits (the route names stay M^2 and WATER BEARS)
        assertTrue(m2().description().startsWith("MADE FOR TEAM M,"));
        assertTrue(waterBears().description().startsWith("MADE FOR COASTSIDE CIRCUITS,"));
    }

    /**
     * Situation: the M^2 start (the user's "inside of the FLOWER on the audience wall" = our END-wall FLOWER: rear wall for RED).
     * Expected: front flat ON the rear wall facing it, right edge ON the C6/D6 seam (the center line), right of (inside) the rear FLOWER,
     * a legal start, and the words say which wall it is for each alliance.
     */
    @Test
    public void m2StartsFrontOnTheEndWallInsideItsFlowerWithTheRightEdgeOnTheCenterSeam() {
        AutoRoute r = m2();
        Pose2 s = r.startPose();
        Rect b = Footprint.of(s).bounds();
        assertEquals(90.0, s.headingDegrees(), EPS);
        assertEquals("front on the rear wall", SIZE, b.maxY, EPS);
        assertEquals("right edge on the C6/D6 seam", SEAM_3, b.maxX, EPS);
        assertEquals("C6", r.startTile());
        Rect bracket = new AllianceField(new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), Alliance.RED).flowerBracket(1);
        assertTrue("inside (right of) the rear FLOWER", b.minX > bracket.maxX);
        assertEquals(PartnerTeamRoutes.m2StartRoom(), b.minX - bracket.maxX, EPS);
        for (Alliance a : Alliance.values()) {
            assertTrue(a + ": " + StartRules.check(r.forAlliance(a).analyze().field(), r.forAlliance(a).startPose()),
                    StartRules.isLegal(r.forAlliance(a).analyze().field(), r.forAlliance(a).startPose()));
        }
        assertTrue(r.description(), r.description().contains("rear wall for RED, audience wall for BLUE"));
    }

    /** Situation: the WATER BEARS start. Expected: front flat ON the red wall facing it, right edge ON the A3/A4 seam, above the red-wall FLOWER plate. */
    @Test
    public void waterBearsStartsFrontOnTheSideWallJustInsideItsFlower() {
        AutoRoute r = waterBears();
        Pose2 s = r.startPose();
        Rect b = Footprint.of(s).bounds();
        assertEquals(180.0, Math.abs(s.headingDegrees()), EPS);
        assertEquals("front on the red wall", 0.0, b.minX, EPS);
        assertEquals("right edge on the A3/A4 seam", SEAM_3, b.maxY, EPS);
        assertEquals("A3", r.startTile());
        Rect plate = new AllianceField(new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), Alliance.RED).flowerBracket(0);
        assertTrue("above (inside) the red-wall FLOWER and its bracket", b.minY > plate.maxY);
        for (Alliance a : Alliance.values()) {
            assertTrue(a + "", StartRules.isLegal(r.forAlliance(a).analyze().field(), r.forAlliance(a).startPose()));
        }
    }

    /**
     * Situation: the steps. Expected: M^2: move to the top of the HIVE lane, wait, shoot 3, under the HIVE, FLOWER, park. WATER BEARS:
     * FLOWER, up the side, hold until a clock time, to the rear FLOWER, wait, shoot ALL 4 (decision 27), FLOWER, park.
     */
    @Test
    public void theStepsComeInTheOrderTheUserGave() {
        // M^2: a WAIT until a clock time after the volley (it only matters after a give-up)
        assertEquals("START DRIVE WAIT_FOR_TIP SHOOT WAIT DRIVE DRIVE INTAKE DRIVE PARK", kinds(m2()));
        assertEquals("START DRIVE INTAKE DRIVE WAIT DRIVE WAIT_FOR_TIP SHOOT INTAKE DRIVE PARK", kinds(waterBears()));
        RouteAnalysis a = m2().analyze();
        assertTrue(a.step(3).shootPose.distanceTo(PartnerTeamRoutes.M2_SHOT) < EPS);
        assertEquals(PartnerTeamRoutes.M2_VOLLEY, ((Step.Shoot) m2().step(3)).count());
        assertEquals("3 of the 4 pre-loads: 4 would tip the rear cell over our robot with Team M's 4", 3, PartnerTeamRoutes.M2_VOLLEY);
        assertEquals("ALL 4 pre-loads (decision 27)", 4, ((Step.Shoot) waterBears().step(7)).count());
        assertEquals(4, PartnerTeamRoutes.WATER_BEARS_VOLLEY);
        // WATER BEARS shoots where its LEFT wheel lines up with the rear FLOWER, so the release needs no turn
        RouteAnalysis w = waterBears().analyze();
        assertTrue(w.step(7).shootPose.distanceTo(PartnerTeamRoutes.REAR_PRESS.lineUp) < EPS);
        assertEquals(w.step(7).shootPose.heading, PartnerTeamRoutes.REAR_PRESS.lineUp.heading, EPS);
        // the hold is a wait until a route clock time, so an early robot still waits
        Step.Wait hold = (Step.Wait) waterBears().step(4);
        assertTrue(hold.isUntil());
        assertEquals(PartnerTeamRoutes.COASTSIDE_PARKED_SEC, hold.untilSec(), EPS);
        assertEquals(PartnerTeamRoutes.COASTSIDE_PARKED_SEC, w.step(4).endSec(), EPS);
    }

    /**
     * Situation: every FLOWER release, both alliances.
     * Expected: the LEFT wheel; at the red-wall FLOWER the robot stands above it and the slide goes toward the GARDEN; at the rear FLOWER
     * the robot stands inside it and the slide goes toward the LOADING ZONE; the robot takes no POLLEN.
     */
    @Test
    public void everyFlowerIsReleasedWithTheLeftWheelTowardWhatTheUserAsked() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis m = m2().forAlliance(al).analyze();
            RouteAnalysis w = waterBears().forAlliance(al).analyze();
            assertEquals(1, releases(m).size());
            assertEquals(2, releases(w).size());
            assertTowardGarden(al + " M^2", m, releases(m).get(0));
            assertTowardGarden(al + " WATER BEARS", w, releases(w).get(0));
            assertTowardZone(al + " WATER BEARS", w, releases(w).get(1));
            for (RouteAnalysis a : new RouteAnalysis[] {m, w}) {
                for (RouteAnalysis.StepInfo info : releases(a)) {
                    assertEquals(al + ": the robot takes no FLOWER POLLEN", info.pollenBefore, info.pollenAfter);
                    assertEquals(IntakeWheel.LEFT, info.press.wheel);
                    assertTrue(info.press.reaches());
                    assertEquals(GameRules.FLOWER_POLLEN, info.press.pollenDelivered());
                }
            }
        }
        // RED words: the red-wall FLOWER from above (slide toward -y), the rear FLOWER from its right (slide toward -x)
        FlowerPress red = PartnerTeamRoutes.RED_PRESS;
        assertTrue(red.start.y > FieldGeometry.FLOWER_CENTERS_IN[0][1] && red.pushed.y < red.start.y);
        FlowerPress rear = PartnerTeamRoutes.REAR_PRESS;
        assertTrue(rear.start.x > FieldGeometry.FLOWER_CENTERS_IN[1][0] && rear.pushed.x < rear.start.x);
    }

    private static void assertTowardGarden(String what, RouteAnalysis a, RouteAnalysis.StepInfo info) {
        Rect g = a.field().ownGarden();
        Point2 garden = new Point2((g.minX + g.maxX) / 2.0, (g.minY + g.maxY) / 2.0);
        double wallGap = Math.min(info.press.start.x, SIZE - info.press.start.x);
        assertTrue(what + ": the FLOWER on the side wall (our alliance wall)", wallGap < 24.0);
        assertTrue(what + ": the slide goes toward the GARDEN", distance(info.press.pushed, garden) < distance(info.press.start, garden));
    }

    private static void assertTowardZone(String what, RouteAnalysis a, RouteAnalysis.StepInfo info) {
        Rect z = a.field().ownLoadingZone();
        Point2 zone = new Point2((z.minX + z.maxX) / 2.0, (z.minY + z.maxY) / 2.0);
        assertTrue(what + ": the slide goes toward the LOADING ZONE", distance(info.press.pushed, zone) < distance(info.press.start, zone));
    }

    private static double distance(Pose2 p, Point2 q) {
        return Math.hypot(p.x - q.x, p.y - q.y);
    }

    /**
     * Situation: the drive "through the middle of the HIVE", both alliances. Expected: M^2 has exactly one DRIVE that goes under the HIVE
     * frame (allowUnderHive), center on our half all the way; WATER BEARS (PATH B, outside the HIVE) is never under the HIVE frame.
     */
    @Test
    public void m2DrivesOnceThroughTheMiddleOfTheHiveAndWaterBearsNever() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = m2().forAlliance(al).analyze();
            int under = 0;
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (!(info.step instanceof Step.Drive) || !((Step.Drive) info.step).allowsUnderHive()) {
                    continue;
                }
                boolean beneath = false;
                for (Pose2 p : info.path.sample(1.0)) {
                    beneath |= Footprint.of(p).overlaps(a.field().hiveFrame());
                    assertTrue(al + ": center on our half at " + p, a.field().isOwnSide(p.x));
                }
                assertTrue(al + ": the DRIVE really goes under the HIVE", beneath);
                under++;
            }
            assertEquals(al + "", 1, under);
            RouteAnalysis w = waterBears().forAlliance(al).analyze();
            assertTrue(al + ": WATER BEARS never under the HIVE", Double.isNaN(PartnerTeamRoutes.underHiveWindow(w)[0]));
            for (Step s : waterBears().forAlliance(al).steps()) {
                assertFalse(al + ": no allowUnderHive", s instanceof Step.Drive && ((Step.Drive) s).allowsUnderHive());
            }
        }
    }

    /**
     * Situation: the M^2 park (the user: "leave as much room as possible open in the LOADING ZONE for the partner team").
     * Expected: at the zone's HIVE end (RED: audience end), overlapping it only a little (3 to 4 in, PARK needs 3), LEAVE kept, most of the zone free.
     */
    @Test
    public void m2ParksWithASmallOverlapAtTheHiveEndOfTheZone() {
        RouteAnalysis a = m2().analyze();
        assertTrue(a.park());
        assertTrue(a.leave());
        double overlap = PartnerTeamRoutes.parkOverlap(PartnerTeamRoutes.M2_PARK);
        assertTrue("overlap " + overlap, overlap >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN && overlap <= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 1.0);
        Rect b = Footprint.of(a.endPose()).bounds();
        assertTrue("hangs out of the audience end", b.minY < FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN);
        assertTrue("most of the zone stays free: " + PartnerTeamRoutes.zoneFreeAbove(PartnerTeamRoutes.M2_PARK), PartnerTeamRoutes.zoneFreeAbove(PartnerTeamRoutes.M2_PARK) > 18.0);
        assertEquals("only a slide along the wall after the FLOWER: still facing it", 180.0, Math.abs(a.endPose().headingDegrees()), EPS);
    }

    /**
     * Situation: the WATER BEARS park ("PARK in corner"), with Coastside parked across from the lane exit (assumed 18 x 18 in against the
     * red wall, centered at y 104). Expected: at the zone's corner end, PARK (3 in or more), LEAVE kept, clear of the parked Coastside with
     * the biggest gap PARK allows (within 0.2 in), below the POLLEN released along the rear wall.
     */
    @Test
    public void waterBearsParksAtTheCornerEndClearOfTheParkedCoastside() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = waterBears().forAlliance(al).analyze();
            assertTrue(al + "", a.park());
            assertTrue(al + "", a.leave());
            assertFalse(al + ": not on the parked Coastside", Footprint.of(a.endPose()).overlaps(PartnerTeamRoutes.inFrame(a, PartnerTeamRoutes.COASTSIDE_PARKED)));
        }
        double overlap = PartnerTeamRoutes.parkOverlap(PartnerTeamRoutes.WATER_BEARS_PARK);
        assertTrue("overlap " + overlap, overlap >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN);
        Rect b = Footprint.of(PartnerTeamRoutes.WATER_BEARS_PARK).bounds();
        assertTrue("reaches past the zone's rear end, toward the corner", b.maxY > FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        double gap = PartnerTeamRoutes.parkGapToCoastside();
        double biggest = PartnerTeamRoutes.COASTSIDE_PARKED.maxY < FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - AutoPlanning.Checker.PARK_MIN_OVERLAP_IN
                ? FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - AutoPlanning.Checker.PARK_MIN_OVERLAP_IN - PartnerTeamRoutes.COASTSIDE_PARKED.maxY : 0.0;
        assertTrue("gap " + gap, gap > 0.0 && gap >= biggest - 0.2);
        assertTrue("close to the red wall", b.minX < 4.0);
        assertTrue(b.maxY < FieldGeometry.FLOWER_CENTERS_IN[1][1] - 5.0);
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "%.1f in above the parked Coastside", gap)));
    }

    /**
     * Situation: both routes, both alliances. Expected: no ERROR, inside the 28 s budget, LEAVE and PARK. WATER BEARS (outside the HIVE)
     * has no finding at all. M^2 has exactly two WARNs: the drive under the HIVE after our volley (Team M can still tip it), and the
     * small slack (its give-up keeps the robot out from under the HIVE before Team M's 4th rear shot, so Team M must tip on time).
     */
    @Test
    public void bothRoutesAreLegalAndFitTheBudget() {
        double budget = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
        for (AutoRoute red : both()) {
            for (Alliance al : Alliance.values()) {
                AutoRoute r = red.forAlliance(al);
                RouteAnalysis a = r.analyze();
                assertTrue(r.id() + " " + al + ": " + a.totalSeconds(), a.totalSeconds() <= budget);
                assertEquals(8, a.points());
                List<Issue> issues = RouteValidator.check(r);
                for (Issue i : issues) {
                    assertFalse(r.id() + " " + al + ": " + i, i.isError());
                }
                if (red.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
                    assertTrue(r.id() + " " + al + ": " + issues, issues.isEmpty());
                } else {
                    assertEquals(r.id() + " " + al + ": " + issues, 2, issues.size());
                    assertEquals(1, issuesOf(r, Issue.Rule.UNDER_HIVE).size());
                    assertEquals(1, issuesOf(r, Issue.Rule.TIP_ASSUMPTION).size());
                }
            }
        }
    }

    /**
     * Situation: the wait for the partner's tip. Expected: WATER BEARS gives up at the latest the time budget allows (rounded down to a
     * tenth) with at least the minimum slack; M^2 gives up at the latest tip confirm that still has it out from under the HIVE and its
     * spill zone by 15.5 s; the texts quote the real numbers.
     */
    @Test
    public void theGiveUpTimesAreTheLatestThatStillWorkAndTheTextsQuoteThem() {
        RouteAnalysis w = waterBears().analyze();
        double wGiveUp = ((Step.WaitForTip) waitStep(w).step).giveUpSec();
        double latest = w.latestGiveUpSec(waitStep(w));
        assertTrue(wGiveUp + " vs " + latest, wGiveUp <= latest + 1e-9 && wGiveUp > latest - 0.1 - 1e-9);
        assertTrue("slack " + w.partnerTipSlackSec(), w.partnerTipSlackSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);

        RouteAnalysis m = m2().analyze();
        double mGiveUp = ((Step.WaitForTip) waitStep(m).step).giveUpSec();
        assertEquals(PartnerTeamRoutes.m2GiveUp(m), mGiveUp, EPS);
        assertTrue("inside the time budget too", mGiveUp <= m.latestGiveUpSec(waitStep(m)) + 1e-9);
        // a tip confirmed right at the give-up time still has the robot out by 15.5 s; 0.1 s later would not
        RouteAnalysis atGiveUp = RouteAnalysis.ofWithPartnerTipAt(m2(), mGiveUp - m.tipSettleSec());
        assertEquals(PartnerTeamRoutes.M2_VOLLEY, atGiveUp.pollenShot());
        assertTrue(PartnerTeamRoutes.m2OutBy(atGiveUp) + "", PartnerTeamRoutes.m2OutBy(atGiveUp) <= PartnerTeamRoutes.M2_SAFE_BY_SEC + 1e-9);
        double late = PartnerTeamRoutes.m2OutBy(m) + (mGiveUp + 0.1 - waitStep(m).endSec());
        assertTrue(late + "", late > PartnerTeamRoutes.M2_SAFE_BY_SEC);

        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            double giveUp = ((Step.WaitForTip) waitStep(a).step).giveUpSec();
            String d = r.description();
            assertTrue(d, d.contains(String.format(Locale.ROOT, "the robot gives up waiting at %.1f s", giveUp)));
            assertTrue(d, d.contains(String.format(Locale.ROOT, "The route ends at %.1f s", a.totalSeconds())));
            double quoted = PartnerTeamRoutes.quotedLatestTip(a);
            assertTrue(r.id() + ": " + quoted, quoted <= a.latestPartnerTipSec() - PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC + EPS);
        }
        assertTrue(m2().description().contains(String.format(Locale.ROOT, "It needs Team M to tip by %.1f s; the latest tip that still works is %.1f s "
                + "(tell Team M %.1f s at the latest", m.partnerTipSec(), m.latestPartnerTipSec(), PartnerTeamRoutes.quotedLatestTip(m))));
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "needs the partner to be done tipping by %.1f s and PARKED by %.1f s",
                w.partnerTipSec(), PartnerTeamRoutes.COASTSIDE_PARKED_SEC)));
        // the latest tip only says how long our camera may take; Coastside must still be parked by 11.0 s
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "The latest tip that still gets our volley is %.1f s (tell them %.1f s), "
                + "but only if Coastside is still parked by %.1f s", w.latestPartnerTipSec(), PartnerTeamRoutes.quotedLatestTip(w),
                PartnerTeamRoutes.COASTSIDE_PARKED_SEC)));
        // both partners tip by 2:22 on the match clock (8 s)
        assertEquals(8.0, PartnerTeamRoutes.M2_TIP_SEC, EPS);
        assertEquals(8.0, PartnerTeamRoutes.WATER_BEARS_TIP_SEC, EPS);
        assertEquals(PartnerTeamRoutes.M2_TIP_SEC, m2().partnerTipSec(), EPS);
        assertEquals(PartnerTeamRoutes.WATER_BEARS_TIP_SEC, waterBears().partnerTipSec(), EPS);
        assertTrue(m2().title().contains(PartnerTipRoutes.seconds(PartnerTeamRoutes.M2_TIP_SEC)));
        assertTrue(waterBears().title().contains(PartnerTipRoutes.seconds(PartnerTeamRoutes.WATER_BEARS_TIP_SEC)));
        // with the tip at 8 s WATER BEARS only waits for the camera's 0.5 s steady count
        assertEquals(w.tipSettleSec(), waitStep(w).durationSec, EPS);
    }

    /**
     * Situation: M^2 with TEAM M (tip 8.0 s; Team M in front of the rear FLOWER by 14 s, its earliest 4th rear shot at 16.0 s).
     * Expected, both alliances: the robot shoots from the top of the HIVE lane, right of x 57, clear of Team M's spot from 2 s on, ready
     * long before 14 s; it is out from under the HIVE and out of the rear cell's spill zone by 15.5 s; it reaches the side corridor only
     * after Team M has passed it (14 s). With all 4 shots it would not be out by 15.5 s: that is why it shoots 3.
     */
    @Test
    public void m2KeepsClearOfTeamM() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = m2().forAlliance(al).analyze();
            assertFalse(al + ": clear of Team M's spot", PartnerTeamRoutes.inBetween(a, PartnerTeamRoutes.TEAM_M_SPOT, 2.0, Double.POSITIVE_INFINITY));
            assertTrue(al + ": shooting spot reached before 14 s", PartnerTeamRoutes.waitStart(a) < PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
            double outBy = PartnerTeamRoutes.m2OutBy(a);
            assertTrue(al + ": out by " + outBy, outBy <= 15.5 + 1e-9);
            assertTrue(al + ": out by " + outBy, outBy <= PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC - PartnerTeamRoutes.M2_SAFETY_MARGIN_SEC + 1e-9);
            double corridor = PartnerTeamRoutes.firstTimeIn(a, PartnerTeamRoutes.TEAM_M_CORRIDOR);
            assertTrue(al + ": side corridor at " + corridor, corridor >= PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
        }
        Rect shot = Footprint.of(PartnerTeamRoutes.M2_SHOT).bounds();
        assertTrue("center on our half", PartnerTeamRoutes.M2_SHOT.x < FieldGeometry.CENTER_IN);
        assertTrue("at the top of the lane", PartnerTeamRoutes.M2_SHOT.x >= 65.0 && PartnerTeamRoutes.M2_SHOT.y >= 124.0 && PartnerTeamRoutes.M2_SHOT.y <= 128.0);
        assertTrue("whole robot right of about x 57: " + shot.minX, shot.minX > 56.5);
        assertFalse(Footprint.of(PartnerTeamRoutes.M2_SHOT).overlaps(PartnerTeamRoutes.TEAM_M_SPOT));
        // the planner's shooting band (31.5 to 41.5 in) and the back pointed at the cell
        RouteAnalysis a = m2().analyze();
        double standoff = RouteShotGeometry.standoff(PartnerTeamRoutes.M2_SHOT, a.field().cell(a.step(3).targetSide));
        assertTrue("standoff " + standoff, standoff >= 31.5 && standoff <= 41.5);
        assertTrue(Math.toDegrees(RouteShotGeometry.aimError(PartnerTeamRoutes.M2_SHOT, a.field().cell(a.step(3).targetSide))) < 2.0);
        // our 3 + Team M's 4 = 7: no tip; with all 4 the robot would still be under the HIVE too close to Team M's 4th shot
        assertTrue(PartnerTeamRoutes.M2_VOLLEY + 4 < GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD);
        RouteAnalysis four = PartnerTeamRoutes.m2WithVolley(4).analyze();
        assertTrue("4 shots: out by " + PartnerTeamRoutes.m2OutBy(four), PartnerTeamRoutes.m2OutBy(four) > PartnerTeamRoutes.M2_SAFE_BY_SEC);
    }

    /**
     * Situation: WATER BEARS with COASTSIDE CIRCUITS (tip 8 s; Coastside crosses from the top of the HIVE lane into the zone about 9 to
     * 11 s, then stays parked against the red wall across from the lane exit). Expected, both alliances: the robot is never in that
     * crossing band from 9.0 to 11.0 s, never in the spill zone of the cell Coastside tipped until it is clear (G409), and passes the parked
     * Coastside with at least 3 in to spare.
     */
    @Test
    public void waterBearsObeysTheCoastsideRules() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = waterBears().forAlliance(al).analyze();
            assertFalse(al + ": in Coastside's crossing", PartnerTeamRoutes.inBetween(a, PartnerTeamRoutes.COASTSIDE_CROSSING,
                    PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC, PartnerTeamRoutes.COASTSIDE_PARKED_SEC));
            assertFalse(al + "", PartnerTeamRoutes.inPartnerSpill(a));
            double passing = PartnerTeamRoutes.gapBetween(a, PartnerTeamRoutes.COASTSIDE_PARKED, PartnerTeamRoutes.COASTSIDE_PARKED_SEC,
                    PartnerTeamRoutes.waitStart(a));
            assertTrue(al + ": passing gap " + passing, passing >= 3.0);
            assertTrue(al + "", PartnerTeamRoutes.hiveFrameGap(a) > AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN - 1e-6);
        }
        RouteAnalysis m = m2().analyze();
        assertFalse(PartnerTeamRoutes.inPartnerSpill(m));
    }

    /**
     * Situation: the user asked whether the new path (outside the HIVE, PATH B) is more time efficient than today's (under the HIVE,
     * PATH A). Expected: PATH A, timed with the same release, shot and park, breaks G409 with an 8 s tip (it crosses the spill of the
     * cell Coastside tips); held at the FLOWER the shortest legal time, it runs past the 28 s budget. PATH B fits with no finding, so it is
     * route 36, and the text quotes both.
     */
    @Test
    public void theOutsidePathIsKeptBecauseTheHivePathIsIllegalOrTooLong() {
        AutoRoute pathA = PartnerTeamRoutes.waterBearsUnderHive(0.0);
        assertFalse(issuesOf(pathA, Issue.Rule.SPILL_G409).isEmpty());
        double hold = PartnerTeamRoutes.PATH_A_LEGAL_HOLD_SEC;
        assertTrue(issuesOf(PartnerTeamRoutes.waterBearsUnderHive(hold), Issue.Rule.SPILL_G409).isEmpty());
        assertFalse("the shortest legal hold", issuesOf(PartnerTeamRoutes.waterBearsUnderHive(hold - 0.1), Issue.Rule.SPILL_G409).isEmpty());
        RouteAnalysis legalA = PartnerTeamRoutes.waterBearsUnderHive(hold).analyze();
        assertTrue(legalA.totalSeconds() + "", legalA.totalSeconds() > RouteAnalysis.timeBudgetSec());
        RouteAnalysis b = waterBears().analyze();
        assertTrue(b.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        assertEquals(4, b.pollenShot());
        String d = waterBears().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "under the HIVE, would end at %.1f s", pathA.analyze().totalSeconds())));
        assertTrue(d, d.contains(String.format(Locale.ROOT, "it ends at %.1f s, %.1f s over the", legalA.totalSeconds(),
                legalA.totalSeconds() - RouteAnalysis.timeBudgetSec())));
    }

    /**
     * Situation: what the drive team tells TEAM M. Expected: their first rear volley of 4 is fine, but no 8th POLLEN before our robot is
     * out from under the HIVE (on plan); a late first tip is held off until the give-up path is out of the HIVE and the spill zone too.
     */
    @Test
    public void m2TellsTeamMWhenNotToFeedOrTipOurHive() {
        RouteAnalysis a = m2().analyze();
        RouteAnalysis g = a.giveUpPlan();
        String d = m2().description();
        double lateEnd = PartnerTeamRoutes.unsafeTipWindow(g, a.field().initialUpSide())[1];
        assertTrue(d, d.contains(String.format(Locale.ROOT, "put no 8th POLLEN into that cell before about %.1f s",
                Math.ceil(PartnerTeamRoutes.m2OutBy(a) * 10.0 - 1e-9) / 10.0)));
        assertTrue(d, d.contains(String.format(Locale.ROOT, "If you have not tipped by %.1f s, do not tip until about %.1f s",
                PartnerTeamRoutes.quotedLatestTip(a), Math.ceil(lateEnd * 10.0 - 1e-9) / 10.0)));
        assertTrue(d, d.contains("Your first rear volley of 4 is fine (with our 3 it makes 7)"));
    }

    /**
     * Situation: the robot reaches its WAIT_FOR_TIP after the partner's tip (the camera starts a new 0.5 s steady count when the wait
     * starts). Expected: the plan charges that count, and the give-up time leaves the arrival plus the count plus 0.2 s for the camera's
     * frame timing.
     */
    @Test
    public void theGiveUpTimeLeavesTheCameraTimeToSeeTheTipAfterTheRobotArrives() {
        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo wait = waitStep(a);
            double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
            double confirmed = Math.max(wait.startSec, a.partnerTipSec()) + a.tipSettleSec();
            assertEquals(r.id() + ": the wait ends when the camera has seen the cell steady", confirmed, wait.endSec(), 1e-6);
            assertTrue(r.id() + ": give-up " + giveUp + " vs arrival " + wait.startSec, giveUp >= wait.startSec + a.tipSettleSec() + 0.2);
            assertTrue(r.id() + ": give-up " + giveUp + " vs the tip " + a.partnerTipSec(), giveUp >= confirmed + 0.2);
        }
    }

    /**
     * Situation: the M^2 drive down the lane starts 14 deg off its heading (the volley was aimed at the cell). Expected: the robot turns on
     * the spot first (square to the lane), and the plan counts that turn plus the whole drive; no other leg of either route turns on the spot.
     */
    @Test
    public void onlyTheM2LaneDriveTurnsOnTheSpotAndThePlanCountsIt() {
        TimingModel t = new TimingModel();
        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            int turnsOnTheSpot = 0;
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (info.path == null || !(info.step instanceof Step.Drive)) {
                    continue;
                }
                double turn = t.preTurnSeconds(info.path);
                if (turn > 0.0) {
                    turnsOnTheSpot++;
                    assertTrue(r.id() + " step " + info.index, ((Step.Drive) info.step).allowsUnderHive());
                    double least = turn + t.translationSeconds(info.path.length(), 1.0);
                    assertTrue("step " + info.index, info.durationSec >= least - EPS);
                }
            }
            assertEquals(r.id(), r.id().equals(PartnerTeamRoutes.M2) ? 1 : 0, turnsOnTheSpot);
        }
    }

    /**
     * Situation: the tip never comes (give-up plan). Expected: the volley is left out, every FLOWER is still released, and the robot still
     * parks with its LEAVE inside the budget; M^2 still goes down the lane at once.
     */
    @Test
    public void withoutATipTheRobotSkipsTheVolleyButStillReleasesAndParks() {
        for (AutoRoute r : both()) {
            RouteAnalysis g = r.analyze().giveUpPlan();
            assertNotNull(r.id(), g);
            assertEquals(r.id(), 0, g.pollenShot());
            assertTrue(r.id(), g.park());
            assertTrue(r.id(), g.leave());
            assertEquals(r.id(), releases(r.analyze()).size(), releases(g).size());
            assertTrue(r.id(), g.totalSeconds() <= GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC);
        }
        RouteAnalysis m = m2().analyze();
        RouteAnalysis g = m.giveUpPlan();
        double holdUntil = ((Step.Wait) m2().step(4)).untilSec();
        assertEquals("down the lane after the hold", holdUntil, PartnerTeamRoutes.laneDriveWindow(g)[0], 1e-6);
    }

    /**
     * Situation (review): M^2 gives up at 9.4 s. A flip that finished just before that still spills until give-up + settle + 3 s, and
     * Team M drives up our side corridor until about 14 s. Expected: after a give-up the robot holds at the top of the lane, so it
     * enters the spill zone of the cell Team M tips only once it is clear, and the side corridor only after Team M; on plan the hold
     * changes nothing (the volley ends later).
     */
    @Test
    public void m2HoldsAfterAGiveUpUntilTheSpillIsClearAndTeamMHasPassed() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = m2().forAlliance(al);
            RouteAnalysis a = r.analyze();
            RouteAnalysis g = a.giveUpPlan();
            double giveUp = ((Step.WaitForTip) waitStep(a).step).giveUpSec();
            Step.Wait hold = (Step.Wait) r.step(4);
            assertTrue(hold.isUntil());
            assertEquals(PartnerTeamRoutes.m2HoldUntil(m2().analyze()), hold.untilSec(), 1e-9);
            assertEquals(al + ": on plan the hold takes no time", 0.0, a.step(4).durationSec, 1e-9);
            Rect tipSpill = g.field().spillZone(g.field().alliance(), g.field().initialUpSide());
            double spillIn = PartnerTeamRoutes.timesIn(g, tipSpill)[0];
            assertTrue(al + ": in the spill zone at " + spillIn, spillIn >= giveUp + g.tipSettleSec() + GameRules.TIP_SPILL_CLEAR_SEC - 1e-6);
            double corridor = PartnerTeamRoutes.firstTimeIn(g, PartnerTeamRoutes.TEAM_M_CORRIDOR);
            assertTrue(al + ": side corridor at " + corridor, corridor >= PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
            assertTrue(al + ": still parks in time", g.park() && g.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        }
        String d = m2().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "holds at the top of the lane until %.1f s", ((Step.Wait) m2().step(4)).untilSec())));
    }

    /**
     * Situation (review): a slow flywheel stretched the M^2 volley to 16.2 s, under the HIVE when Team M's shot can tip the rear cell.
     * Expected: the volley has its own end-by time: a volley that ends then still has the robot out from under the HIVE and the rear
     * cell's spill zone by 15.5 s; the plan's volley ends before it.
     */
    @Test
    public void theM2VolleyEndsInTimeToBeOutFromUnderTheHive() {
        RouteAnalysis a = m2().analyze();
        Step.Shoot shoot = (Step.Shoot) m2().step(3);
        assertTrue(shoot.hasEndBy());
        assertEquals(PartnerTeamRoutes.m2VolleyEndBy(a), shoot.endBySec(), 1e-9);
        RouteAnalysis.StepInfo info = a.step(3);
        assertTrue("the plan's volley ends first", info.endSec() < shoot.endBySec());
        double outIfCut = PartnerTeamRoutes.m2OutBy(a) + (shoot.endBySec() - info.endSec());
        assertTrue("out by " + outIfCut, outIfCut <= PartnerTeamRoutes.M2_SAFE_BY_SEC + 1e-9);
        assertTrue("0.1 s later would not be", outIfCut + 0.1 > PartnerTeamRoutes.M2_SAFE_BY_SEC);
        assertEquals("kept for BLUE", shoot.endBySec(), ((Step.Shoot) m2().forAlliance(Alliance.BLUE).step(3)).endBySec(), 1e-9);
        assertTrue(m2().description().contains(String.format(Locale.ROOT, "it stops at %.1f s at the latest", shoot.endBySec())));
    }

    /**
     * Situation (review): the WATER BEARS hold had its front 0.4 in below Coastside's crossing, but Coastside may turn as soon as it is
     * clear of the HIVE frame (y 90.1). Expected: the crossing starts at the HIVE frame's top edge; the hold's front is 3 in below it,
     * its right side clear of the spill zone of the cell Coastside tips.
     */
    @Test
    public void theWaterBearsHoldIsWellBelowWhereCoastsideCanCross() {
        Rect frame = waterBears().analyze().field().hiveFrame();
        assertEquals(frame.maxY, PartnerTeamRoutes.COASTSIDE_CROSSING.minY, 1e-9);
        Rect hold = Footprint.of(PartnerTeamRoutes.WB_HOLD).bounds();
        assertTrue("front " + hold.maxY, hold.maxY <= frame.maxY - 3.0 + 1e-6);
        RouteAnalysis a = waterBears().analyze();
        Rect tipSpill = a.field().spillZone(a.field().alliance(), a.field().initialUpSide());
        assertTrue("right side " + hold.maxX, hold.maxX < tipSpill.minX);
        assertTrue(waterBears().description().contains("holds with its front 3 in below the HIVE frame's top edge"));
    }

    /**
     * Situation (review): WATER BEARS gave up 0.24 s after a robot on plan reaches the rear FLOWER plus the camera's 0.5 s, so a
     * quarter-second stall cost all 4 shots. Expected: its give-up counts to the end of AUTO (a late volley cuts the second release),
     * leaving at least 1.5 s for a late arrival; the route still fits the 28 s budget on plan.
     */
    @Test
    public void waterBearsGivesUpByTheEndOfAutoSoALateArrivalStillShoots() {
        RouteAnalysis a = waterBears().analyze();
        RouteAnalysis.StepInfo wait = waitStep(a);
        assertTrue(((Step.WaitForTip) wait.step).giveUpByAutoEnd());
        assertEquals(GameRules.AUTO_DURATION_SEC, a.giveUpLimitSec(wait), 1e-9);
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        assertEquals(GameRules.AUTO_DURATION_SEC - (a.totalSeconds() - wait.endSec()), a.latestGiveUpSec(wait), 1e-9);
        double arrivalSlack = giveUp - a.tipSettleSec() - wait.startSec;
        assertTrue("arrival slack " + arrivalSlack, arrivalSlack >= 1.5);
        assertTrue(a.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        assertFalse("M^2 keeps the budget (its give-up is set by the HIVE)", ((Step.WaitForTip) waitStep(m2().analyze()).step).giveUpByAutoEnd());
        assertTrue(waterBears().description().contains("The give-up time counts to the end of AUTO"));
    }

    /**
     * Situation (review): "no higher than the middle of the zone" let an 18 in Coastside overlap our park. Expected: the text gives the
     * real limit: Coastside reaches no more than 18.4 in into the zone, and that leaves a gap to our park.
     */
    @Test
    public void coastsideIsToldHowFarIntoTheZoneItMayReach() {
        double depth = PartnerTeamRoutes.coastsideZoneDepth();
        assertEquals(18.4, depth, 0.05);
        Rect park = Footprint.of(PartnerTeamRoutes.WATER_BEARS_PARK).bounds();
        assertTrue("our park is above it", park.minY > FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + depth);
        double middle = (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN) / 2.0;
        assertTrue("an 18 in robot centered on the middle would touch ours", middle + 9.0 > park.minY);
        String d = waterBears().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "reaching no more than %.1f in into the zone", depth)));
        assertFalse(d, d.contains("middle of the zone"));
    }

    /** Situation: a WAIT until a route clock time. Expected: it ends at that time whenever it starts, and takes no time if it starts later. */
    @Test
    public void aWaitUntilEndsAtItsClockTime() {
        AutoRoute r = AutoRoute.builder("until").start(58, org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .waitSeconds(2.0).waitUntil(5.0).waitUntil(3.0).build();
        RouteAnalysis a = r.analyze();
        assertEquals(3.0, a.step(2).durationSec, EPS);
        assertEquals(5.0, a.step(2).endSec(), EPS);
        assertEquals(0.0, a.step(3).durationSec, EPS);
        assertEquals("WAIT until 5.0 s", r.step(2).describe());
        assertEquals(5.0, ((Step.Wait) r.forAlliance(Alliance.BLUE).step(2)).untilSec(), EPS);
    }
}
