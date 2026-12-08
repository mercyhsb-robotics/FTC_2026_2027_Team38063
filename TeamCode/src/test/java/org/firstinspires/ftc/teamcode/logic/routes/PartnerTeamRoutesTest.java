package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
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
     * Situation: the M^2 start (the user's "inside of the FLOWER on the audience wall" = our END-wall FLOWER: rear wall for RED; user,
     * 2026-12-05: "start on the field midline"). Expected: front flat ON the rear wall facing it, right edge ON the C6/D6 seam (the center
     * line), never over it, the left edge clear of the rear FLOWER's bracket; a legal start (G304.A), only a WARN for the line margin, and
     * the first move ends 0.5 in or more off the line; the words say which wall it is for each alliance and to never go over the line.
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
        assertTrue("inside (right of) the rear FLOWER", b.minX > bracket.maxX + 2.0);
        assertEquals(PartnerTeamRoutes.m2StartRoom(), b.minX - bracket.maxX, EPS);
        for (Alliance a : Alliance.values()) {
            AutoRoute ra = r.forAlliance(a);
            RouteAnalysis an = ra.analyze();
            assertTrue(a + ": " + StartRules.check(an.field(), ra.startPose()), StartRules.isLegal(an.field(), ra.startPose()));
            List<Issue> side = issuesOf(ra, Issue.Rule.SIDE_G402);
            assertEquals(a + ": " + side, 1, side.size());
            assertFalse(a + ": only a WARN at the START", side.get(0).isError());
            assertEquals(0, side.get(0).stepIndex);
            double past = an.field().bodyPastCenterLine(Footprint.of(an.step(1).to));
            assertTrue(a + ": the first move ends " + (-past) + " in off the line", past <= -AutoPlanning.Checker.SIDE_LINE_MARGIN_IN + EPS);
        }
        assertTrue(r.description(), r.description().contains("rear wall for RED, audience wall for BLUE"));
        assertTrue(r.description(), r.description().contains("right edge on the center line (C6/D6 seam), never over it"));
        assertTrue(r.step(0).note(), r.step(0).note().contains("right edge on the center line (C6/D6 seam), never over it"));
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
     * Situation: the steps. Expected: M^2: short move, wait, shoot 3, to the hold above the HIVE, hold until 14.5 s, one curve across and
     * down the side (square to the rear wall until it is past the HIVE: a rotation target), FLOWER, park. WATER BEARS:
     * FLOWER, up the side, hold until a clock time, to the rear FLOWER, wait, shoot ALL 4 (decision 27), FLOWER, park.
     */
    @Test
    public void theStepsComeInTheOrderTheUserGave() {
        // M^2: a WAIT until a clock time above the HIVE, until Team M is in its spot
        assertEquals("START DRIVE WAIT_FOR_TIP SHOOT DRIVE WAIT DRIVE INTAKE DRIVE PARK", kinds(m2()));
        Step.Drive corner = (Step.Drive) m2().step(6);
        assertEquals("one curve, no stop at the corner", 2, corner.via().size());
        assertEquals(1, corner.plan().rotationTargets().size());
        assertEquals("START DRIVE INTAKE DRIVE WAIT DRIVE WAIT_FOR_TIP SHOOT INTAKE DRIVE PARK", kinds(waterBears()));
        RouteAnalysis a = m2().analyze();
        assertTrue(a.step(3).shootPose.distanceTo(PartnerTeamRoutes.M2_SHOT) < EPS);
        assertEquals(PartnerTeamRoutes.M2_VOLLEY, ((Step.Shoot) m2().step(3)).count());
        assertEquals("3 of the 4 pre-loads: 4 end too late to leave Team M's spot in time", 3, PartnerTeamRoutes.M2_VOLLEY);
        Step.Wait m2Hold = (Step.Wait) m2().step(5);
        assertTrue(m2Hold.isUntil());
        assertEquals(PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, m2Hold.untilSec(), EPS);
        assertEquals("ALL 4 pre-loads (decision 27)", 4, ((Step.Shoot) waterBears().step(7)).count());
        assertEquals(4, PartnerTeamRoutes.WATER_BEARS_VOLLEY);
        // WATER BEARS shoots on the straight line in of its LEFT wheel at the rear FLOWER, inside the range band, so the volley needs no
        // step and the release then drives straight in (no turn, no step back)
        RouteAnalysis w = waterBears().analyze();
        assertTrue(w.step(7).shootPose.distanceTo(FlowerRoutes.REAR_FLOWER_SHOT) < EPS);
        assertTrue(PartnerTeamRoutes.REAR_PRESS.onLine(w.step(7).shootPose, 1e-6, 1e-9));
        assertNull("no line-up move before the release", w.step(8).approach);
        // the hold is a wait until a route clock time, so an early robot still waits; with 5 wiggles at the first FLOWER the robot on
        // plan gets there after it, so it never leaves the hold before Coastside must be parked
        Step.Wait hold = (Step.Wait) waterBears().step(4);
        assertTrue(hold.isUntil());
        assertEquals(PartnerTeamRoutes.COASTSIDE_PARKED_SEC, hold.untilSec(), EPS);
        assertTrue(w.step(4).endSec() + "", w.step(4).endSec() >= PartnerTeamRoutes.COASTSIDE_PARKED_SEC - EPS);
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
     * Situation (user, 2026-12-05: stay on the proper half in AUTO), both routes, both alliances. Expected: the WHOLE robot outline stays
     * at least SIDE_LINE_MARGIN_IN on our side of the center line at every pose, and neither route drives under the HIVE: on our half
     * the lane between the HIVE's legs is too narrow for the robot plus the lane margin on both sides.
     */
    @Test
    public void bothRoutesStayOnOurHalfAndNeverDriveUnderTheHive() {
        for (Alliance al : Alliance.values()) {
            for (AutoRoute red : both()) {
                AutoRoute r = red.forAlliance(al);
                RouteAnalysis a = r.analyze();
                // M^2 starts with its right edge ON the line (G304.A): the start and its first move only leave the line
                double startPast = a.field().bodyPastCenterLine(Footprint.of(r.startPose()));
                for (RouteAnalysis.StepInfo info : a.steps()) {
                    boolean leaving = startPast > -AutoPlanning.Checker.SIDE_LINE_MARGIN_IN && info.index <= 1;
                    double allowed = leaving ? Math.min(startPast, 0.0) : -AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
                    for (Pose2 p : a.posesDuring(info, 0.0, Double.POSITIVE_INFINITY)) {
                        double past = a.field().bodyPastCenterLine(Footprint.of(p));
                        assertTrue(r.id() + " " + al + ": " + past + " at " + p, past <= allowed + 1e-6);
                    }
                }
                assertTrue(r.id() + " " + al + ": never under the HIVE", Double.isNaN(PartnerTeamRoutes.underHiveWindow(a)[0]));
                for (Step s : r.steps()) {
                    assertFalse(r.id() + " " + al + ": no allowUnderHive", s instanceof Step.Drive && ((Step.Drive) s).allowsUnderHive());
                }
            }
        }
        // the lane on our half, from the leaning leg to the center line, is less than the robot plus the lane margin plus the line margin
        RouteAnalysis a = m2().analyze();
        double need = PartnerTeamRoutes.ownLaneNeedIn();
        assertTrue(PartnerTeamRoutes.ownLaneWidth(a) + " vs " + need, PartnerTeamRoutes.ownLaneWidth(a) < need);
        assertTrue(m2().description().contains("It does NOT drive under the HIVE"));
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
     * the biggest gap the chosen park depth leaves (within 0.2 in), below the POLLEN released along the rear wall.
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
        // the biggest gap the chosen park depth (overlap) leaves
        double biggest = PartnerTeamRoutes.COASTSIDE_PARKED.maxY < FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - overlap
                ? FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - overlap - PartnerTeamRoutes.COASTSIDE_PARKED.maxY : 0.0;
        assertTrue("gap " + gap, gap > 0.0 && gap >= biggest - 0.2);
        assertTrue("close to the red wall", b.minX < 4.0);
        assertTrue(b.maxY < FieldGeometry.FLOWER_CENTERS_IN[1][1] - 5.0);
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "%.1f in above the parked Coastside", gap)));
    }

    /**
     * Situation: both routes, both alliances. Expected: no ERROR, inside the 28 s budget without the spare wiggles, LEAVE and PARK. WATER
     * BEARS (outside the HIVE) has two G407 WARNs (herding): the first FLOWER release holds 4, and so does the second one if the tip is
     * never seen; and a time WARN only if 5 + 5 wiggles end past 30 s on plan (the runner then cuts the end of the last spare; with the
     * CAD geometry, 2026-12-07, they fit, so no time WARN). M^2 has four WARNs: the start ON the center line
     * (G304.A allows it; the first move leaves the line), the small slack (its give-up keeps the robot 3 in clear of Team M's spot by
     * 13.5 s, so Team M must tip on time), the hold inside the opponent HIVE's spill zone (G409), and the FLOWER release while holding 4
     * if the tip is never seen (G407).
     */
    @Test
    public void bothRoutesAreLegalAndFitTheBudget() {
        double budget = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
        for (AutoRoute red : both()) {
            for (Alliance al : Alliance.values()) {
                AutoRoute r = red.forAlliance(al);
                RouteAnalysis a = r.analyze();
                // without the spare wiggles inside the budget; with them inside AUTO (a late robot cuts them first)
                assertTrue(r.id() + " " + al + ": " + a.neededSeconds(), a.neededSeconds() <= budget);
                // with them inside AUTO, but for the end of the last release's spare (the runner cuts that on plan)
                assertTrue(r.id() + " " + al + ": " + a.totalSeconds(), a.totalSeconds() - lastSpare(a) <= GameRules.AUTO_DURATION_SEC);
                assertEquals(8, a.points());
                List<Issue> issues = RouteValidator.check(r);
                for (Issue i : issues) {
                    assertFalse(r.id() + " " + al + ": " + i, i.isError());
                }
                if (red.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
                    // a time WARN only when the spare wiggles run past 30 s on plan (the runner cuts the last spare)
                    int timeWarns = a.totalSeconds() > GameRules.AUTO_DURATION_SEC ? 1 : 0;
                    assertEquals(r.id() + " " + al + ": " + issues, 2 + timeWarns, issues.size());
                    assertEquals(2, issuesOf(r, Issue.Rule.CAPACITY_G407).size());
                    assertEquals("time WARN only past 30 s on plan: " + a.totalSeconds(), timeWarns, issuesOf(r, Issue.Rule.TIME_G401).size());
                } else {
                    assertEquals(r.id() + " " + al + ": " + issues, 4, issues.size());
                    assertEquals(1, issuesOf(r, Issue.Rule.SIDE_G402).size());
                    assertEquals(1, issuesOf(r, Issue.Rule.TIP_ASSUMPTION).size());
                    assertEquals(1, issuesOf(r, Issue.Rule.SPILL_G409).size());
                    assertEquals(1, issuesOf(r, Issue.Rule.CAPACITY_G407).size());
                }
            }
        }
    }

    /**
     * Situation: the wait for the partner's tip. Expected: WATER BEARS gives up at the latest the time budget allows (rounded down to a
     * tenth) with at least the minimum slack; M^2 gives up at the latest tip confirm that still has it out of Team M's spot by 13.5 s;
     * the texts quote the real numbers.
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
        // a tip confirmed right at the give-up time still has the robot out of Team M's spot by 13.5 s; 0.1 s later would not
        RouteAnalysis atGiveUp = RouteAnalysis.ofWithPartnerTipAt(m2(), mGiveUp - m.tipSettleSec());
        assertEquals(PartnerTeamRoutes.M2_VOLLEY, atGiveUp.pollenShot());
        double spotClear = PartnerTeamRoutes.m2SpotClearSec(atGiveUp);
        assertTrue(spotClear + "", spotClear <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
        double late = PartnerTeamRoutes.m2SpotClearSec(m) + (mGiveUp + 0.1 - waitStep(m).endSec());
        assertTrue(late + "", late > PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC);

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
     * Situation: M^2 with TEAM M (tip 8.0 s; Team M drives up our side corridor and into its spot in front of the rear FLOWER by 14 s,
     * its earliest 4th rear shot at 16.0 s). Expected, both alliances: the robot shoots in column C (standoff band, back at the cell),
     * leaves Team M's spot by 13.5 s, holds above the HIVE until 14.5 s (14.0 + 0.5 to spare), reaches the side corridor only after Team M, and is out of
     * the rear cell's spill zone by 15.5 s. With all 4 shots it would leave Team M's spot too late: that is why it shoots 3.
     */
    @Test
    public void m2KeepsClearOfTeamM() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = m2().forAlliance(al).analyze();
            double spotClear = PartnerTeamRoutes.m2SpotClearSec(a);
            assertTrue(al + ": out of Team M's spot at " + spotClear, spotClear <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
            assertFalse(al + ": not back in Team M's spot", PartnerTeamRoutes.inBetween(a, PartnerTeamRoutes.TEAM_M_SPOT,
                    PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC, Double.POSITIVE_INFINITY));
            assertTrue(al + ": shooting spot reached long before the tip", PartnerTeamRoutes.waitStart(a) < PartnerTeamRoutes.M2_TIP_SEC);
            double outBy = PartnerTeamRoutes.m2OutBy(a);
            assertTrue(al + ": out of the rear spill zone by " + outBy, outBy <= PartnerTeamRoutes.M2_SAFE_BY_SEC + 1e-9);
            double corridor = PartnerTeamRoutes.firstTimeIn(a, PartnerTeamRoutes.TEAM_M_CORRIDOR);
            assertTrue(al + ": side corridor at " + corridor, corridor >= PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
            assertEquals(al + ": across only after the hold", PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, a.step(6).startSec, 1e-6);
        }
        // the hold: above the HIVE keep-out, below Team M's spot, outside the corridor
        RouteAnalysis a = m2().analyze();
        Rect hold = Footprint.of(PartnerTeamRoutes.M2_HOLD).bounds();
        assertTrue("above the HIVE keep-out", hold.minY > a.field().hiveKeepOut().maxY);
        assertTrue("below Team M's spot", hold.maxY < PartnerTeamRoutes.TEAM_M_SPOT.minY);
        assertTrue("right of the corridor", hold.minX > PartnerTeamRoutes.TEAM_M_CORRIDOR.maxX);
        // the planner's shooting band (31.5 to 41.5 in) and the back pointed at the cell
        double standoff = RouteShotGeometry.standoff(PartnerTeamRoutes.M2_SHOT, a.field().cell(a.step(3).targetSide));
        assertTrue("standoff " + standoff, standoff >= 31.5 && standoff <= 41.5);
        assertTrue(Math.toDegrees(RouteShotGeometry.aimError(PartnerTeamRoutes.M2_SHOT, a.field().cell(a.step(3).targetSide))) < 2.0);
        assertTrue("column C", PartnerTeamRoutes.M2_SHOT.x > TileGrid.seamIn(2) && PartnerTeamRoutes.M2_SHOT.x < SEAM_3);
        // our 3 + Team M's 4 = 7: no tip; all 4 would leave Team M's spot too late
        assertTrue(PartnerTeamRoutes.M2_VOLLEY + 4 < GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD);
        RouteAnalysis four = PartnerTeamRoutes.m2WithVolley(4).analyze();
        assertTrue("4 shots: out of the spot at " + PartnerTeamRoutes.m2SpotClearSec(four),
                PartnerTeamRoutes.m2SpotClearSec(four) > PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC);
    }

    /**
     * Situation: WATER BEARS with COASTSIDE CIRCUITS (tip 8 s; Coastside crosses from the top of the HIVE lane into the zone about 9 to
     * 11 s, then stays parked against the red wall across from the lane exit). Expected, both alliances: the robot is never in that
     * crossing band from 9.0 to 11.0 s, never in the spill zone of the cell Coastside tipped while its POLLEN fall (G409), and passes the parked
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
     * Situation: the user asked whether the path outside the HIVE (PATH B) is more time efficient than the one under it (PATH A); checked
     * again with the falling-POLLEN rule and the own-half rule (PATH A now goes up the lane in our column C). Expected: PATH A breaks the
     * HIVE lane margin (our half of the lane is too narrow) and is not 0.5 s or more faster; it has no G409 finding now (the POLLEN are down
     * long before it gets there). PATH B fits with no finding, so it is route 36, and the text quotes both times.
     */
    @Test
    public void theOutsidePathIsKeptBecauseTheHivePathDoesNotFitOnOurHalf() {
        AutoRoute pathA = PartnerTeamRoutes.waterBearsUnderHive();
        assertFalse(issuesOf(pathA, Issue.Rule.HIVE_KEEPOUT).isEmpty());
        assertTrue(issuesOf(pathA, Issue.Rule.SPILL_G409).isEmpty());
        assertTrue(issuesOf(pathA, Issue.Rule.SIDE_G402).isEmpty());
        RouteAnalysis a = pathA.analyze();
        RouteAnalysis b = waterBears().analyze();
        assertTrue(a.totalSeconds() + " vs " + b.totalSeconds(), a.totalSeconds() > b.totalSeconds() - 0.5);
        assertTrue(b.neededSeconds() <= RouteAnalysis.timeBudgetSec());
        assertEquals(4, b.pollenShot());
        String d = waterBears().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "would end at %.1f s, %.1f s %s than this way", a.totalSeconds(),
                Math.abs(b.totalSeconds() - a.totalSeconds()), a.totalSeconds() < b.totalSeconds() ? "faster" : "slower")));
    }

    /**
     * Situation: what the drive team tells TEAM M. Expected: their first rear volley of 4 is fine, but no 8th POLLEN before our robot is
     * out of the rear cell's spill zone (on plan); a late first tip is no danger (the robot never enters that cell's spill zone, even
     * after a give-up); the hold above the HIVE is named.
     */
    @Test
    public void m2TellsTeamMWhenNotToFeedOurHive() {
        RouteAnalysis a = m2().analyze();
        RouteAnalysis g = a.giveUpPlan();
        String d = m2().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "put no 8th POLLEN into that cell before about %.1f s",
                Math.ceil(PartnerTeamRoutes.m2OutBy(a) * 10.0 - 1e-9) / 10.0)));
        assertTrue(d, d.contains("Your first rear volley of 4 is fine (with our 3 it makes 7)"));
        for (RouteAnalysis r : new RouteAnalysis[] {a, g}) {
            assertTrue("never in the spill zone of the cell Team M tips", Double.isNaN(PartnerTeamRoutes.unsafeTipWindow(r, a.field().initialUpSide())[0]));
        }
        assertTrue(d, d.contains("A late tip is no danger to it"));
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

    /** Situation: every DRIVE of both routes. Expected: none starts with a turn on the spot (each turns while it drives, or not at all). */
    @Test
    public void noLegTurnsOnTheSpot() {
        TimingModel t = new TimingModel();
        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (info.path != null && info.step instanceof Step.Drive) {
                    assertEquals(r.id() + " step " + info.index, 0.0, t.preTurnSeconds(info.path), 0.0);
                }
            }
        }
    }

    /**
     * Situation: the tip never comes (give-up plan). Expected: the volley is left out, every FLOWER is still released, and the robot still
     * parks with its LEAVE inside the budget; M^2 still crosses above the HIVE at 14.0 s.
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
        double holdUntil = ((Step.Wait) m2().step(5)).untilSec();
        assertEquals("across after the hold", holdUntil, g.step(6).startSec, 1e-6);
    }

    /**
     * Situation: M^2 after a give-up (the tip never came). Expected: the robot holds above the HIVE until 14.5 s (Team M in its spot by 14.0),
     * reaches the side corridor only after Team M, and still parks in time; on plan the hold is short.
     */
    @Test
    public void m2HoldsAboveTheHiveUntilTeamMHasPassed() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = m2().forAlliance(al);
            RouteAnalysis a = r.analyze();
            RouteAnalysis g = a.giveUpPlan();
            Step.Wait hold = (Step.Wait) r.step(5);
            assertTrue(hold.isUntil());
            assertEquals(PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, hold.untilSec(), 1e-9);
            assertTrue(al + ": on plan the hold is short", a.step(5).durationSec < 1.0);
            double corridor = PartnerTeamRoutes.firstTimeIn(g, PartnerTeamRoutes.TEAM_M_CORRIDOR);
            assertTrue(al + ": side corridor at " + corridor, corridor >= PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
            assertTrue(al + ": still parks in time", g.park() && g.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        }
        String d = m2().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "waits there until %.1f s on the route clock", PartnerTeamRoutes.M2_HOLD_UNTIL_SEC)));
    }

    /**
     * Situation (review): a slow flywheel stretches the M^2 volley. Expected: the volley has its own end-by time: a volley that ends then
     * still has the robot out of Team M's spot by 13.5 s; the plan's volley ends before it.
     */
    @Test
    public void theM2VolleyEndsInTimeToLeaveTeamMsSpot() {
        RouteAnalysis a = m2().analyze();
        Step.Shoot shoot = (Step.Shoot) m2().step(3);
        assertTrue(shoot.hasEndBy());
        assertEquals(PartnerTeamRoutes.m2VolleyEndBy(a), shoot.endBySec(), 1e-9);
        RouteAnalysis.StepInfo info = a.step(3);
        assertTrue("the plan's volley ends first", info.endSec() < shoot.endBySec());
        double outIfCut = PartnerTeamRoutes.m2SpotClearSec(a) + (shoot.endBySec() - info.endSec());
        assertTrue("out by " + outIfCut, outIfCut <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
        assertTrue("0.1 s later would not be", outIfCut + 0.1 > PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC);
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
        assertTrue(waterBears().description().contains("front 3 in below the HIVE frame's top edge"));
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
        // the second release's spare wiggle soaks up lateness too: a late robot cuts it first
        assertTrue(a.spareWiggleSecAfter(wait) > 0.0);
        assertEquals(GameRules.AUTO_DURATION_SEC - (a.totalSeconds() - wait.endSec()) + a.spareWiggleSecAfter(wait), a.latestGiveUpSec(wait), 1e-9);
        double arrivalSlack = giveUp - a.tipSettleSec() - wait.startSec;
        // 1.5 s with 4 wiggles; the spare wiggle at the first FLOWER (user, 2026-12-05) makes the robot arrive 0.8 s later
        assertTrue("arrival slack " + arrivalSlack, arrivalSlack >= 1.2);
        assertTrue(a.neededSeconds() <= RouteAnalysis.timeBudgetSec());
        assertFalse("M^2 keeps the budget (its give-up is set by Team M's spot)", ((Step.WaitForTip) waitStep(m2().analyze()).step).giveUpByAutoEnd());
        assertTrue(waterBears().description().contains("The give-up time counts to the end of AUTO"));
    }

    /**
     * Situation (review): "no higher than the middle of the zone" let an 18 in Coastside overlap our park. Expected: the text gives the
     * real limit: Coastside reaches no more than 16.4 in into the zone (our park is 5.1 in deep, past the tape), and that leaves a gap.
     */
    @Test
    public void coastsideIsToldHowFarIntoTheZoneItMayReach() {
        double depth = PartnerTeamRoutes.coastsideZoneDepth();
        assertEquals(16.4, depth, 0.05);
        assertEquals("our park reaches 5.1 in into the zone", 5.1, PartnerTeamRoutes.parkOverlap(PartnerTeamRoutes.WATER_BEARS_PARK), 0.05);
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

    /** Seconds (s) of spare wiggle in the route's last FLOWER release; 0 if none. */
    private static double lastSpare(RouteAnalysis a) {
        double spare = 0.0;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.press != null) {
                spare = a.spareWiggleSec(info);
            }
        }
        return spare;
    }

}
