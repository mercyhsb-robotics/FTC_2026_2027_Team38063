package org.firstinspires.ftc.teamcode.autoshoot.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.CellSpec;
import org.firstinspires.ftc.teamcode.autoshoot.core.Point2;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.autoshoot.routes.Issue.Severity;
import org.junit.Test;

/** Tests {@link SelfTipRoutes} (we shoot the first tip) and that the seconds and points in the route texts match the code. */
public class SelfTipRoutesTest {
    private static final String[] TIER_WORDS = {"Safe", "Standard", "Aggressive", "Advanced"};
    private static final double TIME_LIMIT_SEC = BioBuzzConstants.Auto.AUTO_DURATION_SEC - BioBuzzConstants.Auto.TIME_SAFETY_MARGIN_SEC;

    private static List<AutoRoute> routes() {
        return SelfTipRoutes.routes();
    }

    /** The routes that fire at least one volley: every route of the family except {@link SelfTipRoutes#LEAVE_PARK}. */
    private static List<AutoRoute> shootingRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : routes()) {
            if (!r.id().equals(SelfTipRoutes.LEAVE_PARK)) {
                out.add(r);
            }
        }
        return out;
    }

    private static AutoRoute route(String id) {
        for (AutoRoute r : routes()) {
            if (r.id().equals(id)) {
                return r;
            }
        }
        throw new AssertionError("no route " + id);
    }

    private static List<Issue> warnings(AutoRoute r, Rule rule) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : RouteValidator.check(r)) {
            if (i.severity == Severity.WARN && i.rule == rule) {
                out.add(i);
            }
        }
        return out;
    }

    /** Situation: the SELF route catalog. Expected: at least 8 routes with unique lowercase ids that do not clash with other routes. */
    @Test
    public void thereAreAtLeastEightRoutesWithUniqueLowercaseIds() {
        List<AutoRoute> all = routes();
        assertTrue("routes: " + all.size(), all.size() >= 8);
        Set<String> seen = new HashSet<String>();
        Pattern lowercase = Pattern.compile("[a-z][a-z0-9_]*");
        for (AutoRoute r : all) {
            assertTrue("id '" + r.id() + "' is lowercase with underscores", lowercase.matcher(r.id()).matches());
            assertTrue("duplicate id " + r.id(), seen.add(r.id()));
        }
        Set<String> inCatalog = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("duplicate id in the catalog " + r.id(), inCatalog.add(r.id()));
        }
        assertTrue(inCatalog.containsAll(seen));
    }

    /** Situation: every route, both alliances. Expected: no ERROR; a WARN only for the G417 spare or top-up volley, with a step note. */
    @Test
    public void everyRouteValidatesWithNoErrorAndEveryWarnIsExplainedByItsStepNote() {
        for (AutoRoute red : routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                List<Issue> issues = RouteValidator.check(r);
                for (Issue i : issues) {
                    assertFalse(r.id() + " " + a + ": " + i, i.isError());
                    assertEquals(r.id() + " " + a + ": only G417 WARNs are expected: " + i, Rule.SHOOT_TARGET, i.rule);
                    String note = r.step(i.stepIndex).note();
                    assertNotNull(note);
                    assertTrue(r.id() + " " + a + ": the note of step " + (i.stepIndex + 1) + " explains the WARN", note.length() > 80);
                }
            }
        }
    }

    /**
     * Situation: each route's estimated time.
     * Expected: inside the AUTO limit minus the 2 s margin, 4 s or more to spare (10 s for Safe and Standard).
     */
    @Test
    public void everyRouteFinishesInsideTheAutoLimitMinusTheSafetyMarginWithSecondsToSpare() {
        for (AutoRoute r : routes()) {
            double sec = r.estimatedSeconds();
            assertTrue(r.id() + " takes " + sec + " s, limit " + TIME_LIMIT_SEC, sec <= TIME_LIMIT_SEC);
            assertTrue(r.id() + " has only " + (TIME_LIMIT_SEC - sec) + " s to spare", TIME_LIMIT_SEC - sec >= 4.0);
            if (r.title().startsWith("Safe") || r.title().startsWith("Standard")) {
                assertTrue(r.id() + " is " + r.title().split(":")[0] + " and takes " + sec + " s", sec <= BioBuzzConstants.Auto.AUTO_DURATION_SEC - 14.0);
            }
        }
    }

    /** Situation: the route titles. Expected: each starts with one tier word (Safe, Standard, Aggressive or Advanced) and a colon. */
    @Test
    public void everyTitleStartsWithExactlyOneTierWordAndAColon() {
        for (AutoRoute r : routes()) {
            int matches = 0;
            for (String tier : TIER_WORDS) {
                if (r.title().startsWith(tier + ":")) {
                    matches++;
                }
            }
            assertEquals(r.id() + ": '" + r.title() + "'", 1, matches);
        }
    }

    /** Situation: the family file. Expected: every route says SELF and names the tile of its start pose. */
    @Test
    public void everyRouteAssumesWeShootTheFirstTipAndNamesItsStartTile() {
        assertEquals(java.util.Collections.<String>emptyList(), RouteCatalog.familyProblems("SelfTipRoutes", routes(), FirstTip.SELF));
        for (AutoRoute r : routes()) {
            assertEquals(r.id(), FirstTip.SELF, r.firstTip());
            assertEquals(r.id(), org.firstinspires.ftc.teamcode.autoshoot.core.TileGrid.nameAt(r.startPose().x, r.startPose().y), r.startTile());
            assertEquals(r.id(), Alliance.RED, r.alliance());
        }
    }

    /**
     * Situation: the route texts.
     * Expected: each description names points, spare POLLEN, risks and partner role; each start note says why.
     */
    @Test
    public void everyDescriptionSaysThePointsTheSpareWhatCanGoWrongAndThePartner() {
        for (AutoRoute r : routes()) {
            String d = r.description();
            for (String part : new String[] {"POINTS", "SPARE POLLEN", "WHAT CAN GO WRONG", "THE PARTNER"}) {
                assertTrue(r.id() + " says " + part, d.contains(part));
            }
            assertTrue(r.id() + " has a start note that says why", r.step(0).note().contains(r.id().equals(SelfTipRoutes.LEAVE_PARK) ? "already checked" : "shooting pose"));
        }
    }

    /** Situation: each route set down 1 in and 3 degrees off, both alliances. Expected: still legal and valid. */
    @Test
    public void everyStartKeepsThePlacementMarginForBothAlliances() {
        for (AutoRoute red : routes()) {
            for (Alliance a : Alliance.values()) {
                StartRobustness.Report r = StartRobustness.check(red.forAlliance(a));
                assertTrue(red.id() + " " + a + ": " + r.summary(), r.placementSafe());
            }
        }
    }

    /**
     * Situation: the points each route claims.
     * Expected: LEAVE 3 + PARK 5 + one HIVE tip 20 = 28 (parking) or 23 (step-off); no second tip.
     */
    @Test
    public void thePointsAreWhatTheRouteRulesGive() {
        int leave = BioBuzzConstants.Auto.LEAVE_POINTS;
        int park = BioBuzzConstants.Auto.PARK_POINTS;
        int tip = BioBuzzConstants.Auto.TIP_POINTS;
        assertEquals(28, leave + park + tip);
        for (String id : new String[] {SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.GARDEN_CARRY_PARK, SelfTipRoutes.GARDEN_TOPUP_PARK}) {
            assertEquals(id, leave + park + tip, route(id).claimablePoints());
        }
        for (String id : new String[] {SelfTipRoutes.SHOOT_STEP_OFF, SelfTipRoutes.GARDEN_REFILL_READY, SelfTipRoutes.GARDEN_TOPUP_STEP_OFF, SelfTipRoutes.REAR_BANK}) {
            assertEquals(id, leave + tip, route(id).claimablePoints());
        }
        assertEquals("no LEAVE (the robot ends on the wall), no PARK: the tip only", tip, route(SelfTipRoutes.SHOOT_ONLY).claimablePoints());
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            assertEquals(r.id() + " tips the HIVE once, with its own first volley", 1, a.tips());
            assertEquals(r.id() + " claims no tip of the partner", 0, a.partnerTipPoints());
            assertEquals(r.id(), a.leave(), a.endWallGapIn() >= BioBuzzConstants.Auto.LEAVE_WALL_MARGIN_IN);
        }
    }

    /**
     * Situation: the broken-shooter route {@code self_leave_park}, both alliances.
     * Expected: no ERROR or WARN, no SHOOT or camera wait, LEAVE 3 + PARK 5 = 8 points and no tip, a Safe title, the start of the basic route.
     */
    @Test
    public void theLeaveParkRouteNeverShootsAndEarnsLeaveAndPark() {
        AutoRoute red = route(SelfTipRoutes.LEAVE_PARK);
        assertTrue(red.title().startsWith("Safe:"));
        assertEquals(0.0, route(SelfTipRoutes.ANCHOR_SHOOT_PARK).startPose().distanceTo(red.startPose()), 1e-9);
        for (Alliance a : Alliance.values()) {
            AutoRoute r = red.forAlliance(a);
            assertEquals(r.id() + " " + a + ": no ERROR and no WARN", new ArrayList<Issue>(), RouteValidator.check(r));
            for (Step s : r.steps()) {
                assertFalse(a + ": " + s.kind(), s.kind() == StepKind.SHOOT || s.kind() == StepKind.WAIT_FOR_TIP || s.kind() == StepKind.INTAKE);
            }
            RouteAnalysis an = r.analyze();
            assertEquals(a + " no tip", 0, an.tips());
            assertTrue(a + " LEAVE", an.leave());
            assertTrue(a + " PARK", an.park());
            assertFalse(a + " needs no camera", an.dependsOnTipConfirmation());
            assertEquals(a + " LEAVE + PARK", BioBuzzConstants.Auto.LEAVE_POINTS + BioBuzzConstants.Auto.PARK_POINTS, r.claimablePoints());
        }
        assertEquals(8, red.claimablePoints());
    }

    /**
     * Situation: each route's first volley.
     * Expected: the first SHOOT fires 4 from the start pose (no drive) and tips the HIVE with 3 POLLEN.
     */
    @Test
    public void theFirstVolleyIsFiredFromTheStartPoseAndTipsTheHiveWithThreePollen() {
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo first = a.step(1);
            assertEquals(r.id(), StepKind.SHOOT, first.step.kind());
            assertEquals(r.id(), 4, ((Step.Shoot) first.step).count());
            assertTrue(r.id() + " tips", first.tipped);
            assertEquals(r.id() + " 3 POLLEN tip a cell with 3 NECTAR", 3, first.tipNeeded);
            assertEquals(r.id(), 0.0, r.startPose().distanceTo(first.shootPose), 1e-9);
            assertEquals(r.id() + " fires at once", 0.0, first.startSec, 1e-9);
        }
    }

    /**
     * Situation: every volley.
     * Expected: inside the shooting cone ({@code AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG}); the validator does not check it.
     */
    @Test
    public void everyVolleyIsInsideTheShootingCone() {
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (!(info.step instanceof Step.Shoot)) {
                    continue;
                }
                CellSpec cell = a.field().cell(info.targetSide);
                Point2 launch = ShotGeometry.launchPoint(info.shootPose);
                double dx = launch.x - cell.originX;
                double dy = launch.y - cell.originY;
                double along = dx * Math.cos(cell.facingHeading) + dy * Math.sin(cell.facingHeading);
                double azimuth = Math.toDegrees(Math.acos(along / Math.hypot(dx, dy)));
                assertTrue(r.id() + " step " + (info.index + 1) + " stands " + azimuth + " degrees off the cell's direction",
                        azimuth <= BioBuzzConstants.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG);
                double standoff = ShotGeometry.standoff(info.shootPose, cell);
                assertTrue(r.id() + " step " + (info.index + 1) + " is " + standoff + " in from the aim point",
                        standoff >= BioBuzzConstants.Auto.SHOOT_STANDOFF_MIN_IN && standoff <= BioBuzzConstants.Auto.SHOOT_STANDOFF_MAX_IN);
            }
        }
    }

    /**
     * Situation: the top-up routes.
     * Expected: the second volley shoots the AUDIENCE cell planned DOWN, with one G417 WARN (the camera decides); no second tip is claimed.
     */
    @Test
    public void theTopUpVolleyIsGatedByTheCameraAndNeverClaimsAnotherTip() {
        for (String id : new String[] {SelfTipRoutes.GARDEN_TOPUP_PARK, SelfTipRoutes.GARDEN_TOPUP_STEP_OFF}) {
            AutoRoute r = route(id);
            int topUpIndex = -1;
            for (int i = 2; i < r.size(); i++) {
                if (r.step(i).kind() == StepKind.SHOOT) {
                    topUpIndex = i;
                }
            }
            assertTrue(id + " has a second volley", topUpIndex > 0);
            RouteAnalysis.StepInfo info = r.analyze().step(topUpIndex);
            assertFalse(id + ": the plan sees the audience cell as DOWN", info.targetWasUp);
            assertTrue(id + ": the note says the camera decides", r.step(topUpIndex).note().contains("camera"));
            int count = 0;
            for (Issue i : warnings(r, Rule.SHOOT_TARGET)) {
                count += i.stepIndex == topUpIndex ? 1 : 0;
            }
            assertEquals(id, 1, count);
            assertEquals(id, 1, r.analyze().tips());
        }
        for (String id : new String[] {SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.SHOOT_STEP_OFF, SelfTipRoutes.SHOOT_ONLY, SelfTipRoutes.GARDEN_CARRY_PARK,
                SelfTipRoutes.GARDEN_REFILL_READY}) {
            int volleys = 0;
            for (int i = 0; i < route(id).size(); i++) {
                volleys += route(id).step(i).kind() == StepKind.SHOOT ? 1 : 0;
            }
            assertEquals(id, 1, volleys);
        }
    }

    /**
     * Situation: the rear bank route.
     * Expected: the volley needs the camera to see the cell UP, fires 4 into an EMPTY cell (no tip); skipping it keeps LEAVE.
     */
    @Test
    public void theRearBankIsFiredOnlyAfterTheCameraSeesTheCellUpAndStillKeepsTheLeaveWithoutIt() {
        AutoRoute r = route(SelfTipRoutes.REAR_BANK);
        RouteAnalysis a = r.analyze();
        assertTrue(a.dependsOnTipConfirmation());
        RouteAnalysis.StepInfo bank = a.step(r.size() - 1);
        assertEquals(StepKind.SHOOT, bank.step.kind());
        assertTrue("it is the cell that came up", bank.targetWasUp && bank.upSideBefore == bank.targetSide);
        assertFalse("4 POLLEN do not tip an empty cell", bank.tipped);
        assertEquals(0, bank.nectarInCellBefore);
        assertEquals(4, bank.pollenInCellAfter);
        RouteAnalysis without = a.giveUpPlan();
        assertNotNull(without);
        assertEquals("the LEAVE does not depend on the bank", a.leave(), without.leave());
        assertEquals(a.points(), without.points());
    }

    /**
     * Situation: the seconds the route texts quote.
     * Expected: anchor start beats C1 by 0.7 s and B1 by 1.5 s; turned start saves 1.0 s (top-up), 0.4 s (one trip); step-off saves 3 s.
     */
    @Test
    public void theSecondsThatTheTextsQuoteAreTheSecondsTheCodeComputes() {
        double anchor = route(SelfTipRoutes.ANCHOR_SHOOT_PARK).estimatedSeconds();
        double c1 = fromTile(2).estimatedSeconds();
        double b1 = fromTile(1).estimatedSeconds();
        assertEquals("the basic route says 0.7 s against tile C1", 0.7, c1 - anchor, 0.15);
        assertEquals("the basic route says 1.5 s against tile B1", 1.5, b1 - anchor, 0.2);
        assertTrue(route(SelfTipRoutes.ANCHOR_SHOOT_PARK).description().contains("0.7 s against tile C1"));
        assertTrue(route(SelfTipRoutes.ANCHOR_SHOOT_PARK).description().contains("1.5 s against tile B1"));
        double turnedTopUp = SelfTipRoutes.gardenTopUpPark(SelfTipRoutes.TURNED_START).estimatedSeconds();
        double anchorTopUp = SelfTipRoutes.gardenTopUpPark(SelfTipRoutes.ANCHOR_START).estimatedSeconds();
        assertEquals("the top-up note says about 1.0 s", 1.0, anchorTopUp - turnedTopUp, 0.3);
        assertTrue(route(SelfTipRoutes.GARDEN_TOPUP_PARK).step(0).note().contains("about 1.0 s"));
        double oneTrip = fromStart(SelfTipRoutes.ANCHOR_START).estimatedSeconds() - fromStart(SelfTipRoutes.TURNED_START).estimatedSeconds();
        assertEquals("the note says 0.4 s", 0.4, oneTrip, 0.15);
        assertTrue(route(SelfTipRoutes.GARDEN_TOPUP_PARK).step(0).note().contains("just 0.4 s"));
        double withPark = route(SelfTipRoutes.GARDEN_TOPUP_PARK).estimatedSeconds();
        double stepOff = route(SelfTipRoutes.GARDEN_TOPUP_STEP_OFF).estimatedSeconds();
        assertTrue("the step-off route is the shorter: " + stepOff + " against " + withPark, stepOff < withPark);
        assertTrue(route(SelfTipRoutes.GARDEN_TOPUP_STEP_OFF).description().contains("3 s earlier"));
        assertEquals(3.0, withPark - stepOff, 0.5);
    }

    /** Basic route from a start that is already a shooting pose (shoots at once). */
    private static AutoRoute fromStart(Pose2 s) {
        return AutoRoute.builder("park").title("park").startTile("B1").start(s.x, s.y, s.headingDegrees())
                .shootUp(s.x, s.y, s.headingDegrees(), 4)
                .driveConstant(30.0, 14.8, -90.0)
                .driveReverseTangent(30.0, 84.0)
                .driveLinear(SelfTipRoutes.PARK_LOW.x, SelfTipRoutes.PARK_LOW.y, 0.0)
                .park(SelfTipRoutes.PARK_LOW.x, SelfTipRoutes.PARK_LOW.y, 0.0).build();
    }

    /** Basic route from a standard tile start (front on the audience wall); the solver picks the shooting pose. */
    private static AutoRoute fromTile(int tileColumn) {
        double x = org.firstinspires.ftc.teamcode.autoshoot.core.TileGrid.centerX(tileColumn);
        return AutoRoute.builder("tile").title("tile").startTile("B1").start(x, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90.0)
                .shootUp(4)
                .driveConstant(30.0, 14.8, -90.0)
                .driveReverseTangent(30.0, 84.0)
                .driveLinear(SelfTipRoutes.PARK_LOW.x, SelfTipRoutes.PARK_LOW.y, 0.0)
                .park(SelfTipRoutes.PARK_LOW.x, SelfTipRoutes.PARK_LOW.y, 0.0).build();
    }

    /**
     * Situation: any two routes.
     * Expected: they differ in step kinds or end pose; same-start routes end differently or differ by 1 s or more.
     */
    @Test
    public void noTwoRoutesAreNearDuplicates() {
        List<AutoRoute> all = routes();
        for (int i = 0; i < all.size(); i++) {
            for (int j = i + 1; j < all.size(); j++) {
                AutoRoute a = all.get(i);
                AutoRoute b = all.get(j);
                List<StepKind> ka = new ArrayList<StepKind>();
                List<StepKind> kb = new ArrayList<StepKind>();
                for (Step s : a.steps()) {
                    ka.add(s.kind());
                }
                for (Step s : b.steps()) {
                    kb.add(s.kind());
                }
                boolean sameStart = a.startPose().distanceTo(b.startPose()) < 0.5;
                boolean sameEnd = a.endPoses().get(a.size() - 1).distanceTo(b.endPoses().get(b.size() - 1)) < 0.5;
                boolean sameKinds = ka.equals(kb);
                String pair = a.id() + " and " + b.id();
                assertFalse(pair + " have the same steps and the same end", sameKinds && sameEnd);
                if (sameStart && sameEnd) {
                    assertTrue(pair + " start and end alike must differ in what they do", !sameKinds);
                }
                if (sameKinds && sameStart) {
                    assertTrue(pair + " differ by at least 1 s", Math.abs(a.estimatedSeconds() - b.estimatedSeconds()) >= 1.0 || !sameEnd);
                }
            }
        }
    }

    /** Situation: the id constants. Expected: they name the routes in catalog order. */
    @Test
    public void theIdConstantsAreTheRoutesInOrder() {
        List<String> ids = new ArrayList<String>();
        for (AutoRoute r : routes()) {
            ids.add(r.id());
        }
        assertEquals(Arrays.asList(SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.SHOOT_STEP_OFF, SelfTipRoutes.SHOOT_ONLY, SelfTipRoutes.LEAVE_PARK, SelfTipRoutes.GARDEN_CARRY_PARK,
                SelfTipRoutes.GARDEN_REFILL_READY, SelfTipRoutes.GARDEN_TOPUP_STEP_OFF, SelfTipRoutes.GARDEN_TOPUP_PARK, SelfTipRoutes.REAR_BANK), ids);
    }

    /**
     * Situation: the shared poses.
     * Expected: anchor start = anchor shot spot; park is 6.5 in into the LOADING ZONE, 4 in off the red wall; rear shot clears the plate.
     */
    @Test
    public void theSharedPosesAreWhatTheTextsSay() {
        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        assertEquals(BioBuzzConstants.Robot.FRONT_EXTENT_IN, anchor.y, 1e-9);
        assertEquals(BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN, anchor.x, 1e-9);
        Pose2 park = SelfTipRoutes.PARK_LOW;
        double overlapY = park.y + BioBuzzConstants.Robot.LEFT_EXTENT_IN - BioBuzzConstants.Auto.RED_LOADING_ZONE_Y_MIN_IN;
        assertEquals(6.5, overlapY, 1e-9);
        assertEquals("4 in off the red wall", 4.0, park.x - BioBuzzConstants.Robot.REAR_EXTENT_IN, 0.05);
        Pose2 rear = SelfTipRoutes.REAR_SHOT;
        double plateRight = BioBuzzConstants.Field.FLOWER_CENTERS_IN[1][0] + BioBuzzConstants.Field.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        double robotLeft = rear.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        assertEquals("the note says " + SelfTipRoutes.rearPlateGapText() + " in clear of the rear FLOWER's plate", Double.parseDouble(SelfTipRoutes.rearPlateGapText()),
                robotLeft - plateRight, 0.05);
        boolean said = false;
        for (AutoRoute r : routes()) {
            if (r.id().equals(SelfTipRoutes.REAR_BANK)) {
                for (Step s : r.steps()) {
                    said |= s.note().contains(SelfTipRoutes.rearPlateGapText() + " in clear of the rear-wall FLOWER's plate");
                }
            }
        }
        assertTrue("the note of the move says it", said);
        assertEquals("the text says 3.6 in off the rear wall", 3.6,
                BioBuzzConstants.Field.SIZE_IN - (rear.y + BioBuzzConstants.Robot.FRONT_EXTENT_IN), 0.05);
    }
}
