package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Tests the lane under the HIVE (about 20 in shorter than going around): only a DRIVE with {@code allowUnderHive()} may enter it.
 * Other legs stay out of the HIVE footprint ({@link HiveSolid}, G409 / G417). At rest = a tip is confirmed and nothing was launched since.
 */
public class HiveLaneTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    private static final double MARGIN = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
    /** Left tip of the leg stubs (x, in); the lane is open to the right of it. */
    private static final double STUB_TIP = HiveSolid.of(FieldGeometry.CENTER_IN, AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN).narrowestLane()[0];
    /** x (in) of a robot facing -90 whose red-side edge is exactly the lane margin from the stub tips. */
    private static final double LIMIT_X = STUB_TIP + MARGIN + SIDE;

    private static List<Issue> validate(AutoRoute.Builder b) {
        AutoRoute red = b.build();
        List<Issue> r = RouteValidator.check(red);
        List<Issue> blue = RouteValidator.check(red.forAlliance(Alliance.BLUE));
        assertEquals("red and blue findings differ:\n" + r + "\n" + blue, signature(r), signature(blue));
        return r;
    }

    private static List<String> signature(List<Issue> issues) {
        List<String> out = new ArrayList<String>();
        for (Issue i : issues) {
            out.add(i.severity + "/" + i.rule + "/" + i.stepIndex);
        }
        return out;
    }

    private static int count(List<Issue> issues, Rule rule, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    /** From the audience-wall start (x = 58) to the lane axis, then the lane leg (step 2), then out the other side. */
    private static AutoRoute.Builder laneRoute(double laneX, boolean flag) {
        AutoRoute.Builder b = AutoRoute.builder("lane").start(58.0, FRONT, -90)
                .driveConstant(laneX, 38.0, -90).label("to the lane")
                .driveConstant(laneX, 105.0, -90).label("the lane");
        if (flag) {
            b = b.allowUnderHive();
        }
        // x 57.896: the right side edge (8.996 in out) stops just short of the opponent REAR cell's spill zone (x 66.89)
        return b.driveConstant(57.896, 120.0, -90).label("out");
    }

    /**
     * Situation: lane leg at x = 64 with and without the flag. Expected: no flag = HIVE ERROR on step 3; flag = no HIVE ERROR, and the
     * findings are G402 (at x = 64 the robot reaches over the center line: on our half the lane is too narrow for the margin) and,
     * since 2026-12-18 (under-HIVE hardening), HIVE_LANE on the lane leg: it faces -90, not 0 or 180, and it passes the opponent's
     * spill zones' x range.
     */
    @Test
    public void theLaneIsAnErrorByDefaultAndOnlyAWarningWithTheFlag() {
        List<Issue> off = validate(laneRoute(64.0, false));
        assertEquals(off.toString(), 1, count(off, Rule.HIVE_KEEPOUT, Severity.ERROR));
        for (Issue i : off) {
            if (i.rule == Rule.HIVE_KEEPOUT) {
                assertEquals("the lane leg is step 3", 2, i.stepIndex);
                assertTrue(i.message, i.message.contains("allowUnderHive"));
            }
        }
        List<Issue> on = validate(laneRoute(64.0, true));
        assertEquals(on.toString(), 0, count(on, Rule.HIVE_KEEPOUT, Severity.ERROR));
        for (Issue i : on) {
            assertTrue("only the center line and the lane rules: " + on, i.rule == Rule.SIDE_G402 || i.rule == Rule.HIVE_LANE);
            if (i.rule == Rule.HIVE_LANE) {
                assertEquals("on the lane leg: " + i, 2, i.stepIndex);
            }
        }
        assertTrue(on.toString(), count(on, Rule.SIDE_G402, Severity.ERROR) >= 1);
        assertEquals("facing -90 under the HIVE: " + on, 1, count(on, Rule.HIVE_LANE, Severity.ERROR));
    }

    /** The lane route facing the red wall (180 deg) all the way, the wall-side edge (the wedge) the lane margin from the stub tips. */
    private static AutoRoute.Builder squareLaneRoute(AutoRoute.Builder start) {
        double x = STUB_TIP + MARGIN + FRONT;
        return start.driveConstant(x, 30.0, 180).label("to the lane")
                .driveConstant(x, 108.0, 180).label("the lane").allowUnderHive()
                .driveConstant(40.0, 120.0, 180).label("out");
    }

    private static List<Issue> laneRule(List<Issue> issues) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : issues) {
            if (i.rule == Rule.HIVE_LANE) {
                out.add(i);
            }
        }
        return out;
    }

    /**
     * Situation (2026-12-18 hardening): a lane leg square to the lane (180 deg, no turn) on a route with no tip at all. Expected: no
     * HIVE_LANE ERROR (only the WARN for the opponent spill zones' x range, if it reaches it).
     */
    @Test
    public void aSquareLaneLegWithNoTipHasNoLaneError() {
        List<Issue> l = laneRule(validate(squareLaneRoute(AutoRoute.builder("square").start(30.0, FRONT, -90))));
        assertEquals(l.toString(), 0, count(l, Rule.HIVE_LANE, Severity.ERROR));
    }

    /**
     * Situation: the square lane leg after our own tipping volley from the anchor start, once its POLLEN are down (the drive to the
     * lane takes longer than GameRules.TIP_FALL_WINDOW_SEC). Expected: no HIVE_LANE ERROR for our tip.
     */
    @Test
    public void aLaneLegAfterOurOwnTipHasFallenIsNoError() {
        AutoRoute.Builder b = AutoRoute.builder("own").start(SelfTipRoutes.ANCHOR_START.x, SelfTipRoutes.ANCHOR_START.y,
                SelfTipRoutes.ANCHOR_START.headingDegrees()).shootUp(4);
        AutoRoute r = squareLaneRoute(b).build();
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo lane = a.step(3);
        assertTrue(lane.step instanceof Step.Drive && ((Step.Drive) lane.step).allowsUnderHive());
        for (RouteAnalysis.TipEvent tip : a.tipEvents()) {
            assertTrue("premise: the lane leg starts after the fall", lane.startSec >= TipRules.fallEndSec(tip));
        }
        List<Issue> l = laneRule(validate(squareLaneRoute(AutoRoute.builder("own").start(SelfTipRoutes.ANCHOR_START.x,
                SelfTipRoutes.ANCHOR_START.y, SelfTipRoutes.ANCHOR_START.headingDegrees()).shootUp(4))));
        assertEquals(l.toString(), 0, count(l, Rule.HIVE_LANE, Severity.ERROR));
    }

    /**
     * Situation: a partner-tips-first route that waits for the tip at the lane's start, then drives the square lane leg at once. Expected:
     * a HIVE_LANE ERROR: the lane lies in both of our cells' spill zones and the partner's POLLEN may still fall
     * (GameRules.TIP_FALL_WINDOW_SEC after the tip is confirmed).
     */
    @Test
    public void aLaneLegRightAfterThePartnersTipIsSeenIsAnError() {
        double x = STUB_TIP + MARGIN + FRONT;
        AutoRoute.Builder b = AutoRoute.builder("partner_wait").partnerTipsFirst().start(30.0, FRONT, -90)
                .driveConstant(x, 30.0, 180).label("to the lane")
                .waitForTip(20.0)
                .driveConstant(x, 108.0, 180).label("the lane").allowUnderHive()
                .driveConstant(40.0, 120.0, 180).label("out");
        List<Issue> l = laneRule(validate(b));
        assertEquals(l.toString(), 1, count(l, Rule.HIVE_LANE, Severity.ERROR));
        for (Issue i : l) {
            if (i.severity == Severity.ERROR) {
                assertTrue(i.message, i.message.contains("before the partner's tip is confirmed and its POLLEN are down"));
            }
        }
    }

    /**
     * Situation: a partner-tips-first route whose square lane leg comes before any WAIT_FOR_TIP. Expected: a HIVE_LANE ERROR: the robot
     * cannot know the partner's tip (and its falling POLLEN) is over.
     */
    @Test
    public void aLaneLegBeforeThePartnersTipIsConfirmedIsAnError() {
        AutoRoute.Builder b = AutoRoute.builder("partner").partnerTipsFirst().start(30.0, FRONT, -90);
        List<Issue> l = laneRule(validate(squareLaneRoute(b)));
        assertTrue(l.toString(), count(l, Rule.HIVE_LANE, Severity.ERROR) >= 1);
        boolean named = false;
        for (Issue i : l) {
            named |= i.severity == Severity.ERROR && i.message.contains("WAIT_FOR_TIP");
        }
        assertTrue(l.toString(), named);
    }

    /**
     * Situation: the lane leg with the robot's red-side edge exactly 3.0 in from the leg stubs, then 0.1 in closer, then 0.1 in farther.
     * Expected: exactly at the margin is fine, 0.1 in closer is a HIVE ERROR that quotes the lane and its margin, 0.1 in farther is fine.
     */
    @Test
    public void theLaneNeedsItsMarginOnTheLeftAndTheTouchingAndCloserIsCaught() {
        assertEquals(0, count(validate(laneRoute(LIMIT_X, true)), Rule.HIVE_KEEPOUT, Severity.ERROR));
        assertEquals(0, count(validate(laneRoute(LIMIT_X + 0.1, true)), Rule.HIVE_KEEPOUT, Severity.ERROR));
        List<Issue> close = validate(laneRoute(LIMIT_X - 0.1, true));
        assertEquals(close.toString(), 1, count(close, Rule.HIVE_KEEPOUT, Severity.ERROR));
        for (Issue i : close) {
            if (i.rule == Rule.HIVE_KEEPOUT) {
                assertTrue(i.message, i.message.contains("foot bars or leg stubs") && i.message.contains("the lane is"));
            }
        }
        assertTrue(LIMIT_X > 60.0 && LIMIT_X < FieldGeometry.CENTER_IN);
    }

    /** Situation: a leg across a foot bar (x = 45) and one inside it (x = 53). Expected: both are HIVE ERRORs even with the flag. */
    @Test
    public void theFlagNeverLetsARobotOverAFootBarOrIntoALeg() {
        for (double x : new double[] {45.0, 53.0}) {
            List<Issue> l = validate(laneRoute(x, true));
            assertTrue("x = " + x + ": " + l, count(l, Rule.HIVE_KEEPOUT, Severity.ERROR) >= 1);
        }
    }

    /** Situation: the flag on the lane leg only. Expected: unflagged legs before or after it that enter the footprint are ERRORs. */
    @Test
    public void theFlagIsOnlyForTheLegItIsOn() {
        // the approach leg to (64, 60) enters the keep-out by itself
        AutoRoute.Builder b = AutoRoute.builder("x").start(58.0, FRONT, -90)
                .driveConstant(64.0, 60.0, -90).label("too far in")
                .driveConstant(64.0, 105.0, -90).label("the lane").allowUnderHive();
        List<Issue> l = validate(b);
        boolean firstLegFlagged = false;
        for (Issue i : l) {
            firstLegFlagged |= i.rule == Rule.HIVE_KEEPOUT && i.severity == Severity.ERROR && i.stepIndex == 1;
        }
        assertTrue("the leg without the flag keeps out of the footprint: " + l, firstLegFlagged);
        // the same lane leg followed by one that runs back through the frame
        AutoRoute.Builder c = laneRoute(64.0, true).driveConstant(58.0, 40.0, -90).label("back through");
        List<Issue> m = validate(c);
        boolean backFlagged = false;
        for (Issue i : m) {
            backFlagged |= i.rule == Rule.HIVE_KEEPOUT && i.severity == Severity.ERROR && i.stepIndex == 4;
        }
        assertTrue(m.toString(), backFlagged);
    }

    /**
     * Situation (user, 2026-12-05): a drive under the HIVE (a) long before the partner's tip at 12 s, (b) while its POLLEN fall
     * (12 to 13 s), (c) just after they are on the floor. Expected: being under the HIVE is no finding by itself; only (b) is a G409
     * ERROR, because the robot is in the spill zone while the POLLEN fall.
     */
    @Test
    public void underTheHiveOnlyTheFallingPollenMatter() {
        assertEquals(0, count(validate(underDuringTip(0.0)), Rule.SPILL_G409, Severity.ERROR));
        List<Issue> falling = validate(underDuringTip(11.5));
        assertTrue(falling.toString(), count(falling, Rule.SPILL_G409, Severity.ERROR) >= 1);
        assertTrue(falling.toString(), falling.toString().contains("while its POLLEN fall"));
        double tip = BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC;
        assertEquals(0, count(validate(underDuringTip(tip + GameRules.TIP_FALL_WINDOW_SEC + 0.1)), Rule.SPILL_G409, Severity.ERROR));
    }

    /** Waits {@code waitSec} at the audience-wall start, then drives up the lane under the HIVE (partner tip at the default time). */
    private static AutoRoute.Builder underDuringTip(double waitSec) {
        AutoRoute.Builder b = AutoRoute.builder("x").start(58.0, FRONT, -90).partnerTipsFirst();
        if (waitSec > 0.0) {
            b = b.waitSeconds(waitSec);
        }
        return b.driveConstant(64.0, 38.0, -90).driveConstant(64.0, 105.0, -90).allowUnderHive().driveConstant(58.0, 122.0, -90);
    }

    /**
     * Situation: the flag through the builder and the half turn.
     * Expected: false by default, true after {@code allowUnderHive()}, kept by copies and for BLUE, refused on a non-DRIVE.
     */
    @Test
    public void theFlagIsPartOfTheStepAndSurvivesCopiesAndTheHalfTurn() {
        AutoRoute plain = AutoRoute.builder("x").start(58.0, FRONT, -90).driveConstant(64.0, 38.0, -90).build();
        assertFalse(((Step.Drive) plain.step(1)).allowsUnderHive());
        assertFalse(plain.step(1).describe(), plain.step(1).describe().contains("HIVE"));
        AutoRoute flagged = AutoRoute.builder("x").start(58.0, FRONT, -90).driveConstant(64.0, 38.0, -90).allowUnderHive().via(60.0, 20.0)
                .speed(0.5).label("lane").wallContact().note("because").build();
        Step.Drive drive = (Step.Drive) flagged.step(1);
        assertTrue(drive.allowsUnderHive());
        assertEquals("because", drive.note());
        assertTrue(drive.describe(), drive.describe().contains("may go under the HIVE"));
        assertTrue(((Step.Drive) flagged.forAlliance(Alliance.BLUE).step(1)).allowsUnderHive());
        assertTrue(((Step.Drive) flagged.forAlliance(Alliance.BLUE).forAlliance(Alliance.RED).step(1)).allowsUnderHive());
        assertTrue(((Step.Drive) drive.withNote("other")).allowsUnderHive());
        assertFalse(drive.withAllowUnderHive(false).allowsUnderHive());
        try {
            AutoRoute.builder("x").start(58.0, FRONT, -90).waitSeconds(1).allowUnderHive();
            fail("only a DRIVE can go under the HIVE");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("DRIVE"));
        }
    }

    /**
     * Situation: from the audience start to a pose beyond the HIVE, through the lane vs around the frame.
     * Expected: the lane is about 20 in and a fifth of a second or more shorter (the robot holds its 4 pre-loads and backs, so every leg
     * stops gently either way); both pass the HIVE check. Prints numbers for docs/AUTOS.md.
     */
    @Test
    public void theLaneIsAboutTwentyInchesShorterThanGoingAround() {
        AutoRoute.Builder lane = AutoRoute.builder("lane").start(58.0, FRONT, -90)
                .driveConstant(64.0, 38.0, -90).driveConstant(64.0, 105.0, -90).allowUnderHive().driveConstant(58.0, 125.0, -90);
        AutoRoute.Builder around = AutoRoute.builder("around").start(58.0, FRONT, -90)
                .driveConstant(28.0, 45.0, -90).driveConstant(28.0, 105.0, -90).driveConstant(58.0, 125.0, -90);
        AutoRoute laneRoute = lane.build();
        AutoRoute aroundRoute = around.build();
        assertEquals(0, count(RouteValidator.check(laneRoute), Rule.HIVE_KEEPOUT, Severity.ERROR));
        assertEquals(0, count(RouteValidator.check(aroundRoute), Rule.HIVE_KEEPOUT, Severity.ERROR));
        double laneIn = length(laneRoute);
        double aroundIn = length(aroundRoute);
        double laneSec = laneRoute.estimatedSeconds();
        double aroundSec = aroundRoute.estimatedSeconds();
        System.out.println(String.format(Locale.ROOT, "LANE vs AROUND from the audience start to a pose beyond the HIVE: lane %.1f in (%.1f s), around %.1f in (%.1f s): "
                + "%.1f in and %.1f s saved", laneIn, laneSec, aroundIn, aroundSec, aroundIn - laneIn, aroundSec - laneSec));
        assertTrue("the lane saves " + (aroundIn - laneIn) + " in", aroundIn - laneIn > 15.0 && aroundIn - laneIn < 30.0);
        assertTrue("and time: " + (aroundSec - laneSec) + " s", aroundSec - laneSec > 0.2);
    }

    private static double length(AutoRoute route) {
        double sum = 0.0;
        for (RouteAnalysis.StepInfo info : route.analyze().steps()) {
            if (info.path != null) {
                sum += info.path.length();
            }
        }
        return sum;
    }

    /** Situation: driving up the lane without the flag at every x across the footprint. Expected: a HIVE ERROR for every crossing x. */
    @Test
    public void withoutTheFlagNoXAcrossTheFrameIsAllowed() {
        for (double x = 20.0; x <= 70.0; x += 2.5) {
            List<Issue> l = RouteValidator.check(AutoRoute.builder("x").start(x, FRONT, -90).driveConstant(x, 105.0, -90).build());
            boolean through = x > 34.0;  // x <= 34.13 passes on the red-wall side (edge 3.0 in clear)
            assertEquals("x = " + x + ": " + l, through, count(l, Rule.HIVE_KEEPOUT, Severity.ERROR) >= 1);
        }
    }
}
