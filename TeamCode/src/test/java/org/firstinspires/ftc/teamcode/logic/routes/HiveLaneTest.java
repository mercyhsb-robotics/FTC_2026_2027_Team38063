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
        return b.driveConstant(58.0, 120.0, -90).label("out");
    }

    /** Situation: lane leg at x = 64 with and without the flag. Expected: no flag = HIVE ERROR on step 3; flag = only UNDER_HIVE WARN. */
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
        assertEquals(on.toString(), 1, count(on, Rule.UNDER_HIVE, Severity.WARN));
        assertEquals("nothing else is wrong with it", 1, on.size());
        Issue warn = on.get(0);
        assertEquals(2, warn.stepIndex);
        assertTrue(warn.message, warn.message.contains("could still tip") && warn.message.contains("WAIT_FOR_TIP"));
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
     * Situation: HIVE at rest or not: (a) SHOOT before the lane, (b) WAIT_FOR_TIP before it, (c) like (b) plus a SHOOT, (d) no wait.
     * Expected: (a) and (d) WARN; (b) does not (tip confirmed); (c) WARNs again (a volley can tip it).
     */
    @Test
    public void onlyAConfirmedRestingHiveIsSafeToDriveUnder() {
        // (a) shoot at the cell first: the volley is what tips the HIVE
        List<Issue> a = validate(AutoRoute.builder("x").start(58.0, FRONT, -90).shootUp(58.0, FRONT, -90, 4)
                .driveConstant(64.0, 38.0, -90).driveConstant(64.0, 105.0, -90).allowUnderHive().driveConstant(58.0, 120.0, -90));
        assertEquals(a.toString(), 1, count(a, Rule.UNDER_HIVE, Severity.WARN));
        // (b) the partner tips it, the camera confirms it, then we drive under it
        AutoRoute.Builder partner = AutoRoute.builder("x").start(58.0, FRONT, -90).partnerTipsFirst().waitForTip(20.0)
                .waitSeconds(GameRules.TIP_SPILL_CLEAR_SEC)
                .driveConstant(64.0, 38.0, -90).driveConstant(64.0, 105.0, -90).allowUnderHive().driveConstant(58.0, 120.0, -90);
        List<Issue> b = validate(partner);
        assertEquals(b.toString(), 0, count(b, Rule.UNDER_HIVE, Severity.WARN));
        // (c) a volley between the wait and the lane makes the HIVE able to tip again
        AutoRoute.Builder volley = AutoRoute.builder("x").start(58.0, FRONT, -90).partnerTipsFirst().waitForTip(20.0)
                .shootUp(58.0, FRONT, -90, 4).waitSeconds(GameRules.TIP_SPILL_CLEAR_SEC)
                .driveConstant(64.0, 38.0, -90).driveConstant(64.0, 105.0, -90).allowUnderHive().driveConstant(58.0, 120.0, -90);
        List<Issue> c = validate(volley);
        assertEquals(c.toString(), 1, count(c, Rule.UNDER_HIVE, Severity.WARN));
        // (d) no wait and a lane leg that does not reach the frame: nothing to warn about
        List<Issue> d = validate(AutoRoute.builder("x").start(58.0, FRONT, -90).driveConstant(64.0, 38.0, -90).allowUnderHive());
        assertEquals(d.toString(), 0, count(d, Rule.UNDER_HIVE, Severity.WARN));
    }

    /** Situation: a flagged leg under the HIVE, partner tip assumed at 12 s. Expected: the WARN says the tip is assumed during the move. */
    @Test
    public void aTipDuringTheMoveIsNamedInTheWarning() {
        // the robot waits 6 s, then drives; the lane leg runs from about 7 to 13 s, which includes the assumed partner tip at 12 s
        AutoRoute.Builder b = AutoRoute.builder("x").start(58.0, FRONT, -90).partnerTipsFirst().waitSeconds(6.0)
                .driveConstant(64.0, 38.0, -90).driveConstant(64.0, 105.0, -90).allowUnderHive().speed(0.3);
        List<Issue> l = validate(b);
        boolean named = false;
        for (Issue i : l) {
            named |= i.rule == Rule.UNDER_HIVE && i.message.contains("tip is assumed at 12.0 s, during this move");
        }
        assertTrue(l.toString(), named);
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
     * Expected: the lane is about 20 in and half a second shorter; both pass the HIVE check. Prints numbers for docs/AUTOS.md.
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
        assertTrue("and time: " + (aroundSec - laneSec) + " s", aroundSec - laneSec > 0.3);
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
