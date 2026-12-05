package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests two checks added after the TU12 manual review: G407 counts a FLOWER release while holding 4 (herding may be CONTROL of a 5th),
 * and G409 counts the OPPONENT's HIVE too (a hold inside its spill zone is a WARN, since their tip time is unknown).
 */
public class ManualTu12RulesTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    private static List<Issue> of(List<Issue> all, Rule rule, Severity severity) {
        List<Issue> out = new ArrayList<>();
        for (Issue i : all) {
            if (i.rule == rule && i.severity == severity) {
                out.add(i);
            }
        }
        return out;
    }

    /**
     * Situation: route 36 releases its first FLOWER holding all 4 pre-loads; with no tip seen it also holds 4 at the second release.
     * Expected: two G407 WARNs: the first on plan, the second for the no-tip case; both alliances.
     */
    @Test
    public void aFlowerReleaseWhileHolding4IsAG407Warn() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(PartnerTeamRoutes.WATER_BEARS).forAlliance(al);
            List<Issue> w = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.WARN);
            assertEquals(al + ": " + w, 2, w.size());
            assertTrue(w.get(1).message, w.get(1).message.startsWith("if the tip is never confirmed"));
            RouteAnalysis.StepInfo step = r.analyze().step(w.get(0).stepIndex);
            assertTrue(step.step instanceof Step.Intake);
            assertEquals(IntakeSource.FLOWER, ((Step.Intake) step.step).source());
            assertEquals(GameRules.POLLEN_CAPACITY, step.pollenBefore);
            assertTrue(w.get(0).message, w.get(0).message.contains("CONTROL of 5"));
        }
    }

    /** Situation: route 9 fires all 4 before its FLOWER release. Expected: no G407 finding. */
    @Test
    public void aFlowerReleaseAfterTheVolleyHasNoG407Finding() {
        AutoRoute r = RouteCatalog.byId("self_flower_release_park");
        assertTrue(of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.WARN).isEmpty());
    }

    /**
     * Situation: route 29 skips its volley if the partner's tip is never seen, so it releases the FLOWER still holding 4.
     * Expected: one G407 WARN that names the no-tip case.
     */
    @Test
    public void theNoTipPlanFlowerReleaseWhileHolding4IsAG407Warn() {
        AutoRoute r = RouteCatalog.byId("partner_shoot_flower_park");
        List<Issue> w = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.WARN);
        assertEquals(w.toString(), 1, w.size());
        assertTrue(w.get(0).message, w.get(0).message.startsWith("if the tip is never confirmed"));
    }

    /**
     * Situation: a robot waits at (61, 106), 3 in inside the opponent HIVE's rear spill zone, and then at (52, 106), clear of it.
     * Expected: one G409 WARN (not an ERROR) for the first, none for the second.
     */
    @Test
    public void aHoldInsideTheOpponentSpillZoneIsAWarn() {
        List<Issue> inside = RouteValidator.check(AutoRoute.builder("x").start(58, FRONT, -90)
                .driveConstant(30, 14.8, -90).driveReverseTangent(30, 106).driveConstant(61, 106, 90).waitSeconds(1.0).build());
        List<Issue> w = of(inside, Rule.SPILL_G409, Severity.WARN);
        assertFalse(inside.toString(), w.isEmpty());
        assertTrue(w.get(0).message, w.get(0).message.contains("OPPONENT"));
        assertTrue(of(inside, Rule.SPILL_G409, Severity.ERROR).isEmpty());

        List<Issue> clear = RouteValidator.check(AutoRoute.builder("x").start(58, FRONT, -90)
                .driveConstant(30, 14.8, -90).driveReverseTangent(30, 106).driveConstant(52, 106, 90).waitSeconds(1.0).build());
        assertTrue(clear.toString(), of(clear, Rule.SPILL_G409, Severity.WARN).isEmpty());
    }
}
