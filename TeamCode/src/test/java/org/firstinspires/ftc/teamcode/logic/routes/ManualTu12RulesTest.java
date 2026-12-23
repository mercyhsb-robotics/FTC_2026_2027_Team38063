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

/** G407 needs an empty robot at a FLOWER collect, and G409 counts the OPPONENT's HIVE too (a WARN). */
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

    /** A FLOWER holds 4 and the shovel takes them all: coming with the pre-loads is one G407 ERROR, both alliances. */
    @Test
    public void aFlowerCollectWhileHoldingPollenIsAG407Error() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = AutoRoute.builder("full_collect").start(35, FRONT, -90).intakeFlower(2.634, 47.281, 4).build().forAlliance(al);
            List<Issue> e = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.ERROR);
            assertEquals(al + ": " + e, 1, e.size());
            RouteAnalysis.StepInfo step = r.analyze().step(e.get(0).stepIndex);
            assertEquals(IntakeSource.FLOWER, ((Step.Intake) step.step).source());
            assertEquals(GameRules.POLLEN_CAPACITY, step.pollenBefore);
            assertTrue(e.get(0).message, e.get(0).message.contains("Come empty"));
        }
    }

    /** Route 1 collects the rear FLOWER only when it still fits the 30 s; that collect alone gets the no-tip WARN. */
    @Test
    public void aFlowerCollectAfterTheVolleyHasOnlyTheNoTipG407Warn() {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park");
        int collects = 0;
        for (Step step : r.steps()) {
            if (step instanceof Step.Intake && ((Step.Intake) step).source() == IntakeSource.FLOWER) {
                collects++;
            }
        }
        List<Issue> all = RouteValidator.check(r);
        List<Issue> w = of(all, Rule.CAPACITY_G407, Severity.WARN);
        assertEquals(w.toString(), collects - 1, w.size());      // the first collect comes before the camera-gated volley
        assertTrue(all.toString(), of(all, Rule.CAPACITY_G407, Severity.ERROR).isEmpty());
        for (Issue i : w) {
            assertTrue(i.message, i.message.startsWith("if the tip is never confirmed"));
        }
    }

    /** Route 2 skips its volley with no partner tip, so it skips the collect too: one G407 WARN. */
    @Test
    public void theNoTipPlanSkipsTheFlowerCollectWithAG407Warn() {
        AutoRoute r = RouteCatalog.byId("partner_shoot_flower_park");
        List<Issue> w = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.WARN);
        assertEquals(w.toString(), 1, w.size());
        assertTrue(w.get(0).message, w.get(0).message.startsWith("if the tip is never confirmed"));
    }

    /** Waiting 3 in inside the opponent HIVE's rear spill zone, (61, 106), is a G409 WARN (not an ERROR); (52, 106) is clear. */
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
