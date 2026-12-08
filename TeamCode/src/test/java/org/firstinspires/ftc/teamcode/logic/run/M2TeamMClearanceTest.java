package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * M^2 drives past TEAM M without a crash (user, 2026-12-05). Team M's robot is an 18 x 18 in box: in front of the rear FLOWER from
 * 13.5 s to the end of AUTO, and on its way in (up the corridor, from the side wall's side) from 8.0 to 14.5 s. Our outline keeps
 * TEAM_M_CLEARANCE_IN (3 in) from it: on the plans (on time, after a give-up, latest tip) and on every tick of the real
 * {@link RouteExecutor} on the simulated robot (with its lag on turns), both alliances. Since 2026-12-07 M^2 shoots 2 by the rear wall
 * where it starts and creeps to the hold (Auto.M2_CREEP_SPEED_FRACTION, gentle stop); TimingTunablesBuildTest checks the creep's whole
 * Kinetic range.
 */
public class M2TeamMClearanceTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double NEED = PartnerTeamRoutes.TEAM_M_CLEARANCE_IN;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static AutoRoute m2(Alliance a) {
        return RouteCatalog.byId(PartnerTeamRoutes.M2).forAlliance(a);
    }

    /** Situation: Team M's box. Expected: 18 x 18 in, centered on the rear FLOWER, its front on the FLOWER plate's edge. */
    @Test
    public void teamMsBoxStandsInFrontOfTheRearFlower() {
        Rect spot = PartnerTeamRoutes.TEAM_M_SPOT;
        assertEquals(18.0, spot.maxX - spot.minX, 1e-9);
        assertEquals(18.0, spot.maxY - spot.minY, 1e-9);
        assertEquals(FieldGeometry.FLOWER_CENTERS_IN[1][0], (spot.minX + spot.maxX) / 2.0, 1e-9);
        assertEquals(FieldGeometry.SIZE_IN - FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN, spot.maxY, 1e-9);
        // its way in stays left of the HIVE frame's side and reaches up to its spot
        assertTrue(PartnerTeamRoutes.TEAM_M_WAY.maxX < spot.minX + PartnerTeamRoutes.TEAM_M_ROBOT_IN);
        assertEquals(spot.maxY, PartnerTeamRoutes.TEAM_M_WAY.maxY, 1e-9);
    }

    /** Situation: the three M^2 plans, both alliances. Expected: our outline never comes closer than 3 in to Team M. */
    @Test
    public void everyPlanKeeps3InchesFromTeamM() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = m2(a);
            RouteAnalysis plan = r.analyze();
            PartnerTeamRoutes.TeamMGap onPlan = PartnerTeamRoutes.teamMGap(plan);
            PartnerTeamRoutes.TeamMGap giveUp = PartnerTeamRoutes.teamMGap(plan.giveUpPlan());
            PartnerTeamRoutes.TeamMGap late = PartnerTeamRoutes.teamMGap(RouteAnalysis.ofWithPartnerTipAt(r, PartnerTeamRoutes.quotedLatestTip(plan)));
            System.out.println("M2 TEAM M PLAN " + a + ": on plan " + onPlan + "; give-up " + giveUp + "; latest tip " + late);
            for (PartnerTeamRoutes.TeamMGap g : new PartnerTeamRoutes.TeamMGap[] {onPlan, giveUp, late}) {
                assertTrue(a + ": " + g, g.gapIn >= NEED - 1e-9);
            }
            PartnerTeamRoutes.TeamMGap all = PartnerTeamRoutes.teamMGapOfAllPlans(r);
            assertTrue(a + ": " + all, all.gapIn >= NEED - 1e-9);
        }
    }

    /** One simulated run: the closest our outline came to Team M on any tick, to the end of AUTO. */
    private static PartnerTeamRoutes.TeamMGap simulate(AutoRoute r, double tipAt, double startDelaySec) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.partnerTipAt = tipAt;
        boolean blue = r.alliance() == Alliance.BLUE;
        PartnerTeamRoutes.TeamMGap best = null;
        while (w.t < LIMIT) {
            w.frozen = w.t < startDelaySec;
            w.tick();
            PartnerTeamRoutes.TeamMGap g = PartnerTeamRoutes.teamMGapAt(w.t, w.pose(), blue);
            best = best == null ? g : best.min(g);
        }
        return best;
    }

    /**
     * Situation: the real runner on the simulated robot, both alliances: tip on time, at the latest time the text promises, at the real
     * latest, never, and on time with a robot that starts 0.5 s late. Expected: no tick comes closer than 3 in to Team M.
     */
    @Test
    public void everySimulatedTickKeeps3InchesFromTeamM() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = m2(a);
            double onTime = r.partnerTipSec();
            double latest = PartnerTeamRoutes.quotedLatestTip(r.analyze());
            double limit = r.analyze().latestPartnerTipSec();
            double[][] runs = {{onTime, 0.0}, {latest, 0.0}, {limit, 0.0}, {Double.POSITIVE_INFINITY, 0.0}, {onTime, 0.5}};
            for (double[] run : runs) {
                PartnerTeamRoutes.TeamMGap g = simulate(r, run[0], run[1]);
                String what = a + " tip " + run[0] + ", start +" + run[1] + " s";
                System.out.println("M2 TEAM M SIM " + what + ": " + g);
                assertTrue(what + ": " + g, g.gapIn >= NEED - 1e-9);
            }
        }
    }
}
