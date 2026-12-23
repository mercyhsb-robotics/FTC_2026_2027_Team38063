package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * Drives every general route built for the corner end of the LOADING ZONE (park side LEFT) with the real {@link RouteExecutor} on the
 * simulated robot (realistic drive), RED and BLUE: with the partner's tip at the assumed time, and for the partner routes also with a
 * late tip and no tip.
 */
public class ParkSideSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** Runs the route with the partner tip at {@code tipSec} (infinity = never) and checks the park at the corner end. */
    private static RouteWorld run(AutoRoute r, double tipSec, String what) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.realisticDrive = true;
        w.partnerTipAt = tipSec;
        w.runUntilFinished(LIMIT + 1.0);
        w.assertCleanEnd(what);
        Pose2 p = w.pose();
        // the corner end: farther from the field middle (in y) than the zone's middle is
        double zoneMiddle = (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN) / 2.0;
        double zoneMiddleOff = Math.abs(zoneMiddle - FieldGeometry.CENTER_IN);
        assertTrue(what + ": at the corner end, at " + p, Math.abs(p.y - FieldGeometry.CENTER_IN) > zoneMiddleOff);
        return w;
    }

    /** Every general route parked LEFT, the partner's tip (if any) at the assumed time: parked at the corner end. */
    @Test
    public void everyGeneralRouteParksAtTheCornerEnd() {
        for (AutoRoute planned : RouteCatalog.all()) {
            if (RouteCatalog.hasFixedPark(planned)) {
                continue;
            }
            AutoRoute left = RouteCatalog.withParkSide(planned, ParkSide.LEFT);
            for (Alliance a : Alliance.values()) {
                AutoRoute r = left.forAlliance(a);
                double tip = Double.isNaN(r.partnerTipSec()) ? Double.POSITIVE_INFINITY : r.partnerTipSec();
                run(r, tip, r.id() + " LEFT/" + a + ", tip at " + tip + " s");
            }
        }
    }

    /**
     * The partner routes parked LEFT with a late tip (12 s; partner_shoot_flower_park 11.5 s) and no tip; route partner_shoot_flower_park also with a very late tip (13 s).
     */
    @Test
    public void thePartnerRoutesParkAtTheCornerEndWithALateTipOrNone() {
        for (AutoRoute planned : RouteCatalog.all()) {
            if (RouteCatalog.hasFixedPark(planned) || Double.isNaN(planned.partnerTipSec())) {
                continue;
            }
            AutoRoute left = RouteCatalog.withParkSide(planned, ParkSide.LEFT);
            for (Alliance a : Alliance.values()) {
                AutoRoute r = left.forAlliance(a);
                double lateTip = r.id().equals(FlowerRoutes.PARTNER_FLOWER_PARK) ? 11.5 : 12.0;
                RouteWorld late = run(r, lateTip, r.id() + " LEFT/" + a + ", tip at " + lateTip + " s");
                if (r.id().equals(FlowerRoutes.PARTNER_FLOWER_PARK)) {
                    assertFalse(r.id() + " LEFT/" + a + ": a tip at 11.5 s still runs the full plan", late.executor.lateBranch);
                    assertEquals(r.id() + " LEFT/" + a + ": a tip at 11.5 s fires all 8", 2 * GameRules.FLOWER_POLLEN, late.shotTimes.size());
                    RouteWorld veryLate = run(r, 13.0, r.id() + " LEFT/" + a + ", tip at 13 s");
                    assertTrue(r.id() + " LEFT/" + a + ": a tip at 13 s takes the late branch", veryLate.executor.lateBranch);
                }
                RouteWorld none = run(r, Double.POSITIVE_INFINITY, r.id() + " LEFT/" + a + ", no tip");
                // no tip: no volley at the cell that comes up
                if (!r.hasGiveUpOnlySteps()) {
                    assertEquals(r.id() + " LEFT/" + a + ": no tip, no volley", 0, none.shotTimes.size());
                    continue;
                }
                // route 5 fires its no-tip volley instead, all of it at the cell UP from the start (AUDIENCE for RED, REAR for BLUE)
                assertEquals(r.id() + " LEFT/" + a + ": no tip, only the no-tip plan's volley", r.analyze().giveUpPlan().pollenShot(), none.shotTimes.size());
                assertTrue(r.id() + " LEFT/" + a + ": the no-tip volley fires", none.shotTimes.size() > 0);
                Side startUp = a == Alliance.RED ? Side.AUDIENCE : Side.REAR;
                for (Side s : none.shotSides) {
                    assertEquals(r.id() + " LEFT/" + a + ": no tip, every shot at the start UP cell", startUp, s);
                }
            }
        }
    }
}
