package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.HidePoses;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;

/**
 * Every HIDE route (it ends in a corner), both alliances, run by the real {@link RouteExecutor} on the simulated robot: it stops
 * at least LEAVE_WALL_MARGIN_IN off every wall (touching a wall at the end of AUTO loses LEAVE), and the routes that end a long
 * drive into the corner above the zone (4, 10, 12, 14-30 and 34; user 2026-12-05: route 12 stopped too close) keep their extra
 * room. The report prints every route's gaps.
 */
public class HideCornerWallGapSimTest {
    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** Smallest gap (in) from the outline to any wall. */
    private static double wallGap(Rect b) {
        return Math.min(Math.min(b.minX, FieldGeometry.SIZE_IN - b.maxX), Math.min(b.minY, FieldGeometry.SIZE_IN - b.maxY));
    }

    /** Every hide with a long drive into the corner above the zone: all but route 32 (a short drive) and route 7 (the GARDEN corner). */
    private static boolean longLeg(String id) {
        return !id.equals(RouteCatalog.RED_LEAVE_HIDE) && !id.equals(SelfTipRoutes.GARDEN_CARRY_HIDE);
    }

    /** Situation: the routes the user saw too close to the walls. Expected: they count as long drives (the bigger gap is checked). */
    @Test
    public void theLongDriveHidesIncludeRoute12() {
        assertTrue(longLeg(SelfTipRoutes.REAR_BANK_HIDE));
        assertTrue(longLeg(SelfTipRoutes.ANCHOR_SHOOT_HIDE));
        assertTrue(longLeg(SelfTipRoutes.LEAVE_HIDE));
    }

    @Test
    public void everyHideRouteStopsOffTheWalls() {
        double need = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN;
        List<String> bad = new ArrayList<String>();
        StringBuilder report = new StringBuilder();
        for (AutoRoute base : RouteCatalog.all()) {
            if (!base.id().endsWith("_hide")) {
                continue;
            }
            for (Alliance a : Alliance.values()) {
                AutoRoute r = base.forAlliance(a);
                RouteWorld w = new RouteWorld(r.analyze());
                w.partnerTipAt = r.partnerTipSec();
                int lastDrive = r.steps().size() - 1;
                double minGap = Double.POSITIVE_INFINITY;
                while (w.t < GameRules.AUTO_DURATION_SEC + 1.0 && !w.executor.finished()) {
                    w.tick();
                    if (w.executor.stepIndex() >= lastDrive) {
                        minGap = Math.min(minGap, wallGap(Footprint.of(w.pose()).bounds()));
                    }
                }
                double endGap = wallGap(Footprint.of(w.pose()).bounds());
                minGap = Math.min(minGap, endGap);
                report.append(String.format(Locale.ROOT, "%s %s: end gap %.2f in, smallest on the last leg %.2f in%n", r.id(), a, endGap, minGap));
                double needHere = longLeg(base.id()) ? Math.min(HidePoses.LONG_LEG_RED_WALL_GAP_IN, HidePoses.LONG_LEG_REAR_WALL_GAP_IN) - 0.5 : need;
                if (endGap < needHere) {
                    bad.add(String.format(Locale.ROOT, "%s %s stops %.2f in from a wall (needs %.1f)", r.id(), a, endGap, needHere));
                }
            }
        }
        System.out.print(report);
        assertTrue(String.join("\n", bad), bad.isEmpty());
    }
}
