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
 * drive up the whole side (4 and 34) keep their extra room. The report prints every route's gaps.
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

    /** Routes 4 and 34: the hide after the long drive up the side. */
    private static boolean longLeg(String id) {
        return id.equals(SelfTipRoutes.LEAVE_HIDE) || id.equals(SelfTipRoutes.ANCHOR_SHOOT_HIDE);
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
                double needHere = longLeg(base.id()) ? HidePoses.LONG_LEG_WALL_GAP_IN - 0.5 : need;
                if (endGap < needHere) {
                    bad.add(String.format(Locale.ROOT, "%s %s stops %.2f in from a wall (needs %.1f)", r.id(), a, endGap, needHere));
                }
            }
        }
        System.out.print(report);
        assertTrue(String.join("\n", bad), bad.isEmpty());
    }
}
