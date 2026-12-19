package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.ShovelClearance;

/**
 * The wall guard in AUTO (user 2026-12-19, Shovel.WALL_GUARD_MARGIN_IN), on the simulated robot with the real {@link RouteExecutor}:
 * after the red-wall FLOWER collect the shovel stays down (here 2 s, Kinetic's longest Shovel.AUTO_STOW_DELAY_SEC) while the next
 * drive heads diagonally for the red wall, close enough that the extended shovel would reach it.
 */
public class ShovelWallGuardSimTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double[] FLOWER = FieldGeometry.FLOWER_CENTERS_IN[0];

    @After
    public void cleanUp() {
        BioBuzzConstants.Shovel.VERSION = BioBuzzConstants.Shovel.Version.CURRENT;
        PoseStore.clear();
    }

    /**
     * Situation: CURRENT and V2 shovel, RED and BLUE: shoot the 4 pre-loads, collect the red-wall FLOWER, back clear, then drive to
     * (12, 80) facing the wall (the front ends 3.4 in off it, the extended shovel would be 0.4 to 0.6 in past it) with the shovel held
     * down 2 s. Expected: the plan swings the shovel in on the way (no stow first); the guard stows it early and logs "shovel stowed
     * early: ..."; from the back-out on, neither the out shovel nor its swing in ever reaches a wall, the HIVE or a FLOWER.
     */
    @Test
    public void aStayDownTowardTheWallIsStowedEarlyBeforeTheShovelCanReachIt() {
        for (BioBuzzConstants.Shovel.Version v : BioBuzzConstants.Shovel.Version.values()) {
            BioBuzzConstants.Shovel.VERSION = v;
            for (Alliance a : Alliance.values()) {
                String what = v + "/" + a;
                AutoRoute route = AutoRoute.builder("guard").start(35, FRONT, -90).shootUp(4).waitSeconds(5)
                        .intakeFlower(FLOWER[0], FLOWER[1], 4).driveConstant(12.0, 80.0, 180.0).build().forAlliance(a);
                RouteAnalysis plan = route.analyze();
                assertFalse(what + ": swings in on the way", plan.step(3).collect.stowFirst);
                RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
                cfg.shovelStowDelaySec = 2.0;
                RouteWorld w = new RouteWorld(plan, cfg);
                w.realisticDrive = true;
                double stowSec = BioBuzzConstants.Shovel.extendSec();
                double lastOutSec = Double.NaN;
                boolean collected = false;
                double least = Double.POSITIVE_INFINITY;
                while (w.t < GameRules.AUTO_DURATION_SEC + 1.0 && !w.executor.finished()) {
                    w.tick();
                    boolean atFlower = w.executor.phase().name().startsWith("FLOWER_");
                    if (w.lastOut.shovelOut) {
                        lastOutSec = w.t;
                    }
                    collected |= atFlower && w.lastOut.shovelOut;
                    if (collected && !atFlower && w.t - lastOutSec <= stowSec + 1e-9) {
                        least = Math.min(least, ShovelClearance.nearest(plan.field(), w.pose(), -1).gapIn);
                    }
                }
                String early = null;
                for (RouteExecutor.Event e : w.executor.events()) {
                    if (e.text.startsWith("shovel stowed early: ")) {
                        assertTrue(what + ": logged once", early == null);
                        early = e.text;
                    }
                }
                assertTrue(what + ": the guard stowed the shovel early", early != null);
                assertTrue(what + ": " + early + "; the shovel never reached anything after the collect, least gap " + least, least > 0.0);
            }
        }
    }
}
