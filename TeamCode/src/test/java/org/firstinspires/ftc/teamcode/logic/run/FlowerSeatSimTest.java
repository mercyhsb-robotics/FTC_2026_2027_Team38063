package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * Robot report (2026-12-09): every FLOWER auto could be slightly off, differently each run. Cause: the drive in counted as arrived up to
 * 4 in short (the loose arrival), and the wiggle's forward hold is gentle on purpose, so each run wiggled at another depth.
 * Now the runner seats the robot on the wiggle start with slow robot power (at most AutoPlanning.Run.FLOWER_SEAT_MAX_SEC) first.
 */
public class FlowerSeatSimTest {
    /** Where the robot stands (in, along its front and sideways; deg) on the first wiggle loop, from the wiggle start. */
    private static double[] errorAtWiggleStart(Alliance a, double seatSec) {
        AutoRoute r = RouteCatalog.byId(FlowerRoutes.FLOWER_RELEASE_PARK).forAlliance(a);
        RouteAnalysis plan = r.analyze();
        FlowerPress press = null;
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.FLOWER) {
                press = info.press;
                break;
            }
        }
        assertTrue("test premise: the route releases a FLOWER", press != null);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.flowerStartTolIn = 3.0;          // the drive in may stop 3 in short, like the loose arrival on the robot
        cfg.flowerSeatMaxSec = seatSec;
        RouteWorld w = new RouteWorld(plan, cfg);
        while (w.t < 31.0 && !w.executor.finished()) {
            w.tick();
            if (w.lastOut.status.phase == RouteExecutor.Phase.FLOWER_WIGGLE) {
                Pose2 p = w.pose();
                return new double[] {Math.abs(p.forwardOf(press.start.x, press.start.y)), Math.abs(p.leftOf(press.start.x, press.start.y)),
                        Math.toDegrees(Angles.distance(p.heading, press.start.heading))};
            }
        }
        throw new AssertionError("the wiggle never started: " + w.phases);
    }

    /**
     * Situation: route 8 (FLOWER release), RED and BLUE, the drive in allowed to end 3 in short.
     * Expected: with the seating the wiggle starts on its start pose (within the wiggle tolerance and a little sim lag); without it
     * (seat 0 s, the old runner) it starts farther off, so the test really checks the seating.
     */
    @Test
    public void theWiggleStartsOnItsStartPoseEvenIfTheDriveInStoppedShort() {
        double tol = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
        for (Alliance a : Alliance.values()) {
            double[] seated = errorAtWiggleStart(a, 1.0);
            assertTrue(a + ": ahead " + seated[0] + " in", seated[0] <= tol + 0.3);
            assertTrue(a + ": sideways " + seated[1] + " in", seated[1] <= tol + 0.3);
            assertTrue(a + ": heading " + seated[2] + " deg", seated[2] <= BioBuzzConstants.Auto.FLOWER_WIGGLE_HEADING_TOLERANCE_DEG + 1.0);
            double[] old = errorAtWiggleStart(a, 0.0);
            assertTrue(a + ": without the seating it starts farther off (" + old[0] + " / " + old[1] + " in), or this test checks nothing",
                    Math.max(old[0], old[1]) > Math.max(seated[0], seated[1]));
        }
    }
}
