package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;

/** The odometry fault rules: a fault window, and a clean read for the start pose. */
public class RouteExecutorOdometryRulesTest {

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static boolean zeroPower(DriveCommand d) {
        return d.kind == DriveCommand.Kind.ROBOT && d.forward == 0.0 && d.strafe == 0.0 && d.turn == 0.0;
    }

    /** A loose Pinpoint cable fails every 3rd read (never 5 in a row): the route stops with zero power. */
    @Test
    public void aPinpointThatFailsEveryThirdReadStopsTheRoute() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteWorld w = new RouteWorld(r.analyze());
        w.badReadEvery = 3;
        w.runUntilFinished(GameRules.AUTO_DURATION_SEC + 1.0);
        assertTrue(w.executor.stoppedBy(), w.executor.stoppedBy().contains("of the last"));
        assertTrue("stopped early, at " + w.t, w.t < 1.5);
        assertTrue("zero power: " + w.lastOut.drive, zeroPower(w.lastOut.drive));
    }

    /** The only loop that shows the start pose is a bad read: it does not confirm the start pose. */
    @Test
    public void aBadReadDoesNotConfirmTheStartPose() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteExecutor ex = new RouteExecutor(r.analyze());
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = new Pose2(0, 0, 0);
        in.nowSec = 0.02;
        ex.update(in);                                  // START
        in.nowSec = 0.04;
        in.pose = r.startPose();
        in.odometryFault = "Pinpoint FAULT_BAD_READ";
        RouteExecutor.Outputs out = ex.update(in);
        assertTrue("still waiting, zero power: " + out.drive, zeroPower(out.drive));
        in.pose = new Pose2(0, 0, 0);                   // the next reads never show it
        for (int i = 3; i < 60; i++) {
            in.nowSec = i * 0.02;
            in.odometryFault = "";
            out = ex.update(in);
            assertTrue("zero power at " + in.nowSec + ": " + out.drive, zeroPower(out.drive));
        }
        assertTrue(ex.stoppedBy(), ex.stoppedBy().contains("never showed the start pose"));
        assertEquals(null, ex.poseForTeleOp());
    }

    /** The Pinpoint gyro was zeroed while the robot moved: the route stops with zero power within about 10 deg of turn. */
    @Test
    public void aPinpointHeadingThatDisagreesWithTheHubImuStopsTheRoute() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteExecutor ex = new RouteExecutor(r.analyze());
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = r.startPose();
        RouteExecutor.Outputs out = null;
        int i = 1;
        for (; i < 400 && ex.stoppedBy().isEmpty(); i++) {
            in.nowSec = i * 0.02;
            in.imuYawRad = 2.0 - Math.toRadians(15.0 * in.nowSec);
            out = ex.update(in);
        }
        assertTrue(ex.stoppedBy(), ex.stoppedBy().contains("hub IMU"));
        assertTrue("stopped after about 10 deg, at " + in.nowSec + " s", in.nowSec < 1.0);
        assertTrue("zero power: " + out.drive, zeroPower(out.drive));
        assertEquals(null, ex.poseForTeleOp());
    }

    /** Both gyros agree (the IMU has its own zero): no stop. */
    @Test
    public void agreeingGyrosDoNotStopTheRoute() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteExecutor ex = new RouteExecutor(r.analyze());
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = r.startPose();
        for (int i = 1; i < 200; i++) {
            in.nowSec = i * 0.02;
            in.imuYawRad = -1.0 + Math.toRadians(0.2 * Math.sin(i));
            ex.update(in);
        }
        assertEquals("", ex.stoppedBy().contains("hub IMU") ? ex.stoppedBy() : "");
    }

    /** One bad read in 10, the normal rate: the window rule does not stop the route. */
    @Test
    public void oneBadReadInTenDoesNotTripTheWindow() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteWorld w = new RouteWorld(r.analyze());
        w.badReadEvery = 10;
        w.runFor(10.0);
        assertFalse(w.executor.stoppedBy(), w.executor.stoppedBy().contains("of the last"));
    }
}
