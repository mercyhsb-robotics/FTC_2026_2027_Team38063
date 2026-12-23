package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;

/** The GARDEN SWEEP reaches the alliance wall with wrong odometry; no trip to a FLOWER the robot has no room for. */
public class GardenSweepWallSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC + 1.0;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** Gap (in) from the wedge tips to the alliance wall. */
    private static double gap(RouteWorld w, Alliance a) {
        double toWall = a == Alliance.RED ? w.pose().x : FieldGeometry.SIZE_IN - w.pose().x;
        return toWall - BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    }

    /** Odometry x 2 in off either way: the tips touch the wall through both waits, the odometry is right after it, all 4 taken. */
    @Test
    public void theSweepReachesTheAllianceWallWithWrongOdometry() {
        for (String id : new String[] {SelfTipRoutes.GARDEN_SIDE_BANK_PARK, PartnerTipRoutes.B6_GARDEN_SIDE_TIP_PARK}) {
            for (Alliance a : Alliance.values()) {
                for (double error : new double[] {-2.0, -1.0, 0.0, 1.0, 2.0}) {
                    String what = id + "/" + a + ", odometry x off by " + error + " in";
                    RouteWorld w = new RouteWorld(RouteCatalog.byId(id).forAlliance(a).analyze());
                    w.partnerTipAt = w.plan.partnerTipSec();
                    int waits = 0;
                    boolean waited = false;
                    boolean offsetIn = false;
                    double errorAfter = Double.NaN;
                    while (w.t < LIMIT && !w.executor.finished()) {
                        w.tick();
                        RouteExecutor.Phase ph = w.lastOut.status.phase;
                        if (!offsetIn && ph == RouteExecutor.Phase.INTAKE_APPROACH) {
                            offsetIn = true;
                            w.odometryOffset(error, 0.0);
                        }
                        boolean waiting = ph == RouteExecutor.Phase.INTAKE_WIGGLE && w.lastOut.drive.kind == DriveCommand.Kind.HOLD;
                        if (waiting) {
                            assertEquals(what + ": the wedge tips on the wall at " + w.t + " s", 0.0, gap(w, a), 0.1);
                        }
                        waits += waiting && !waited ? 1 : 0;
                        waited = waiting;
                        if (ph == RouteExecutor.Phase.INTAKE_RETREAT && Double.isNaN(errorAfter)) {
                            errorAfter = w.odometryErrorX();
                        }
                    }
                    assertEquals(what + ": waits at the wall", 1 + BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT, waits);
                    assertEquals(what + ": the odometry x is right after the wall", 0.0, errorAfter, 0.1);
                    assertEquals(what + ": took the 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
                    w.assertCleanEnd(what);
                }
            }
        }
    }

    /** Routes 4 and 7 with no tip still hold 4: no trip to the FLOWER, straight to the zone, no volley. */
    @Test
    public void withNoTipTheRobotDoesNotDriveToAFlowerItCannotTake() {
        for (String id : new String[] {PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK, PartnerTeamRoutes.WATER_BEARS}) {
            for (Alliance a : Alliance.values()) {
                String what = id + "/" + a + ", no tip";
                RouteWorld w = new RouteWorld(RouteCatalog.byId(id).forAlliance(a).analyze());
                w.partnerTipAt = Double.POSITIVE_INFINITY;
                boolean toFlower = false;
                while (w.t < LIMIT && !w.executor.finished()) {
                    w.tick();
                    toFlower |= w.executor.tipFailed && w.lastOut.status.line().contains("FLOWER");
                }
                assertTrue(what + ": no move to a FLOWER", !toFlower);
                assertEquals(what + ": no volley", 0, w.shotTimes.size());
                w.assertCleanEnd(what);
            }
        }
    }
}
