package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;

/**
 * The park's wall gap (user, 2026-12-18): every route parks with the robot ParkPoses.WALL_GAP_IN (2.0 in) off the alliance wall, the
 * team routes too (WATER BEARS, M&Ms, M^2, M&Ms FIRST), facing the wall or side-on; LEAVE still needs 1.5 in (QA21).
 */
public class ParkGapTest {

    /** Situation: the gap and the derived park poses. Expected: 2.0 in, more than LEAVE needs; each pose puts its near edge there. */
    @Test
    public void thePosesAreDerivedFromTheGap() {
        assertEquals(2.0, ParkPoses.WALL_GAP_IN, 1e-9);
        assertTrue(ParkPoses.WALL_GAP_IN > AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN);
        assertEquals(ParkPoses.WALL_GAP_IN, ParkPoses.LOW_FACING_WALL.x - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 1e-9);
        assertEquals(ParkPoses.WALL_GAP_IN, ParkPoses.LOW_FACING_FIELD.x - BioBuzzConstants.Robot.REAR_EXTENT_IN, 1e-9);
        assertEquals(ParkPoses.WALL_GAP_IN, ParkPoses.SIDE_ON_X - BioBuzzConstants.Robot.LEFT_EXTENT_IN, 1e-9);
    }

    /** Situation: every route of the menu, both alliances, and both park ends of the general routes. Expected: parked 2.0 in off the wall. */
    @Test
    public void everyRouteParksTwoInchesOffTheWall() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance al : Alliance.values()) {
                RouteAnalysis a = r.forAlliance(al).analyze();
                assertTrue(r.id() + " " + al + " parks", a.park() && a.leave());
                assertEquals(r.id() + " " + al + ": gap to the " + a.endNearestWall(), ParkPoses.WALL_GAP_IN, a.endWallGapIn(), 0.05);
            }
        }
        for (ParkSide side : ParkSide.values()) {
            for (AutoRoute r : SelfTipRoutes.routes(side)) {
                assertEquals(r.id() + " " + side, ParkPoses.WALL_GAP_IN, r.analyze().endWallGapIn(), 0.05);
            }
        }
    }
}
