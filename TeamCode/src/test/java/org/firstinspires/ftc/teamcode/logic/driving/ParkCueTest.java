package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/** Tests {@link ParkCue}: the TeleOp "PARK: leave in X s" line and its one rumble. */
public class ParkCueTest {
    private static final TimingModel TIMING = new TimingModel();
    private static final double SETTLE = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;

    private static ParkAssist assist(Alliance alliance) {
        return assist(alliance, ParkAssist.Config.fromConstants());
    }

    private static ParkAssist assist(Alliance alliance, ParkAssist.Config cfg) {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        return new ParkAssist(alliance, field, planner, cfg);
    }

    /** A red robot on open floor near the field middle, south of the HIVE (in, deg). */
    private static final Pose2 ROBOT = Pose2.ofDegrees(40, 40, 90);

    /** The shipped settings: end game from 100 s, a 120 s TeleOp, lead 2 s, settle 0.3 s. */
    @Test
    public void theShippedNumbers() {
        assertEquals(100.0, BioBuzzConstants.Light.END_GAME_FROM_SEC, 1e-9);
        assertEquals(120.0, GameRules.TELEOP_DURATION_SEC, 1e-9);
        assertEquals(2.0, AutoAimSettings.Park.PARK_CUE_LEAD_SEC, 1e-9);
        assertEquals(0.3, AutoAimSettings.Park.PARK_CUE_SETTLE_SEC, 1e-9);
    }

    /** Nothing before 100 s; from 100 s "leave in X s" with X = 120 - t - drive - 2; one rumble when X reaches 0, never again. */
    @Test
    public void nothingBeforeTheEndGameThenOneCueAtTheBoundary() {
        ParkAssist a = assist(Alliance.RED);
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        assertEquals("", cue.update(99.9, ROBOT, a, false));
        assertFalse(cue.rumbleNow());

        String line = cue.update(100.0, ROBOT, a, false);
        double drive = cue.driveSec();
        assertTrue("a road was found", drive > 0.0);
        double leaveAt = 120.0 - drive - 2.0;          // s after PLAY
        assertTrue("there is time left at 100 s", leaveAt > 100.0);
        assertTrue(line, line.startsWith("PARK: leave in "));
        assertEquals(leaveAt - 100.0, cue.leaveInSec(100.0), 1e-9);
        assertFalse(cue.rumbleNow());

        cue.update(leaveAt - 0.01, ROBOT, a, false);
        assertFalse("not yet", cue.rumbleNow());
        line = cue.update(leaveAt + 1e-6, ROBOT, a, false);
        assertTrue("the cue at 0", cue.rumbleNow());
        assertTrue(line, line.startsWith("PARK: leave NOW"));
        cue.update(leaveAt + 0.5, ROBOT, a, false);
        assertFalse("only one rumble", cue.rumbleNow());
        cue.update(leaveAt + 5.0, ROBOT, a, false);
        assertFalse("only one rumble", cue.rumbleNow());
    }

    /** The end game with no field pose: a line that says so, no rumble. */
    @Test
    public void noPoseNoTime() {
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        String line = cue.update(119.0, null, assist(Alliance.RED), false);
        assertTrue(line, line.contains("needs position"));
        assertFalse(cue.rumbleNow());
    }

    /**
     * The time over the road's waypoints is never shorter than one straight move to the spot; somewhere the road bends and it is longer.
     */
    @Test
    public void theWaypointTimeIsNeverShorterThanTheStraightLine() {
        double settle = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
        int bends = 0;
        for (Alliance alliance : Alliance.values()) {
            ParkAssist a = assist(alliance);
            for (int x = 12; x <= 132; x += 24) {
                for (int y = 12; y <= 132; y += 24) {
                    for (int h = 0; h < 360; h += 90) {
                        Pose2 robot = Pose2.ofDegrees(x, y, h);
                        ParkAssist.Plan plan = a.choose(robot);
                        if (plan == null) {
                            continue;
                        }
                        double road = ParkCue.driveSeconds(robot, plan, TIMING, settle);
                        double straight = TIMING.moveSeconds(robot, plan.pose) + settle;
                        assertTrue(robot + ": " + road + " s < " + straight + " s", road >= straight - 1e-9);
                        if (plan.waypoints.size() >= 2 && road > straight + 1e-6) {
                            bends++;
                        }
                    }
                }
            }
        }
        assertTrue("some road bends", bends > 0);
    }

    /** The small move re-times the same road from the new pose (no new search); the big one searches a new road. */
    @Test
    public void theRoadIsSearchedAgainOnlyAfterABigMove() {
        ParkAssist a = assist(Alliance.RED);
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        double settle = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
        ParkAssist.Plan first = a.choose(ROBOT);
        cue.update(100.0, ROBOT, a, false);
        Pose2 small = new Pose2(ROBOT.x + 6.0, ROBOT.y, ROBOT.heading);
        cue.update(100.1, small, a, false);
        assertEquals(ParkCue.driveSeconds(small, first, TIMING, settle), cue.driveSec(), 1e-9);
        Pose2 big = new Pose2(ROBOT.x + 20.0, ROBOT.y, ROBOT.heading);
        cue.update(100.5, big, a, false);
        assertEquals("not again within 1 s", ParkCue.driveSeconds(big, first, TIMING, settle), cue.driveSec(), 1e-9);
        cue.update(101.0, big, a, false);
        assertEquals("a new road from here", ParkCue.driveSeconds(big, a.choose(big), TIMING, settle), cue.driveSec(), 1e-9);
    }

    /** Already on the park spot: about the settle time only. */
    @Test
    public void alreadyParkedIsJustTheSettle() {
        ParkAssist a = assist(Alliance.RED);
        ParkAssist.Plan plan = a.choose(ROBOT);
        assertNotNull(plan);
        Pose2 spot = plan.pose;
        ParkAssist.Plan here = a.choose(spot);
        assertNotNull(here);
        assertEquals(AutoAimSettings.Park.PARK_CUE_SETTLE_SEC, ParkCue.driveSeconds(spot, here, TIMING, AutoAimSettings.Park.PARK_CUE_SETTLE_SEC), 1e-6);
    }

    /**
     * Parked by hand in the LOADING ZONE (no button held) at 110 s, still there at 118 s: "in the LOADING ZONE, stay" and never a rumble.
     */
    @Test
    public void alreadyParkedGetsNoLeaveNowAndNoRumble() {
        ParkAssist a = assist(Alliance.RED, ParkAssist.Config.fromConstants());
        ParkAssist.Plan plan = a.choose(ROBOT);
        assertNotNull(plan);
        Pose2 parked = plan.pose;
        assertTrue("the spot is deep in the zone", a.overlapIn(parked) >= AutoAimSettings.Park.MIN_OVERLAP_IN);
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        for (double t = 110.0; t <= 119.9; t += 0.05) {
            String line = cue.update(t, parked, a, false);
            assertFalse("no rumble at " + t + " s: " + line, cue.rumbleNow());
            assertTrue(line, line.contains("stay"));
        }
    }

    /**
     * A road found at 100 s: no new road search while busy, but the last road is timed from where the robot is now (it was frozen before).
     */
    @Test
    public void whileBusyTheLastRoadIsTimedFromHere() {
        ParkAssist a = assist(Alliance.RED, ParkAssist.Config.fromConstants());
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        ParkAssist.Plan first = a.choose(ROBOT);
        cue.update(100.0, ROBOT, a, false);
        Pose2 moved = new Pose2(ROBOT.x + 20.0, ROBOT.y, ROBOT.heading);
        String line = cue.update(102.0, moved, a, true);
        assertEquals("same road, timed from here", ParkCue.driveSeconds(moved, first, TIMING, SETTLE), cue.driveSec(), 1e-9);
        assertTrue(line, line.startsWith("PARK: leave in "));
        cue.update(102.1, moved, a, false);
        assertEquals("a new road once free", ParkCue.driveSeconds(moved, a.choose(moved), TIMING, SETTLE), cue.driveSec(), 1e-9);
    }

    /** RT held from before 100 s (busy) with a known field pose, no road found yet: the line blames the assist, not the field position. */
    @Test
    public void busyFromTheStartSaysSo() {
        ParkAssist a = assist(Alliance.RED, ParkAssist.Config.fromConstants());
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        String line = cue.update(105.0, ROBOT, a, true);
        assertTrue(line, line.contains("an assist is driving"));
        assertFalse(line, line.contains("needs position"));
        assertTrue(cue.update(105.0, null, a, true).contains("needs position"));
    }

    /** The same drive time within 0.05 s wherever both find a road, and a road wherever the full one does. */
    @Test
    public void theSmallerSearchGivesTheSameTime() {
        assertTrue(ParkCue.ROUTE_CHECKS < AutoAimSettings.Park.MAX_ROUTE_CHECKS);
        assertEquals(ParkCue.ROUTE_CHECKS, ParkCue.assistConfig().maxRouteChecks);
        for (Alliance alliance : Alliance.values()) {
            ParkAssist full = assist(alliance, ParkAssist.Config.fromConstants());
            ParkAssist small = assist(alliance, ParkCue.assistConfig());
            for (int x = 12; x <= 132; x += 24) {
                for (int y = 12; y <= 132; y += 24) {
                    for (int h = 0; h < 360; h += 90) {
                        Pose2 robot = Pose2.ofDegrees(x, y, h);
                        ParkAssist.Plan f = full.choose(robot);
                        if (f == null) {
                            continue;
                        }
                        ParkAssist.Plan s = small.choose(robot);
                        assertNotNull(alliance + " " + robot + ": no road with the smaller search", s);
                        assertEquals(alliance + " " + robot, ParkCue.driveSeconds(robot, f, TIMING, SETTLE),
                                ParkCue.driveSeconds(robot, s, TIMING, SETTLE), 0.05);
                    }
                }
            }
        }
    }
}
