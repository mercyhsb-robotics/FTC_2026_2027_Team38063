package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.List;
import java.util.Locale;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests the planner and the lane under the HIVE ({@code AutoShoot.ALLOW_UNDER_HIVE}). Flag off (default): the route goes AROUND the whole
 * HIVE (G409 / G417). Flag on: only the feet are solid, so the lane between them is open (about 20 in shorter).
 */
public class PlannerLaneTest {
    private final FieldModel field = new FieldModel();
    private final ShotTable table = ShotTable.fromConstants();

    private ScoringPlanner planner(boolean allowUnderHive) {
        ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(table);
        cfg.allowUnderHive = allowUnderHive;
        return new ScoringPlanner(field, cfg);
    }

    private static Pose2 c1() {
        return new Pose2(BioBuzzConstants.Field.RED_HIVE_AXIS_X_IN + 0.076, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -Math.PI / 2.0);
    }

    /** Smallest gap over the planned route between the robot's rectangle and the exact HIVE solid, in inches. */
    private double smallestGapToTheSolid(Pose2 start, ScoringPlanner.Solution s) {
        HeadingProfile profile = HeadingProfile.build(start, s.waypoints, s.pose.heading, s.turnHoldIn, s.turnSettleIn);
        HiveSolid solid = field.hiveSolid();
        double worst = Double.POSITIVE_INFINITY;
        for (double d = 0.0; d <= profile.length() + 1e-9; d += 0.25) {
            worst = Math.min(worst, solid.signedGap(Footprint.of(profile.poseAt(Math.min(d, profile.length())))));
        }
        return worst;
    }

    /** Smallest gap over the route between the robot rectangle and the HIVE footprint box (in; negative = inside the box). */
    private double smallestGapToTheFrame(Pose2 start, ScoringPlanner.Solution s) {
        HeadingProfile profile = HeadingProfile.build(start, s.waypoints, s.pose.heading, s.turnHoldIn, s.turnSettleIn);
        double worst = Double.POSITIVE_INFINITY;
        for (double d = 0.0; d <= profile.length() + 1e-9; d += 0.25) {
            worst = Math.min(worst, Footprint.of(profile.poseAt(Math.min(d, profile.length()))).signedGap(field.hiveFrame()));
        }
        return worst;
    }

    /**
     * Situation: flag off (default), from the C1 start on the audience side to the red REAR cell.
     * Expected: a good route that keeps the margin (extra clearance beyond the robot's size) from the whole HIVE footprint.
     */
    @Test
    public void byDefaultThePlannerGoesAroundTheWholeFrame() {
        assertFalse("the lane is off by default", BioBuzzConstants.AutoShoot.ALLOW_UNDER_HIVE);
        assertFalse(ScoringPlanner.Config.fromConstants(table).allowUnderHive);
        ScoringPlanner.Solution s = planner(false).solve(c1(), field.cell(Alliance.RED, Side.REAR));
        assertTrue(s.toString(), s.ok());
        assertTrue("goes around the frame: " + smallestGapToTheFrame(c1(), s), smallestGapToTheFrame(c1(), s) >= BioBuzzConstants.AutoShoot.KEEPOUT_MARGIN_IN - 0.06);
    }

    /**
     * Situation: flag on, same trip.
     * Expected: a good route more than 10 in shorter that passes between the foot bars and keeps the margin from the exact solid.
     */
    @Test
    public void withTheFlagTheRouteGoesThroughTheLaneAndIsShorter() {
        Pose2 start = c1();
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        ScoringPlanner.Solution around = planner(false).solve(start, rear);
        ScoringPlanner.Solution lane = planner(true).solve(start, rear);
        assertTrue(around.toString(), around.ok());
        assertTrue(lane.toString(), lane.ok());
        System.out.println(String.format(Locale.ROOT, "PLANNER lane vs around (C1 start to the red REAR cell): lane %.1f in, around %.1f in, saves %.1f in",
                lane.travelIn, around.travelIn, around.travelIn - lane.travelIn));
        assertTrue("saves " + (around.travelIn - lane.travelIn) + " in", around.travelIn - lane.travelIn > 10.0);
        assertTrue("through the footprint box", smallestGapToTheFrame(start, lane) < 0.0);
        assertTrue("with the margin to the solid: " + smallestGapToTheSolid(start, lane),
                smallestGapToTheSolid(start, lane) >= BioBuzzConstants.AutoShoot.KEEPOUT_MARGIN_IN - 0.06);
        assertEquals(90.0, lane.pose.headingDegrees(), 30.0);
        assertTrue(lane.pose.y > field.hiveFrame().maxY);
    }

    /**
     * Situation: flag on, trip from C1 to the AUDIENCE cell (near side, does not cross the HIVE).
     * Expected: the same route as with the flag off.
     */
    @Test
    public void aTripThatDoesNotCrossTheHiveIsUnchangedByTheFlag() {
        Pose2 start = c1();
        CellSpec audience = field.cell(Alliance.RED, Side.AUDIENCE);
        ScoringPlanner.Solution off = planner(false).solve(start, audience);
        ScoringPlanner.Solution on = planner(true).solve(start, audience);
        assertTrue(off.ok() && on.ok());
        assertEquals(off.pose.x, on.pose.x, 1e-9);
        assertEquals(off.pose.y, on.pose.y, 1e-9);
        assertEquals(off.travelIn, on.travelIn, 1e-9);
    }

    /**
     * Situation: 60 random seeded starts on the audience side of the red half (y 12 to 40), flag on, rear cell.
     * Expected: every route keeps the margin from the exact solid; a solution exists whenever one does with the flag off.
     */
    @Test
    public void randomStartsKeepTheMarginFromTheSolidAndNeverLoseASolution() {
        Random rng = new Random(2027);
        ScoringPlanner on = planner(true);
        ScoringPlanner off = planner(false);
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        int solved = 0;
        for (int i = 0; i < 60; i++) {
            Pose2 start = new Pose2(12.0 + rng.nextDouble() * 50.0, 12.0 + rng.nextDouble() * 28.0, (rng.nextDouble() - 0.5) * 2.0 * Math.PI);
            ScoringPlanner.Solution without = off.solve(start, rear);
            ScoringPlanner.Solution with = on.solve(start, rear);
            if (without.ok()) {
                assertTrue("a solution with the flag whenever there is one without: " + start, with.ok());
            }
            if (with.ok()) {
                solved++;
                assertNotNull(with.waypoints);
                assertTrue("start " + start + ": gap to the solid " + smallestGapToTheSolid(start, with),
                        smallestGapToTheSolid(start, with) >= BioBuzzConstants.AutoShoot.KEEPOUT_MARGIN_IN - 0.06);
            }
        }
        assertTrue("solved " + solved, solved > 30);
    }

    /**
     * Situation: flag on, may a robot STAND in the middle of the lane, and on a foot bar?
     * Expected: the lane is free, a foot bar is not; with the flag off the lane is solid too.
     */
    @Test
    public void standingInTheLaneIsFreeOnlyWithTheFlag() {
        Pose2 inLane = new Pose2(BioBuzzConstants.Field.CENTER_IN, BioBuzzConstants.Field.CENTER_IN, Math.PI / 2.0);
        Pose2 onBar = new Pose2(BioBuzzConstants.Field.CENTER_IN - 22.0, BioBuzzConstants.Field.CENTER_IN, Math.PI / 2.0);
        assertTrue(planner(true).standingPoseFree(inLane));
        assertFalse(planner(true).standingPoseFree(onBar));
        assertFalse(planner(false).standingPoseFree(inLane));
        assertFalse(planner(false).standingPoseFree(onBar));
    }

    /**
     * Situation: {@link RouteSweep} gets the exact solid; a robot drives up the lane, another up a line through the left foot bar.
     * Expected: the first is safe, the second is a violation that names a solid.
     */
    @Test
    public void theRouteCheckJudgesPolygonsByTheirTrueShape() {
        RouteSweep.Settings settings = RouteSweep.Settings.fromConstants();
        RouteSweep sweep = new RouteSweep(field.fieldRect(), BioBuzzConstants.AutoShoot.WALL_CLEARANCE_IN, field.flowerKeepOuts(), field.hardPolygons(),
                BioBuzzConstants.AutoShoot.KEEPOUT_MARGIN_IN, RobotShape.fromConstants(), settings);
        double x = BioBuzzConstants.Field.CENTER_IN;
        List<double[]> up = new java.util.ArrayList<double[]>();
        up.add(new double[] {x, 110.0});
        assertNull(sweep.check(HeadingProfile.build(new Pose2(x, 30.0, Math.PI / 2.0), up, Math.PI / 2.0)));
        List<double[]> bar = new java.util.ArrayList<double[]>();
        bar.add(new double[] {BioBuzzConstants.Field.CENTER_IN - 22.0, 110.0});
        RouteSweep.Violation v = sweep.check(HeadingProfile.build(new Pose2(BioBuzzConstants.Field.CENTER_IN - 22.0, 30.0, Math.PI / 2.0), bar, Math.PI / 2.0));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("solid"));
    }

}
