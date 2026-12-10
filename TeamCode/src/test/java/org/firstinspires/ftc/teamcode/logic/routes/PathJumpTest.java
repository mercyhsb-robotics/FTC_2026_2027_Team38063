package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.junit.Test;

/**
 * Tests legs whose heading JUMPS (a large turn in no distance): a {@code via()} point past the target (a cusp), or a leg that drives
 * through the point it faces. The validator must report an ERROR, not crash with a StackOverflowError.
 */
public class PathJumpTest {
    private static List<Issue> check(AutoRoute r) {
        return RouteValidator.check(r);
    }

    private static boolean hasPathShapeError(List<Issue> issues, int stepIndex) {
        for (Issue i : issues) {
            if (i.rule == Rule.PATH_SHAPE && i.isError() && i.stepIndex == stepIndex) {
                return true;
            }
        }
        return false;
    }

    /** Situation: a forward-tangent leg whose via point is past its target. Expected: a path-shape ERROR on that step, no crash. */
    @Test
    public void aCuspInAForwardTangentLegIsReportedNotACrash() {
        AutoRoute r = AutoRoute.builder("cusp").start(BioBuzzConstants.Robot.FRONT_EXTENT_IN, 100, 180).driveTangent(30, 100).via(60, 100).build();
        List<Issue> issues = check(r);
        assertTrue(issues.toString(), hasPathShapeError(issues, 1));
    }

    /** Situation: the same cusp in a reverse-tangent leg. Expected: the same ERROR, no crash. */
    @Test
    public void aCuspInAReverseTangentLegIsReportedNotACrash() {
        AutoRoute r = AutoRoute.builder("cusp_reverse").start(30, 30, 0).driveReverseTangent(20, 30).via(60, 30).build();
        List<Issue> issues = check(r);
        assertTrue(issues.toString(), hasPathShapeError(issues, 1));
    }

    /** Situation: a leg facing a point and driving through it. Expected: the same ERROR, no crash (the bearing flips 180 degrees). */
    @Test
    public void aLegThroughItsOwnFacingPointIsReportedNotACrash() {
        AutoRoute r = AutoRoute.builder("through_point").start(20, 100, 0).driveFacing(40, 100, 30, 100).build();
        List<Issue> issues = check(r);
        assertTrue(issues.toString(), hasPathShapeError(issues, 1));
    }

    /** Situation: the same cusp through the full report and the placement check. Expected: both return with the ERROR. */
    @Test
    public void theFullReportAlsoReturns() {
        AutoRoute r = AutoRoute.builder("cusp").start(BioBuzzConstants.Robot.FRONT_EXTENT_IN, 100, 180).driveTangent(30, 100).via(60, 100).build();
        List<Issue> issues = new RouteValidator().validate(r);
        assertTrue(issues.toString(), hasPathShapeError(issues, 1));
        assertTrue(StartRobustness.check(r).nominalErrors.size() > 0);
    }

    /** Situation: sharp but smooth turns and a straight leg. Expected: NOT a jump (a 180 degree hairpin over a few inches is a curve). */
    @Test
    public void sharpButSmoothCurvesAndStraightLegsAreNotJumps() {
        AutoRoute straight = AutoRoute.builder("straight").start(30, 30, 90).driveConstant(30, 60, 90).build();
        assertFalse(check(straight).toString(), hasPathShapeError(check(straight), 1));
        AutoRoute hairpin = AutoRoute.builder("hairpin").start(20, 40, 0).driveTangent(20, 50).via(32, 40).via(32, 50).build();
        assertFalse(check(hairpin).toString(), hasPathShapeError(check(hairpin), 1));
        AutoRoute turning = AutoRoute.builder("turning").start(30, 30, 0).driveLinear(20, 40, 180).build();
        assertFalse(check(turning).toString(), hasPathShapeError(check(turning), 1));
    }

    /**
     * Situation: a motion whose travel bound can never be proven.
     * Expected: the sweep stops at the cut limit and says it could not prove the gap.
     */
    @Test
    public void theSweepStopsAtTheLimitOfCutsAndSaysItCouldNotProveTheGap() {
        Sweep.Motion jumpy = new Sweep.Motion() {
            @Override
            public Pose2 poseAt(double u) {
                return new Pose2(70.0, 70.0, 0.0);
            }

            @Override
            public double travel(double u0, double u1) {
                return 41.0;                       // a jump: the bound does not shrink with the gap
            }

            @Override
            public double arc(double u) {
                return u;
            }
        };
        Sweep.Depth nearAnObstacle = pose -> -1.0;  // clear by 1 in, but the bound says it may be 20 in deep
        Sweep.Result result = new Sweep.Result();
        Sweep.run(jumpy, Arrays.asList(0.0, 10.0), nearAnObstacle, true, 1, result);
        assertTrue("could not be proven", result.unprovable);
        assertEquals("not reported as a collision: nothing was found there", 0, result.count);
        assertTrue(AutoPlanning.Checker.SWEEP_MAX_CUTS >= 20);
    }
}
