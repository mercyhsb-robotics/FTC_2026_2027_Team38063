package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link Angles} (wrap an angle, shortest turn) and {@link Pose2} (robot pose, robot frame to field frame).
 * Angles are in radians; heading 0 = field +x, positive = counter-clockwise.
 */
public class AnglesAndPoseTest {
    /** Allowed rounding error when comparing decimals (exact maths, so very tight). */
    private static final double EPS = 1e-9;

    /**
     * Situation: angles outside the normal range (270 deg, 370 deg, 4 pi), plus +pi and -pi.
     * Expected: each lands in (-pi, pi]; -pi becomes +pi.
     */
    @Test
    public void normalizeMapsIntoSignedRangeWithPlusPiIncluded() {
        assertEquals(Math.PI, Angles.normalize(Math.PI), EPS);
        assertEquals(Math.PI, Angles.normalize(-Math.PI), EPS);
        assertEquals(Math.toRadians(-90), Angles.normalize(Math.toRadians(270)), EPS);
        assertEquals(Math.toRadians(10), Angles.normalize(Math.toRadians(370)), EPS);
        assertEquals(0.0, Angles.normalize(4 * Math.PI), EPS);
    }

    /**
     * Situation: headings either side of the +/-180 deg seam (179, -179) and the 0/360 line (350, 10), plus equal headings.
     * Expected: the SHORT way round (+2, -2, +20, -20 deg), never the long way (358 deg); equal headings give 0.
     */
    @Test
    public void errorIsShortestSignedTurnAcrossTheSeam() {
        assertEquals(Math.toRadians(2), Angles.error(Math.toRadians(179), Math.toRadians(-179)), EPS);
        assertEquals(Math.toRadians(-2), Angles.error(Math.toRadians(-179), Math.toRadians(179)), EPS);
        assertEquals(Math.toRadians(20), Angles.error(Math.toRadians(350), Math.toRadians(10)), EPS);
        assertEquals(Math.toRadians(-20), Angles.error(Math.toRadians(10), Math.toRadians(350)), EPS);
        assertEquals(0.0, Angles.error(1.0, 1.0), EPS);
    }

    /**
     * Situation: headings -90 and +90 deg.
     * Expected: the opposite heading is half a turn away. The shooter fires out the BACK, so the front points the other way.
     */
    @Test
    public void oppositeFlipsHalfATurn() {
        assertEquals(Math.toRadians(90), Angles.opposite(Math.toRadians(-90)), EPS);
        assertEquals(Math.toRadians(-90), Angles.opposite(Math.toRadians(90)), EPS);
    }

    /** Situation: a pose built with heading 270 deg. Expected: the stored heading is -90 deg, inside (-pi, pi]. */
    @Test
    public void poseNormalizesItsHeading() {
        Pose2 p = Pose2.ofDegrees(35, 9.2, 270);
        // Only floating-point rounding is allowed.
        assertEquals(-90.0, p.headingDegrees(), 1e-9);
        assertTrue(p.heading > -Math.PI && p.heading <= Math.PI);
    }

    /**
     * Situation: a robot at field (10, 20) facing +90 deg (toward field +y).
     * Expected: 5 in ahead is field (10, 25), 5 in to its left is (5, 20); converting back returns forward and left.
     */
    @Test
    public void robotFrameTransformsFollowTheLeftHandRule() {
        // Heading +90 deg: forward is field +y, left is field -x.
        Pose2 p = Pose2.ofDegrees(10, 20, 90);
        assertEquals(10.0, p.fieldX(5, 0), EPS);
        assertEquals(25.0, p.fieldY(5, 0), EPS);
        assertEquals(5.0, p.fieldX(0, 5), EPS);
        assertEquals(20.0, p.fieldY(0, 5), EPS);
        // Round trip returns the start.
        double fx = p.fieldX(-8.9, 3.0);
        double fy = p.fieldY(-8.9, 3.0);
        assertEquals(-8.9, p.forwardOf(fx, fy), EPS);
        assertEquals(3.0, p.leftOf(fx, fy), EPS);
    }

    /**
     * Situation: robot at the B1 start pose facing the audience wall, and a point 8.9 in behind its center (rear shooter ball exit).
     * Expected: the point is at field (35, 18.1), toward the HIVE.
     */
    @Test
    public void rearShooterAtNegativeForwardEndsUpOnTheHiveSideForTheTeamStartPose() {
        // B1 start pose: (35, 9.2) facing -90 deg (intake toward the audience wall). Behind the center is +y, toward the HIVE.
        Pose2 start = Pose2.ofDegrees(35, 9.2, -90);
        // Only floating-point rounding is allowed.
        assertEquals(35.0, start.fieldX(-8.9, 0), 1e-9);
        assertEquals(18.1, start.fieldY(-8.9, 0), 1e-9);
    }
}
