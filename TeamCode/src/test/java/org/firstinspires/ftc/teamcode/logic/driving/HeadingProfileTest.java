package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Pins which way the robot faces along a route ({@link HeadingProfile}), used by {@code PedroDrive} and {@code RouteSweep}.
 * Vertex = a route corner (start or kept waypoint). Heading in rad, 0 = +x, counter-clockwise positive. Seam = the +180/-180 deg jump.
 */
public class HeadingProfileTest {
    /** Allowed rounding error when comparing decimal numbers: one millionth. */
    private static final double EPS = 1e-6;

    private static List<double[]> route(double... xy) {
        List<double[]> out = new ArrayList<double[]>();
        for (int i = 0; i < xy.length; i += 2) {
            out.add(new double[]{xy[i], xy[i + 1]});
        }
        return out;
    }

    /**
     * Situation: start (0, 0) facing 0, waypoints (10, 0) and (30, 0), final heading 90 degrees.
     * Expected: corner headings 0, 30 and 90 degrees (the turn is proportional to distance).
     */
    @Test
    public void theTurnIsSpreadInProportionToTheDistanceDriven() {
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0), route(10, 0, 30, 0), Math.toRadians(90));
        assertEquals(3, p.vertexCount());
        assertEquals(0.0, Math.toDegrees(p.headingAtVertex(0)), EPS);
        assertEquals(30.0, Math.toDegrees(p.headingAtVertex(1)), EPS);
        assertEquals(90.0, Math.toDegrees(p.headingAtVertex(2)), EPS);
        assertEquals(30.0, p.length(), EPS);
        assertEquals(10.0, p.distanceAtVertex(1), EPS);
    }

    /**
     * Situation: two legs of very different length, 5 in then 45 in, and a 100 degree turn.
     * Expected: the heading at the middle corner is 10 degrees (the first leg is a tenth of the route), NOT 50 degrees.
     */
    @Test
    public void aShortFirstLegGetsOnlyItsShareOfTheTurnNotAnEqualShare() {
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0), route(5, 0, 50, 0), Math.toRadians(100));
        assertEquals(10.0, Math.toDegrees(p.headingAtVertex(1)), EPS);
        assertEquals(100.0, Math.toDegrees(p.headingAtVertex(2)), EPS);
    }

    /**
     * Situation: start heading 170, final heading -170 degrees (across the seam), a 40 in route.
     * Expected: a +20 degree turn (the short way, not 340); 180 degrees half way.
     */
    @Test
    public void theTurnTakesTheShortWayRoundAcrossTheSeam() {
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(0, 0, 170), route(40, 0), Math.toRadians(-170));
        assertEquals(20.0, Math.toDegrees(Angles.error(p.startHeading(), p.endHeading())), EPS);
        assertEquals(180.0, Math.abs(Math.toDegrees(p.headingAt(20.0))), EPS);
        // The other direction round the seam is a turn of -20 degrees.
        HeadingProfile q = HeadingProfile.build(Pose2.ofDegrees(0, 0, -170), route(40, 0), Math.toRadians(170));
        assertEquals(-20.0, Math.toDegrees(Angles.error(q.startHeading(), q.endHeading())), EPS);
    }

    /**
     * Situation: the original algorithm (copied below) on 300 random routes and headings, some with waypoints under the 0.5 in limit.
     * Expected: the same corners are kept and every corner has the same heading (to a millionth of a radian).
     */
    @Test
    public void matchesTheOriginalPedroDriveRuleOnRandomRoutes() {
        Random rng = new Random(5);
        for (int trial = 0; trial < 300; trial++) {
            Pose2 start = new Pose2(rng.nextDouble() * FieldGeometry.SIZE_IN, rng.nextDouble() * FieldGeometry.SIZE_IN, (rng.nextDouble() - 0.5) * 7.0);
            List<double[]> wps = new ArrayList<double[]>();
            double x = start.x;
            double y = start.y;
            int n = 1 + rng.nextInt(5);
            for (int i = 0; i < n; i++) {
                // Mix long legs and tiny legs (0 to 0.8 in) so the short-leg rule is exercised.
                double len = rng.nextBoolean() ? rng.nextDouble() * 60 : rng.nextDouble() * 0.8;
                double ang = rng.nextDouble() * 2 * Math.PI;
                x += len * Math.cos(ang);
                y += len * Math.sin(ang);
                wps.add(new double[]{x, y});
            }
            double endHeading = (rng.nextDouble() - 0.5) * 7.0;
            double[][] expected = originalRule(start, wps, endHeading); // rows: x, y, heading
            HeadingProfile p = HeadingProfile.build(start, wps, endHeading);
            if (expected == null) {
                assertTrue("trial " + trial, p.isEmpty());
                continue;
            }
            assertEquals("trial " + trial, expected.length, p.vertexCount());
            for (int i = 0; i < expected.length; i++) {
                assertEquals(expected[i][0], p.x(i), EPS);
                assertEquals(expected[i][1], p.y(i), EPS);
                assertEquals("trial " + trial + " corner " + i, expected[i][2], p.headingAtVertex(i), EPS);
            }
        }
    }

    /**
     * The original {@code PedroDrive.buildPath} rule: drop waypoints under the short-leg limit; heading grows with distance driven.
     * Returns {x, y, heading} per corner, or null if nothing was kept.
     */
    private static double[][] originalRule(Pose2 start, List<double[]> waypoints, double endHeading) {
        List<double[]> pts = new ArrayList<double[]>();
        pts.add(new double[]{start.x, start.y});
        for (double[] w : waypoints) {
            double[] last = pts.get(pts.size() - 1);
            if (Math.hypot(w[0] - last[0], w[1] - last[1]) >= 0.5) {
                pts.add(new double[]{w[0], w[1]});
            }
        }
        if (pts.size() < 2) {
            return null;
        }
        double total = 0.0;
        double[] cumulative = new double[pts.size()];
        for (int i = 1; i < pts.size(); i++) {
            total += Math.hypot(pts.get(i)[0] - pts.get(i - 1)[0], pts.get(i)[1] - pts.get(i - 1)[1]);
            cumulative[i] = total;
        }
        double turn = Angles.error(start.heading, endHeading);
        double[][] out = new double[pts.size()][];
        for (int i = 0; i < pts.size(); i++) {
            out[i] = new double[]{pts.get(i)[0], pts.get(i)[1], start.heading + turn * (cumulative[i] / total)};
        }
        return out;
    }

    /**
     * Situation: waypoints 0.3 in, 0.45 in and 0.6 in from the start along a line, then one 20 in away.
     * Expected: 0.3 and 0.45 in are dropped (limit 0.5 in), 0.6 in and exactly the limit are kept; distance is from the last KEPT corner.
     */
    @Test
    public void shortLegsAreDroppedMeasuredFromTheLastKeptCorner() {
        double limit = AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN;
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0),
                route(0.3, 0, 0.45, 0, 0.6, 0, 20.6, 0), 0.0);
        assertEquals(3, p.vertexCount()); // start, the 0.6 in point, the 20.6 in point
        assertEquals(0.6, p.x(1), EPS);
        assertEquals(20.6, p.x(2), EPS);
        // A waypoint exactly the limit away is kept.
        HeadingProfile q = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0), route(limit, 0), 0.0);
        assertEquals(2, q.vertexCount());
        // A hair short of the limit is dropped.
        HeadingProfile r = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0), route(limit - 0.01, 0), 0.0);
        assertTrue(r.isEmpty());
    }

    /**
     * Situation: an empty waypoint list, and a list whose only waypoint sits on the start.
     * Expected: the profile is empty (nothing to follow), has no legs and zero length; poseAt still answers with the start pose.
     */
    @Test
    public void aRouteWithNothingFarEnoughAwayIsEmpty() {
        Pose2 start = Pose2.ofDegrees(10, 20, 30);
        HeadingProfile none = HeadingProfile.build(start, Collections.<double[]>emptyList(), 1.0);
        assertTrue(none.isEmpty());
        assertEquals(0.0, none.length(), EPS);
        HeadingProfile onTop = HeadingProfile.build(start, route(10, 20), 1.0);
        assertTrue(onTop.isEmpty());
        Pose2 at = onTop.poseAt(5.0);
        assertEquals(10.0, at.x, EPS);
        assertEquals(20.0, at.y, EPS);
        assertEquals(30.0, at.headingDegrees(), EPS);
        assertFalse(HeadingProfile.build(start, route(30, 20), 1.0).isEmpty());
    }

    /**
     * Situation: a robot facing 15 degrees is asked for a point 0.4 in away (under the 0.5 in limit) and a final heading of -90 degrees.
     * Expected: empty profile, but it remembers the -105 degree turn in place (short way) and the point; with a leg there is no such turn.
     */
    @Test
    public void anEmptyProfileStillRemembersTheTurnAndThePointItWasAskedFor() {
        Pose2 start = Pose2.ofDegrees(58.0, 11.0, 15);
        HeadingProfile close = HeadingProfile.build(start, route(57.92, 10.63), Math.toRadians(-90));
        assertTrue(close.isEmpty());
        assertEquals(-105.0, Math.toDegrees(close.turnInPlaceRad()), EPS);
        assertEquals(57.92, close.holdX(), EPS);
        assertEquals(10.63, close.holdY(), EPS);
        // The short way round across the seam: 170 degrees to -170 degrees is +20, not -340.
        HeadingProfile seam = HeadingProfile.build(Pose2.ofDegrees(5, 5, 170), route(5.1, 5), Math.toRadians(-170));
        assertEquals(20.0, Math.toDegrees(seam.turnInPlaceRad()), EPS);
        // No waypoint at all: it holds the start and still turns.
        HeadingProfile none = HeadingProfile.build(start, Collections.<double[]>emptyList(), Math.toRadians(-90));
        assertEquals(58.0, none.holdX(), EPS);
        assertEquals(11.0, none.holdY(), EPS);
        assertEquals(-105.0, Math.toDegrees(none.turnInPlaceRad()), EPS);
        // A route with a leg turns ALONG the route: nothing in place.
        assertEquals(0.0, HeadingProfile.build(start, route(30, 20), Math.toRadians(-90)).turnInPlaceRad(), EPS);
        // Already facing the asked-for way: nothing to turn.
        assertEquals(0.0, HeadingProfile.build(start, route(57.92, 10.63), start.heading).turnInPlaceRad(), EPS);
    }

    /**
     * Situation: the robot already faces the final heading.
     * Expected: the heading is the same at every corner and everywhere in between.
     */
    @Test
    public void noTurnWhenTheRobotAlreadyFacesTheEndHeading() {
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(5, 5, -90), route(5, 40, 50, 40), Math.toRadians(-90));
        for (double s = 0.0; s <= p.length(); s += 3.7) {
            assertEquals(-90.0, p.poseAt(s).headingDegrees(), EPS);
        }
    }

    /**
     * Situation: a two-leg route (10 in east, then 10 in north) asked at 5 in, 15 in, below 0 and past the end.
     * Expected: 5 and 15 in are half way along leg 1 and leg 2 (position and heading blended); below 0 = start, past the end = end.
     */
    @Test
    public void poseAtBlendsPositionAndHeadingAlongEachLegAndClamps() {
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0), route(10, 0, 10, 10), Math.toRadians(40));
        Pose2 a = p.poseAt(5.0);
        assertEquals(5.0, a.x, EPS);
        assertEquals(0.0, a.y, EPS);
        assertEquals(10.0, a.headingDegrees(), EPS);
        Pose2 b = p.poseAt(15.0);
        assertEquals(10.0, b.x, EPS);
        assertEquals(5.0, b.y, EPS);
        assertEquals(30.0, b.headingDegrees(), EPS);
        assertEquals(0.0, p.poseAt(-3.0).x, EPS);
        assertEquals(40.0, p.poseAt(99.0).headingDegrees(), EPS);
        assertEquals(10.0, p.poseAt(99.0).y, EPS);
        assertEquals(p.headingAt(7.0), p.poseAt(7.0).heading, EPS);
    }

    /**
     * Situation: the same route built with the short-leg limit given as the constant, and with 3 in.
     * Expected: the plain 3-argument version equals the one given the constant; a bigger limit drops more corners.
     */
    @Test
    public void theDefaultShortLegLimitIsTheConstant() {
        List<double[]> wps = route(1.0, 0, 2.0, 0, 20.0, 0);
        Pose2 start = Pose2.ofDegrees(0, 0, 0);
        HeadingProfile byDefault = HeadingProfile.build(start, wps, 1.0);
        HeadingProfile explicit = HeadingProfile.buildWithMinLeg(start, wps, 1.0, 0.0, 0.0,
                AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN);
        assertEquals(explicit.vertexCount(), byDefault.vertexCount());
        HeadingProfile coarse = HeadingProfile.buildWithMinLeg(start, wps, 1.0, 0.0, 0.0, 3.0);
        assertTrue(coarse.vertexCount() < byDefault.vertexCount());
        assertEquals(Arrays.asList(0.0, 20.0), Arrays.asList(coarse.x(0), coarse.x(1)));
    }

    // ---- Turn window ----

    /**
     * Situation: a 100 in route east with a 90 degree turn: keep the start heading for 30 in, finish turning 20 in before the end.
     * Expected: corners at 30 and 80 in; heading 0 to 30 in, climbs evenly to 90 degrees at 80 in, then stays 90; position unchanged.
     */
    @Test
    public void aTurnWindowHoldsTheStartHeadingTurnsEvenlyThenHoldsTheEndHeading() {
        HeadingProfile p = HeadingProfile.build(Pose2.ofDegrees(0, 0, 0), route(100, 0), Math.toRadians(90), 30.0, 20.0);
        assertEquals(4, p.vertexCount());
        assertEquals(30.0, p.distanceAtVertex(1), EPS);
        assertEquals(80.0, p.distanceAtVertex(2), EPS);
        assertEquals(0.0, Math.toDegrees(p.headingAtVertex(1)), EPS);
        assertEquals(90.0, Math.toDegrees(p.headingAtVertex(2)), EPS);
        assertEquals(0.0, p.headingAt(10.0), EPS);
        assertEquals(45.0, Math.toDegrees(p.headingAt(55.0)), EPS);
        assertEquals(90.0, Math.toDegrees(p.headingAt(95.0)), EPS);
        for (double s = 0.0; s <= 100.0; s += 7.0) {
            assertEquals(s, p.poseAt(s).x, EPS);
            assertEquals(0.0, p.poseAt(s).y, EPS);
        }
    }

    /**
     * Situation: the same route with no window (hold 0, settle 0), and with the 3-argument version.
     * Expected: both equal the ordinary rule (27 degrees at 30 in); with a window (hold 30 in) it is 0 there, so a window is opt-in.
     */
    @Test
    public void noWindowIsTheOrdinaryRule() {
        Pose2 start = Pose2.ofDegrees(0, 0, 0);
        HeadingProfile plain = HeadingProfile.build(start, route(100, 0), Math.toRadians(90));
        HeadingProfile zero = HeadingProfile.build(start, route(100, 0), Math.toRadians(90), 0.0, 0.0);
        HeadingProfile windowed = HeadingProfile.build(start, route(100, 0), Math.toRadians(90), 30.0, 0.0);
        assertEquals(27.0, Math.toDegrees(plain.headingAt(30.0)), EPS);
        assertEquals(27.0, Math.toDegrees(zero.headingAt(30.0)), EPS);
        assertEquals(2, zero.vertexCount());
        assertEquals(0.0, Math.toDegrees(windowed.headingAt(30.0)), EPS);
    }

    /**
     * Situation: a corner at 30 in; a window edge at 30.3 in (inside the 0.5 in short-leg limit) and another at 31 in.
     * Expected: 30.3 moves onto the corner (Pedro cannot follow a 0.3 in leg); 31 gets its own new corner.
     */
    @Test
    public void aWindowEdgeNearACornerMovesOntoTheCorner() {
        Pose2 start = Pose2.ofDegrees(0, 0, 0);
        HeadingProfile snapped = HeadingProfile.build(start, route(30, 0, 100, 0), Math.toRadians(90), 30.3, 0.0);
        assertEquals(3, snapped.vertexCount());
        assertEquals(0.0, Math.toDegrees(snapped.headingAtVertex(1)), EPS);
        HeadingProfile own = HeadingProfile.build(start, route(30, 0, 100, 0), Math.toRadians(90), 31.0, 0.0);
        assertEquals(4, own.vertexCount());
        assertEquals(31.0, own.distanceAtVertex(2), EPS);
    }

    /**
     * Situation: a hold and a settle together longer than the 100 in route (90 + 90), and a hold of 500 in.
     * Expected: the settle is cut to what is left (10 in): heading steps from start to end at 90 in; a hold past the end steps at the end.
     */
    @Test
    public void aWindowLongerThanTheRouteIsClamped() {
        Pose2 start = Pose2.ofDegrees(0, 0, 0);
        HeadingProfile p = HeadingProfile.build(start, route(100, 0), Math.toRadians(90), 90.0, 90.0);
        assertEquals(3, p.vertexCount());
        assertEquals(0.0, Math.toDegrees(p.headingAtVertex(0)), EPS);
        assertEquals(90.0, Math.toDegrees(p.headingAtVertex(1)), EPS);
        assertEquals(90.0, Math.toDegrees(p.headingAtVertex(2)), EPS);
        HeadingProfile q = HeadingProfile.build(start, route(100, 0), Math.toRadians(90), 500.0, 0.0);
        assertEquals(2, q.vertexCount());
        assertEquals(0.0, Math.toDegrees(q.headingAtVertex(0)), EPS);
        assertEquals(90.0, Math.toDegrees(q.headingAtVertex(1)), EPS);
    }

    /**
     * Situation: a 100 in route turning 90 degrees: spread out, squeezed into a window (hold 50 in, settle 30 in), or not turning.
     * Expected: the fastest turn (steepest leg, not the average): 0.9 deg/in, 4.5 deg/in (90 degrees over 20 in) and 0.
     */
    @Test
    public void theFastestTurnRateIsReadFromTheSteepestLeg() {
        Pose2 start = Pose2.ofDegrees(0, 0, 0);
        double end = Math.toRadians(90);
        assertEquals(0.9, HeadingProfile.build(start, route(100, 0), end).maxTurnRateDegPerIn(), EPS);
        assertEquals(4.5, HeadingProfile.build(start, route(100, 0), end, 50.0, 30.0).maxTurnRateDegPerIn(), EPS);
        assertEquals(0.0, HeadingProfile.build(start, route(100, 0), 0.0).maxTurnRateDegPerIn(), EPS);
    }

    /**
     * Situation: 300 random routes with random windows.
     * Expected: same route line as without a window; no leg under the limit; every heading between start and end (only WHEN it turns).
     */
    @Test
    public void aWindowOnlyChangesWhenTheRobotTurns() {
        Random rng = new Random(9);
        double limit = AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN;
        for (int trial = 0; trial < 300; trial++) {
            Pose2 start = new Pose2(rng.nextDouble() * 100, rng.nextDouble() * 100, (rng.nextDouble() - 0.5) * 6.0);
            List<double[]> wps = new ArrayList<double[]>();
            double x = start.x;
            double y = start.y;
            int n = 1 + rng.nextInt(4);
            for (int i = 0; i < n; i++) {
                double len = 3 + rng.nextDouble() * 40;
                double ang = rng.nextDouble() * 2 * Math.PI;
                x += len * Math.cos(ang);
                y += len * Math.sin(ang);
                wps.add(new double[]{x, y});
            }
            double end = (rng.nextDouble() - 0.5) * 6.0;
            HeadingProfile plain = HeadingProfile.build(start, wps, end);
            double hold = rng.nextDouble() * plain.length();
            double settle = rng.nextDouble() * plain.length();
            HeadingProfile w = HeadingProfile.build(start, wps, end, hold, settle);
            assertEquals(plain.length(), w.length(), EPS);
            double turn = Angles.error(start.heading, end);
            for (int i = 0; i + 1 < w.vertexCount(); i++) {
                assertTrue("trial " + trial + " leg " + i, w.distanceAtVertex(i + 1) - w.distanceAtVertex(i) >= limit - EPS);
            }
            for (int i = 0; i < w.vertexCount(); i++) {
                double s = w.distanceAtVertex(i);
                assertEquals(plain.poseAt(s).x, w.x(i), EPS);
                assertEquals(plain.poseAt(s).y, w.y(i), EPS);
                double done = w.headingAtVertex(i) - start.heading; // how much of the turn is done at this corner
                double lo = Math.min(0.0, turn);
                double hi = Math.max(0.0, turn);
                assertTrue("trial " + trial, done >= lo - EPS && done <= hi + EPS);
            }
        }
    }
}
