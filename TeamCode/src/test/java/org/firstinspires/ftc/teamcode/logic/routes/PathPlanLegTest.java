package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * PathPlanner extras on a DRIVE leg ({@link PathPlan}): rotation targets and point-towards zones set the heading, speed zones slow
 * the robot (and the plan's time), event markers are listed. Test leg: straight along +x from (30, 30) to (70, 30), 40 in long.
 */
public class PathPlanLegTest {
    private static final double DEG = 1e-6;

    private static DrivePath leg(AutoRoute.Builder b) {
        return DrivePath.of(Pose2.ofDegrees(30, 30, 0), (Step.Drive) b.build().step(1));
    }

    private static AutoRoute.Builder route() {
        return AutoRoute.builder("t").start(30, 30, 0).driveTangent(70, 30);
    }

    private static double deg(double rad) {
        return Math.toDegrees(Angles.normalize(rad));
    }

    /** Situation: a tangent leg with a 90 deg rotation target half way. Expected: 45 deg at a quarter, 90 at half, back to 0 at the end. */
    @Test
    public void aRotationTargetTurnsEvenlyToItAndBack() {
        DrivePath p = leg(route().rotationTarget(0.5, 90.0));
        assertEquals(0.0, deg(p.headingAt(0.0)), DEG);
        assertEquals(45.0, deg(p.headingAt(10.0)), DEG);
        assertEquals(90.0, deg(p.headingAt(20.0)), DEG);
        assertEquals(45.0, deg(p.headingAt(30.0)), DEG);
        assertEquals(0.0, deg(p.end().heading), DEG);
    }

    /** Situation: the back faces (50, 0) from 25% to 75%. Expected: inside the zone the back points at it; outside it blends in. */
    @Test
    public void aPointTowardsZoneKeepsTheBackOnThePoint() {
        DrivePath p = leg(route().backTowards(0.25, 0.75, 50, 0));
        // at the middle (50, 30) the point is straight below: the back faces -y, so the front faces +y
        assertEquals(90.0, deg(p.headingAt(20.0)), DEG);
        double toPoint = Math.atan2(0 - 30, 50 - 40);
        assertEquals(deg(toPoint + Math.PI), deg(p.headingAt(10.0)), DEG);
        assertEquals(0.0, deg(p.end().heading), DEG);
    }

    /** Situation: a 50% speed zone over the middle half. Expected: half speed inside, slows down before, and the leg takes longer. */
    @Test
    public void aSpeedZoneSlowsTheRobotAndAddsTime() {
        TimingModel timing = new TimingModel();
        DrivePath plain = leg(route());
        DrivePath slow = leg(route().speedZone(0.25, 0.75, 0.5));
        LegMotion m = timing.motion(slow, 1.0, false);
        LegMotion free = timing.motion(plain, 1.0, false);
        assertTrue(m.hasZones());
        assertEquals(free.cruiseInS * 0.5, m.zoneCapInS(20.0), 1e-9);
        assertTrue("slows down before the zone", m.zoneCapInS(9.0) > m.zoneCapInS(10.0));
        assertEquals(Double.POSITIVE_INFINITY, m.zoneCapInS(35.0), 0.0);
        assertTrue("longer than without the zone", timing.legSeconds(slow, 1.0) > timing.legSeconds(plain, 1.0) + 0.1);
        assertEquals("the profile still ends at the end", 40.0, m.distanceAfter(40.0, m.seconds(40.0)), 1e-9);
    }

    /** Situation: a planned route turned to the other alliance. Expected: the rotation target turns by 180 deg, places along stay. */
    @Test
    public void theOtherAllianceGetsTheSamePlanTurnedRound() {
        Step.Drive red = (Step.Drive) route().rotationTarget(0.5, 90.0).event(0.8, PathPlan.Event.SPIN_UP).build().step(1);
        Step.Drive blue = (Step.Drive) red.halfTurn(144.0);
        assertEquals(0.5, blue.plan().rotationTargets().get(0).at, 0.0);
        assertEquals(-90.0, deg(blue.plan().rotationTargets().get(0).headingRad), DEG);
        assertEquals(PathPlan.Event.SPIN_UP, blue.plan().eventMarkers().get(0).event);
        assertTrue(red.describe(), red.describe().contains("turn to 90 deg at 50%") && red.describe().contains("SPIN_UP at 80%"));
    }

    /** Situation: copies of the step (speed, label, via). Expected: the plan is kept. */
    @Test
    public void copiesKeepThePlan() {
        Step.Drive d = (Step.Drive) route().speedZone(0.1, 0.2, 0.5).speed(0.8).label("x").via(50, 40).build().step(1);
        assertEquals(1, d.plan().speedZones().size());
        assertEquals(1, ((Step.Drive) d.withNote("n")).plan().speedZones().size());
    }
}
