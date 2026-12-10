package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Collections;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/**
 * GENTLE MOVES ({@link LegMotion}): loose POLLEN roll opposite to the robot's push, and the flywheel is at the BACK. With POLLEN held,
 * a push toward the FRONT (starting front first, stopping a backing move) is gentle; a push toward the back stays normal. A leg into
 * a HIDE corner always stops gently. A leg that turns a lot drives slower so the heading keeps up.
 */
public class LegMotionTest {
    private static final double EPS = 1e-9;
    private static final Pose2 FACING_PLUS_X = Pose2.ofDegrees(0.0, 0.0, 0.0);

    private static final double ACCEL = BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2;
    private static final double START = BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2;
    private static final double STOP = BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2;

    private static LegMotion motion(DrivePath leg, boolean held) {
        return new TimingModel().motion(leg, 1.0, held);
    }

    /** A constant-heading leg (facing +x) to (x, y). */
    private static DrivePath constantTo(double x, double y, boolean gentleStop) {
        Step.Drive d = new Step.Drive(Collections.<Point2>emptyList(), Pose2.ofDegrees(x, y, 0.0), HeadingMode.CONSTANT, null, false,
                1.0, "", false, false, gentleStop ? LegStop.GENTLE : LegStop.AUTO, "");
        return DrivePath.of(FACING_PLUS_X, d);
    }

    /** Situation: backing 30 in. Expected: with POLLEN the stop is gentle, the start normal; without POLLEN both normal. */
    @Test
    public void aBackingLegStopsGentlyOnlyWithPollen() {
        DrivePath back = constantTo(-30.0, 0.0, false);
        assertEquals(-1.0, LegMotion.frontShare(back, 0.0), 1e-6);
        LegMotion held = motion(back, true);
        assertEquals(Math.min(ACCEL, STOP), held.endDecelInS2, EPS);
        assertEquals(ACCEL, held.startAccelInS2, EPS);
        assertTrue(held.gentleStop);
        assertFalse(held.gentleStart);
        LegMotion empty = motion(back, false);
        assertEquals(ACCEL, empty.endDecelInS2, EPS);
        assertFalse(empty.gentleStop);
    }

    /** Situation: driving 30 in front first. Expected: with POLLEN the start is gentle, the stop normal (it pushes them forward). */
    @Test
    public void aForwardLegStartsGentlyWithPollen() {
        LegMotion held = motion(constantTo(30.0, 0.0, false), true);
        assertEquals(Math.min(ACCEL, START), held.startAccelInS2, EPS);
        assertEquals(ACCEL, held.endDecelInS2, EPS);
        assertTrue(held.gentleStart);
        assertFalse(held.gentleStop);
    }

    /** Situation: a sideways slide with POLLEN. Expected: no push toward the front, so nothing gentle. */
    @Test
    public void aSidewaysSlideIsNotSlowed() {
        LegMotion held = motion(constantTo(0.0, 30.0, false), true);
        assertEquals(ACCEL, held.startAccelInS2, EPS);
        assertEquals(ACCEL, held.endDecelInS2, EPS);
    }

    /** Situation: a slide into a HIDE corner (gentle stop), no POLLEN. Expected: it still stops gently, and takes longer than plain. */
    @Test
    public void aHideCornerLegStopsGentlyEvenWithoutPollen() {
        DrivePath slide = constantTo(0.0, -40.0, true);
        LegMotion m = motion(slide, false);
        assertEquals(Math.min(ACCEL, STOP), m.endDecelInS2, EPS);
        assertTrue(m.gentleStop);
        assertTrue(m.seconds(40.0) > motion(constantTo(0.0, -40.0, false), false).seconds(40.0));
    }

    /** Situation: a half turn while driving 34.4 in (the rear-shot leg of routes 11 and 12). Expected: top speed = length x turn rate / turn. */
    @Test
    public void aBigTurnDrivesSlowerSoTheHeadingKeepsUp() {
        Pose2 start = Pose2.ofDegrees(30.0, 112.0, -90.0);
        Pose2 end = Pose2.ofDegrees(60.4, 128.0, 90.0);
        DrivePath leg = DrivePath.straight(start, end);
        LegMotion m = motion(leg, false);
        double rate = BioBuzzConstants.Auto.TURN_RATE_DEG_PER_SEC;
        assertEquals(leg.length() * rate / 180.0, m.cruiseInS, 1e-6);
        assertTrue(m.cruiseInS < BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC);
    }

    /** Situation: equal start and stop limits. Expected: the same time as the plan's plain profile; the distance profile ends at the end. */
    @Test
    public void theProfileMatchesThePlainOneWhenSymmetric() {
        TimingModel tm = new TimingModel();
        LegMotion plain = new LegMotion(BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC, ACCEL, ACCEL, false, false);
        for (double d : new double[] {3.0, 10.0, 21.0, 50.0, 90.0}) {
            assertEquals("d " + d, tm.translationSeconds(d, 1.0), plain.seconds(d), 1e-9);
        }
        LegMotion soft = new LegMotion(40.0, 75.0, 40.0, true, true);
        double total = soft.seconds(30.0);
        double last = 0.0;
        for (double s = 0.0; s <= total + 1e-9; s += total / 50.0) {
            double at = soft.distanceAfter(30.0, s);
            assertTrue("never goes back", at >= last - 1e-9);
            last = at;
        }
        assertEquals(30.0, soft.distanceAfter(30.0, total), 1e-6);
    }

    /**
     * Situation: the ramp and the stop caps. Expected: the ramp starts at the speed the robot has and stops at cruise; the stop cap
     * is sqrt(floor^2 + 2 a d), so the robot reaches the end point at the creep speed and Pedro's end brake stops it.
     */
    @Test
    public void theCapsFollowTheLimits() {
        LegMotion m = new LegMotion(40.0, 75.0, 40.0, true, true);
        assertEquals(5.0, m.rampCapInS(0.0, 5.0), EPS);
        assertEquals(5.0 + 75.0 * 0.2, m.rampCapInS(0.2, 5.0), EPS);
        assertEquals(40.0, m.rampCapInS(5.0, 5.0), EPS);
        double f = LegMotion.STOP_FLOOR_IN_S;
        assertEquals(Math.sqrt(f * f + 2.0 * 40.0 * 2.0), m.stopCapInS(2.0), EPS);
        assertEquals(f, m.stopCapInS(-1.0), EPS);
        assertEquals(f, m.endSpeedInS(), EPS);
        assertEquals("no gentle stop: stops from the end brake", 0.0, new LegMotion(40.0, 75.0, 40.0, true, false).endSpeedInS(), EPS);
    }

    /**
     * Situation: a gentle stop's time against a step-by-step drive of the same profile (speed up, cruise, slow to the creep speed).
     * Expected: the same time within one step, for short and long moves; the distance profile ends at the end.
     */
    @Test
    public void theGentleStopTimeMatchesAStepByStepDrive() {
        LegMotion m = new LegMotion(48.0, 75.0, 25.0, true, true);
        for (double d : new double[] {0.5, 2.0, 8.0, 24.0, 60.0, 120.0}) {
            double dt = 1e-4;
            double v = 0.0;
            double x = 0.0;
            double t = 0.0;
            while (x < d - 1e-9) {
                double cap = Math.min(Math.min(m.cruiseInS, v + m.startAccelInS2 * dt), m.stopCapInS(d - x));
                v = Math.max(cap, 0.0);
                x += v * dt;
                t += dt;
            }
            assertEquals("d " + d, m.seconds(d), t, 0.01 + 0.002 * m.seconds(d));
            assertEquals(d, m.distanceAfter(d, m.seconds(d)), 1e-6);
        }
    }

    /** Situation: a gentle stop costs time. Expected: the plan's leg time with POLLEN is longer for a backing leg, equal for a slide. */
    @Test
    public void thePlanCountsTheGentleMoves() {
        TimingModel tm = new TimingModel();
        DrivePath back = constantTo(-60.0, 0.0, false);
        assertTrue(tm.legSeconds(back, 1.0, true) > tm.legSeconds(back, 1.0, false) + 0.1);
        DrivePath slide = constantTo(0.0, 60.0, false);
        assertEquals(tm.legSeconds(slide, 1.0, false), tm.legSeconds(slide, 1.0, true), EPS);
    }
}
