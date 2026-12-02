package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** Tests {@link OdomHistory}: the last second of odometry poses, so a camera image is matched to where the robot was. */
public class OdomHistoryTest {
    /** Rounding only (in and rad). */
    private static final double EXACT = 1e-9;

    private static void assertPose(Pose2 want, Pose2 got) {
        assertEquals("x of " + got, want.x, got.x, EXACT);
        assertEquals("y of " + got, want.y, got.y, EXACT);
        assertEquals("heading of " + got, 0.0, Angles.distance(want.heading, got.heading), EXACT);
    }

    /** Situation: nothing saved. Expected: null for any time. */
    @Test
    public void emptyGivesNull() {
        OdomHistory h = new OdomHistory(1.0);
        assertNull(h.at(0.0));
        assertNull(h.at(Double.NaN));
        assertEquals(0, h.size());
        assertTrue(Double.isNaN(h.oldestTime()));
    }

    /** Situation: one pose saved. Expected: that pose for any time (before, at, after). */
    @Test
    public void onePoseIsUsedForEveryTime() {
        OdomHistory h = new OdomHistory(1.0);
        Pose2 p = Pose2.ofDegrees(10.0, -4.0, 30.0);
        h.add(5.0, p);
        assertSame(p, h.at(4.0));
        assertSame(p, h.at(5.0));
        assertSame(p, h.at(6.0));
    }

    /**
     * Situation: poses at 0.0 s and 0.1 s; times between them, before the first and after the last.
     * Expected: straight-line mix of x, y and heading; clamped to the first / last pose outside.
     */
    @Test
    public void betweenTwoPosesItDrawsAStraightLine() {
        OdomHistory h = new OdomHistory(1.0);
        h.add(0.0, Pose2.ofDegrees(0.0, 0.0, 10.0));
        h.add(0.1, Pose2.ofDegrees(4.0, -2.0, 30.0));
        assertPose(Pose2.ofDegrees(1.0, -0.5, 15.0), h.at(0.025));
        assertPose(Pose2.ofDegrees(2.0, -1.0, 20.0), h.at(0.05));
        assertPose(Pose2.ofDegrees(0.0, 0.0, 10.0), h.at(-3.0));
        assertPose(Pose2.ofDegrees(4.0, -2.0, 30.0), h.at(7.0));
        assertPose(Pose2.ofDegrees(4.0, -2.0, 30.0), h.at(Double.NaN));
    }

    /**
     * Situation: the heading goes from +170 to -170 deg (20 deg counter-clockwise across the +/-180 line).
     * Expected: half way is 180 deg (the short way), not 0 deg.
     */
    @Test
    public void theHeadingTurnsTheShortWayAcrossTheWrap() {
        OdomHistory h = new OdomHistory(1.0);
        h.add(0.0, Pose2.ofDegrees(0.0, 0.0, 170.0));
        h.add(1.0, Pose2.ofDegrees(0.0, 0.0, -170.0));
        assertEquals(0.0, Angles.distance(Math.PI, h.at(0.5).heading), EXACT);
        assertEquals(0.0, Angles.distance(Math.toRadians(175.0), h.at(0.25).heading), EXACT);
        assertEquals(0.0, Angles.distance(Math.toRadians(-175.0), h.at(0.75).heading), EXACT);
    }

    /**
     * Situation: a 0.02 s loop for 3 s with a 1 s span; the robot drives at 10 in/s along x.
     * Expected: only about 1 s of poses is kept, yet a time exactly 1 s back is still between two saved poses (right x);
     * older times give the oldest pose.
     */
    @Test
    public void oldPosesAreDroppedButTheWholeSpanStaysCovered() {
        OdomHistory h = new OdomHistory(1.0);
        double dt = 0.02;
        int loops = 150;
        for (int i = 0; i <= loops; i++) {
            double t = i * dt;
            h.add(t, new Pose2(10.0 * t, 0.0, 0.0));
        }
        double now = loops * dt;
        assertTrue("kept " + h.size(), h.size() <= 1.0 / dt + 2);
        assertTrue(h.oldestTime() <= now - 1.0 + EXACT);
        assertEquals(now, h.newestTime(), EXACT);
        assertEquals(10.0 * (now - 1.0), h.at(now - 1.0).x, 1e-6);
        assertEquals(10.0 * (now - 0.1), h.at(now - 0.1).x, 1e-6);
        assertEquals(10.0 * (now - 0.013), h.at(now - 0.013).x, 1e-6);
        assertEquals(10.0 * h.oldestTime(), h.at(now - 5.0).x, 1e-6);
    }

    /**
     * Situation: a pose with the same time as the newest; then a time older than the newest (the clock started over);
     * then a null pose and a NaN time.
     * Expected: the same time replaces the newest pose; the older time forgets everything else; null and NaN change nothing.
     */
    @Test
    public void sameTimeReplacesAndAnOlderTimeStartsOver() {
        OdomHistory h = new OdomHistory(1.0);
        h.add(1.0, new Pose2(0.0, 0.0, 0.0));
        h.add(2.0, new Pose2(10.0, 0.0, 0.0));
        h.add(2.0, new Pose2(20.0, 0.0, 0.0));
        assertEquals(2, h.size());
        assertEquals(10.0, h.at(1.5).x, EXACT);

        h.add(0.5, new Pose2(-7.0, 1.0, 0.0));
        assertEquals(1, h.size());
        assertEquals(-7.0, h.at(3.0).x, EXACT);

        h.add(0.6, null);
        h.add(Double.NaN, new Pose2(99.0, 0.0, 0.0));
        assertEquals(1, h.size());
        assertEquals(-7.0, h.at(0.6).x, EXACT);

        h.clear();
        assertNull(h.at(0.6));
    }
}
