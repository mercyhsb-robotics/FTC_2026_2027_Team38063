package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;

import org.junit.After;
import org.junit.Test;

/**
 * Tests {@link PoseStore}, which carries the robot's pose, alliance and HIVE belief from one OpMode to the next.
 * It keeps its data in {@code static} fields and takes the time in nanoseconds, so the tests use made-up times.
 */
public class PoseStoreTest {
    /** Nanoseconds in one second (the TeleOp feeds PoseStore {@code System.nanoTime()}). */
    private static final long SEC = 1_000_000_000L;

    /** Empties the static store after every test, so tests do not affect each other. */
    @After
    public void clean() {
        PoseStore.clear();
    }

    /**
     * Situation: saved at t = 100 s, loaded 30 s later, 400 s later, and at t = 50 s (before the save), with a 300 s age limit.
     * Expected: the 30 s load returns the same pose, alliance, up side and flag; the others (too old, clock went backwards) return null.
     */
    @Test
    public void aFreshSnapshotComesBackAndAnOldOneDoesNot() {
        Pose2 p = Pose2.ofDegrees(60, 20, -90);
        PoseStore.save(p, Alliance.RED, Side.REAR, true, 100 * SEC);
        PoseStore.Snapshot s = PoseStore.load(130 * SEC, 300.0);
        assertNotNull(s);
        // the very same Pose2 object, not a copy
        assertSame(p, s.pose);
        assertEquals(Alliance.RED, s.alliance);
        assertEquals(Side.REAR, s.hiveUpSide);
        assertEquals(true, s.hiveConfirmed);
        assertNull("older than the limit", PoseStore.load(500 * SEC, 300.0));
        assertNull("a clock that went backwards is never trusted", PoseStore.load(50 * SEC, 300.0));
    }

    /**
     * Situation: nothing saved; then a snapshot is saved and clear() is called.
     * Expected: load gives null both times (the TeleOp falls back to its default start pose).
     */
    @Test
    public void nothingSavedAndClearBothGiveNull() {
        assertNull(PoseStore.load(1, 300.0));
        PoseStore.save(Pose2.ofDegrees(1, 2, 3), Alliance.BLUE, Side.AUDIENCE, false, 0);
        PoseStore.clear();
        assertNull(PoseStore.load(1, 300.0));
    }
}
