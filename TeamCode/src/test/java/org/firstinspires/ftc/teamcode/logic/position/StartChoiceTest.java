package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * {@link StartChoice}, the TeleOp's start pose picked at INIT: default AUTO only when the autonomous left a pose for this alliance,
 * else NONE (a held-over or default start pose is never used unless the driver picks it).
 */
public class StartChoiceTest {
    private static final Pose2 AUTO = Pose2.ofDegrees(20.0, 100.0, 0.0);
    private static final Pose2 PLACE = Pose2.ofDegrees(58.9, 9.1, -90.0);
    /** Nanoseconds in one second (BioBuzzRobot passes System.nanoTime()). */
    private static final long SEC = 1_000_000_000L;
    /** The shipped age limit (s) of an autonomous start pose. */
    private static final double MAX_AGE = AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC;

    /** Empties the static PoseStore after every test. */
    @After
    public void clean() {
        PoseStore.clear();
    }

    /** No autonomous pose: NONE, no pose; presses go NONE, START_PLACE, NONE (AUTO is skipped). */
    @Test
    public void withoutAnAutonomousPoseTheDefaultIsNoneAndAutoIsSkipped() {
        StartChoice c = new StartChoice();
        c.update(null, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        assertNull(c.pose());
        c.next();
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        assertSame(PLACE, c.pose());
        assertTrue(c.describe(), c.describe().startsWith("START PLACE"));
        c.next();
        assertEquals(StartChoice.Option.NONE, c.option());
        assertTrue(c.describe(), c.describe().contains("no autonomous pose"));
    }

    /** A fresh autonomous pose: AUTO by default with that pose; presses go START_PLACE, NONE, AUTO. */
    @Test
    public void withAnAutonomousPoseTheDefaultIsAutoAndPressesGoRound() {
        StartChoice c = new StartChoice();
        c.update(AUTO, PLACE);
        assertEquals(StartChoice.Option.AUTO, c.option());
        assertSame(AUTO, c.pose());
        assertTrue(c.describe(), c.describe().startsWith("AUTO"));
        c.next();
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        c.next();
        assertEquals(StartChoice.Option.NONE, c.option());
        assertNull(c.pose());
        c.next();
        assertEquals(StartChoice.Option.AUTO, c.option());
    }

    /** The alliance changes at INIT: untouched, the default follows; a driver's AUTO falls back to NONE; a driver's START_PLACE stays. */
    @Test
    public void anAllianceChangeKeepsTheChoiceValid() {
        StartChoice c = new StartChoice();
        c.update(AUTO, PLACE);
        c.update(null, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        c.update(AUTO, PLACE);
        assertEquals(StartChoice.Option.AUTO, c.option());

        StartChoice d = new StartChoice();
        d.update(AUTO, PLACE);
        d.next();
        d.next();
        d.next();                       // the driver picked AUTO
        assertEquals(StartChoice.Option.AUTO, d.option());
        d.update(null, PLACE);
        assertEquals(StartChoice.Option.NONE, d.option());
        d.update(AUTO, PLACE);
        assertEquals("a driver's choice is not replaced by the default", StartChoice.Option.NONE, d.option());

        StartChoice e = new StartChoice();
        e.update(AUTO, PLACE);
        e.next();
        Pose2 blue = Pose2.ofDegrees(85.0, 134.9, 90.0);
        e.update(null, blue);
        assertEquals(StartChoice.Option.START_PLACE, e.option());
        assertSame(blue, e.pose());
    }

    /** The Auto Route Picker saved a RED pose at t = 100 s: AUTO at INIT, but NONE at PLAY once it is too old. */
    @Test
    public void anAutonomousPoseThatGetsTooOldDuringInitIsNotUsedAtPlay() {
        PoseStore.save(AUTO, Alliance.RED, Side.REAR, true, 100 * SEC);
        long late = 100 * SEC + (long) ((MAX_AGE + 1.0) * SEC);

        StartChoice c = new StartChoice();
        c.refresh(105 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.AUTO, c.option());
        assertSame(AUTO, c.pose());
        assertEquals(Side.REAR, c.autoSnapshotAnyOption().hiveUpSide);
        assertNull("too old at PLAY", c.atPlay(late, MAX_AGE, Alliance.RED, PLACE));
        assertEquals(StartChoice.Option.NONE, c.option());

        PoseStore.save(AUTO, Alliance.RED, Side.REAR, true, 100 * SEC);     // the next autonomous (a PLAY used the last one up)
        StartChoice d = new StartChoice();
        d.refresh(105 * SEC, MAX_AGE, Alliance.RED, PLACE);
        d.next();
        d.next();
        d.next();                       // the driver picked AUTO
        assertEquals(StartChoice.Option.AUTO, d.option());
        d.refresh(late, MAX_AGE, Alliance.RED, PLACE);
        assertEquals("an INIT loop drops it too", StartChoice.Option.NONE, d.option());
        assertNull(d.atPlay(late, MAX_AGE, Alliance.RED, PLACE));
    }

    /**
     * A fresh RED autonomous pose: BLUE: the RED pose is never offered (NONE). RED: AUTO is used at PLAY with the autonomous' HIVE belief.
     */
    @Test
    public void aFreshAutonomousPoseIsUsedAtPlayForItsOwnAllianceOnly() {
        PoseStore.save(AUTO, Alliance.RED, Side.AUDIENCE, false, 100 * SEC);
        StartChoice b = new StartChoice();
        b.refresh(102 * SEC, MAX_AGE, Alliance.BLUE, PLACE);
        assertEquals(StartChoice.Option.NONE, b.option());

        StartChoice c = new StartChoice();
        c.refresh(102 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertSame(AUTO, c.atPlay(110 * SEC, MAX_AGE, Alliance.RED, PLACE));
        assertEquals(StartChoice.Option.AUTO, c.option());
        assertEquals(Side.AUDIENCE, c.autoSnapshotAnyOption().hiveUpSide);
    }

    /** The first run gets AUTO; the restart gets NONE. Any PLAY uses it up. A new autonomous save is offered again. */
    @Test
    public void aRestartedTeleOpIsNotOfferedTheAutonomousPoseAgain() {
        PoseStore.save(AUTO, Alliance.RED, Side.AUDIENCE, true, 100 * SEC);
        StartChoice first = new StartChoice();
        first.refresh(105 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertSame(AUTO, first.atPlay(110 * SEC, MAX_AGE, Alliance.RED, PLACE));

        StartChoice restart = new StartChoice();
        restart.refresh(125 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.NONE, restart.option());
        assertNull(restart.atPlay(127 * SEC, MAX_AGE, Alliance.RED, PLACE));

        PoseStore.save(AUTO, Alliance.RED, Side.AUDIENCE, true, 200 * SEC);
        StartChoice none = new StartChoice();
        none.refresh(201 * SEC, MAX_AGE, Alliance.RED, PLACE);
        none.next();
        none.next();                    // the driver picked NONE
        assertNull(none.atPlay(203 * SEC, MAX_AGE, Alliance.RED, PLACE));
        StartChoice again = new StartChoice();
        again.refresh(210 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals("any PLAY uses it up", StartChoice.Option.NONE, again.option());

        PoseStore.save(AUTO, Alliance.RED, Side.AUDIENCE, true, 300 * SEC);
        StartChoice next = new StartChoice();
        next.refresh(305 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals("a new autonomous save is offered", StartChoice.Option.AUTO, next.option());
    }

    // ---- the HIVE belief reaches the TeleOp whatever start pose is chosen ----

    /** No AUTO start option, but the HIVE snapshot is still there for the TeleOp. */
    @Test
    public void noAutoPoseStillHandsOverTheHive() {
        PoseStore.save(null, Alliance.RED, Side.REAR, true, 3, 2, 100 * SEC);
        StartChoice c = new StartChoice();
        c.refresh(101 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        PoseStore.Snapshot s = c.autoSnapshotAnyOption();
        assertNotNull(s);
        assertEquals(Side.REAR, s.hiveUpSide);
        assertEquals(2, s.hivePollenOurs);
    }

    /** AUTO left a pose, the driver stepped to START PLACE, then NONE: the HIVE snapshot each time. */
    @Test
    public void anotherStartChoiceKeepsTheHive() {
        PoseStore.save(AUTO, Alliance.RED, Side.REAR, true, 3, 2, 100 * SEC);
        StartChoice c = new StartChoice();
        c.refresh(101 * SEC, MAX_AGE, Alliance.RED, PLACE);
        c.next();
        c.refresh(102 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        assertNotNull(c.autoSnapshotAnyOption());
        c.next();
        c.refresh(103 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        assertEquals(Side.REAR, c.autoSnapshotAnyOption().hiveUpSide);
    }

    /** The AUTO was BLUE, the TeleOp is RED: no HIVE snapshot (another alliance's HIVE). */
    @Test
    public void otherAllianceGetsNothing() {
        PoseStore.save(AUTO, Alliance.BLUE, Side.REAR, true, 3, 2, 100 * SEC);
        StartChoice c = new StartChoice();
        c.refresh(101 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertNull(c.autoSnapshotAnyOption());
    }
}
