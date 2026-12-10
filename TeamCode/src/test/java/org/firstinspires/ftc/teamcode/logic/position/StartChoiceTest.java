package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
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

    /** Situation: no autonomous pose. Expected: NONE, no pose; presses go NONE, START_PLACE, NONE (AUTO is skipped). */
    @Test
    public void withoutAnAutonomousPoseTheDefaultIsNoneAndAutoIsSkipped() {
        StartChoice c = new StartChoice();
        c.update(null, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        assertNull(c.pose());
        assertFalse(c.autoAvailable());
        c.next();
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        assertSame(PLACE, c.pose());
        assertTrue(c.describe(), c.describe().startsWith("START PLACE"));
        c.next();
        assertEquals(StartChoice.Option.NONE, c.option());
        assertTrue(c.describe(), c.describe().contains("no autonomous pose"));
    }

    /** Situation: a fresh autonomous pose. Expected: AUTO by default with that pose; presses go START_PLACE, NONE, AUTO. */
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

    /**
     * Situation: the alliance changes at INIT (the autonomous pose belongs to the other alliance).
     * Expected: untouched, the default follows (AUTO, NONE, AUTO); a driver's AUTO falls back to NONE; a driver's START_PLACE stays.
     */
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

    /**
     * Situation: the Auto Route Picker saved a RED pose at t = 100 s. INIT reads it 5 s later; INIT then lasts long and PLAY comes when
     * the pose is older than START_CARRYOVER_MAX_AGE_SEC (the robot may have been carried elsewhere meanwhile). Also with the driver's
     * own AUTO pick.
     * Expected: AUTO (default) at INIT with the saved pose and HIVE belief; at PLAY the store is read again: NONE, no start pose, no
     * snapshot. An INIT loop that late also drops AUTO, so the screen stops offering it.
     */
    @Test
    public void anAutonomousPoseThatGetsTooOldDuringInitIsNotUsedAtPlay() {
        PoseStore.save(AUTO, Alliance.RED, Side.REAR, true, 100 * SEC);
        long late = 100 * SEC + (long) ((MAX_AGE + 1.0) * SEC);

        StartChoice c = new StartChoice();
        c.refresh(105 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.AUTO, c.option());
        assertSame(AUTO, c.pose());
        assertEquals(Side.REAR, c.autoSnapshot().hiveUpSide);
        assertNull("too old at PLAY", c.atPlay(late, MAX_AGE, Alliance.RED, PLACE));
        assertEquals(StartChoice.Option.NONE, c.option());
        assertNull(c.autoSnapshot());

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
     * Situation: a fresh RED autonomous pose; a BLUE INIT reads it; then a RED INIT, and PLAY 10 s after the save (a normal match:
     * 8 s transition).
     * Expected: BLUE: the RED pose is never offered (NONE). RED: AUTO is used at PLAY with the autonomous' HIVE belief.
     */
    @Test
    public void aFreshAutonomousPoseIsUsedAtPlayForItsOwnAllianceOnly() {
        PoseStore.save(AUTO, Alliance.RED, Side.AUDIENCE, false, 100 * SEC);
        StartChoice b = new StartChoice();
        b.refresh(102 * SEC, MAX_AGE, Alliance.BLUE, PLACE);
        assertEquals(StartChoice.Option.NONE, b.option());
        assertFalse(b.autoAvailable());
        assertNull(b.autoSnapshot());

        StartChoice c = new StartChoice();
        c.refresh(102 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertSame(AUTO, c.atPlay(110 * SEC, MAX_AGE, Alliance.RED, PLACE));
        assertEquals(StartChoice.Option.AUTO, c.option());
        assertEquals(Side.AUDIENCE, c.autoSnapshot().hiveUpSide);
    }

    /**
     * Situation: the autonomous saves at t = 100 s. TeleOp INIT at 105 s, PLAY at 110 s (AUTO used); it is restarted (a crash or a
     * quick STOP) and INIT again at 125 s, still inside START_CARRYOVER_MAX_AGE_SEC. Then the same with a first run that chose NONE.
     * Expected: the first run gets AUTO; the restart gets NONE (the robot moved during the first run: the autonomous' end pose is a
     * held-over pose now). Any PLAY uses it up. A new autonomous save is offered again.
     */
    @Test
    public void aRestartedTeleOpIsNotOfferedTheAutonomousPoseAgain() {
        PoseStore.save(AUTO, Alliance.RED, Side.AUDIENCE, true, 100 * SEC);
        StartChoice first = new StartChoice();
        first.refresh(105 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertSame(AUTO, first.atPlay(110 * SEC, MAX_AGE, Alliance.RED, PLACE));

        StartChoice restart = new StartChoice();
        restart.refresh(125 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.NONE, restart.option());
        assertFalse(restart.autoAvailable());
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
}
