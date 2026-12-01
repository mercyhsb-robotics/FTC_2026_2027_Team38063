package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * {@link StartChoice}, the TeleOp's start pose picked at INIT: default AUTO only when the autonomous left a pose for this alliance,
 * else NONE (a held-over or default start pose is never used unless the driver picks it).
 */
public class StartChoiceTest {
    private static final Pose2 AUTO = Pose2.ofDegrees(20.0, 100.0, 0.0);
    private static final Pose2 PLACE = Pose2.ofDegrees(58.9, 9.1, -90.0);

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
}
