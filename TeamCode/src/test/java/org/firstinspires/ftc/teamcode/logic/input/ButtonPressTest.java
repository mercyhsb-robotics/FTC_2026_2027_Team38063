package org.firstinspires.ftc.teamcode.logic.input;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Tests {@link ButtonPress}: a held button counts once, on the loop it goes down. */
public class ButtonPressTest {
    /**
     * Situation: up, down, held, up, down again.
     * Expected: true only on the two loops where the button goes down.
     */
    @Test
    public void aPressCountsOnceUntilReleased() {
        ButtonPress b = new ButtonPress();
        assertFalse(b.pressed(false));
        assertTrue(b.pressed(true));
        assertFalse(b.pressed(true));
        assertFalse(b.pressed(false));
        assertTrue(b.pressed(true));
    }

    /**
     * Situation: made with heldAtStart = true, and the button is down at the first call.
     * Expected: no press until it is let go and pressed again.
     */
    @Test
    public void aButtonHeldAtStartNeedsARelease() {
        ButtonPress b = new ButtonPress(true);
        assertFalse(b.pressed(true));
        assertFalse(b.pressed(false));
        assertTrue(b.pressed(true));
    }
}
