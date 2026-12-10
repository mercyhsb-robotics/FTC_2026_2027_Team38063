package org.firstinspires.ftc.teamcode.logic.input;

/** Remembers if a button was down on the previous loop, so a press counts once. Use one per button. */
public final class ButtonPress {
    private boolean previous;

    /** Starts as "not held". */
    public ButtonPress() {
        this(false);
    }

    /** @param heldAtStart true = a button already down at the first call does not count until it is let go */
    public ButtonPress(boolean heldAtStart) {
        previous = heldAtStart;
    }

    /** Call once per loop. True only on the loop where the button goes from up to down. */
    public boolean pressed(boolean down) {
        boolean edge = down && !previous;
        previous = down;
        return edge;
    }
}
