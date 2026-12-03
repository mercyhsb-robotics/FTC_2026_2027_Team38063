package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;

import com.kinetic.core.KineticCore;

import org.junit.Test;

/** Trips when the Kinetic library copy changes, so every update gets the "After a Kinetic update" checklist. */
public class KineticVersionTest {
    /** Situation: the library copy in TeamCode. Expected: the version this code was last checked against. */
    @Test
    public void kineticVersionWasChecked() {
        assertEquals("Kinetic library changed: work through docs/KINETIC.md 'After a Kinetic update', then bump"
                        + " DashboardSetup.CHECKED_KINETIC_VERSION.",
                DashboardSetup.CHECKED_KINETIC_VERSION, KineticCore.VERSION);
    }
}
