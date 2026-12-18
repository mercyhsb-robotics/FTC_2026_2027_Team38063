package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;

import com.kinetic.Kinetic;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.junit.After;
import org.junit.Test;

/** Tests the status line DashboardSetup sends at startup (brief item 11): the INIT settings check, nothing in competition mode. */
public class DashboardSetupTest {
    @After
    public void restore() {
        Kinetic.competitionMode(false);
    }

    private static Topic topic(String name) {
        Topic t = KineticCore.get().topics().get(name);
        assertNotNull(name + " was published", t);
        return t;
    }

    /** Situation: the shipped settings (ConstantsDisciplineTest: no errors). Expected: "Settings check passed", level ok. */
    @Test
    public void theShippedSettingsSendAPassedLine() {
        DashboardSetup.sendSettingsStatus();
        assertEquals("Settings check passed", topic("Robot/Status").value());
        assertEquals("ok", topic("Robot/StatusLevel").value());
    }

    /** Situation: competition mode on. Expected: the status line is not written. */
    @Test
    public void competitionModeSendsNothing() {
        DashboardSetup.sendSettingsStatus();
        long before = topic("Robot/Status").writeCount();
        Kinetic.competitionMode(true);
        DashboardSetup.sendSettingsStatus();
        assertEquals(before, topic("Robot/Status").writeCount());
    }
}
