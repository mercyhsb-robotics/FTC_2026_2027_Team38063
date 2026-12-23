package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.topic;

import com.kinetic.Kinetic;

import org.junit.After;
import org.junit.Test;

/** Tests the status line DashboardSetup sends at startup (brief item 11): the INIT settings check, nothing in competition mode. */
public class DashboardSetupTest {
    @After
    public void restore() {
        Kinetic.competitionMode(false);
    }

    /** The shipped settings (ConstantsDisciplineTest: no errors): "Settings check passed", level ok. */
    @Test
    public void theShippedSettingsSendAPassedLine() {
        DashboardSetup.sendSettingsStatus();
        assertEquals("Settings check passed", topic("Robot/Status").value());
        assertEquals("ok", topic("Robot/StatusLevel").value());
    }

    /** Competition mode on: the status line is not written. */
    @Test
    public void competitionModeSendsNothing() {
        DashboardSetup.sendSettingsStatus();
        long before = topic("Robot/Status").writeCount();
        Kinetic.competitionMode(true);
        DashboardSetup.sendSettingsStatus();
        assertEquals(before, topic("Robot/Status").writeCount());
    }
}
