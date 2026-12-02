package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;

/**
 * Checks the jam-clearing settings (hold a button to run the indexer or shooter wheel slowly backward):
 * the reverse power must be slow, and the buttons must not be used for anything else.
 */
public class UnjamControlsTest {

    /**
     * Situation: the shipped constants.
     * Expected: both reverse powers are above zero and at most {@code Controls.UNJAM_MAX_POWER}, so they run but stay slow.
     */
    @Test
    public void bothReversePowersAreSlowButRun() {
        double limit = Controls.UNJAM_MAX_POWER;
        double indexer = BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER;
        double wheel = BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER;
        assertTrue("the indexer reverse power must be above 0: " + indexer, indexer > 0.0);
        assertTrue("the indexer reverse power must be slow (at most " + limit + "): " + indexer, indexer <= limit);
        assertTrue("the shooter reverse power must be above 0: " + wheel, wheel > 0.0);
        assertTrue("the shooter reverse power must be slow (at most " + limit + "): " + wheel, wheel <= limit);
    }

    /**
     * Situation: the shipped button choices.
     * Expected: the two jam buttons differ from each other and from the shoot, HIVE-toggle and heading-reset buttons.
     */
    @Test
    public void theJamButtonsAreNotUsedForAnythingElse() {
        Button indexer = Controls.UNJAM_INDEXER_BUTTON;
        Button shooter = Controls.UNJAM_SHOOTER_BUTTON;
        assertNotEquals("the two jam buttons must differ", indexer, shooter);
        for (Button b : new Button[]{indexer, shooter}) {
            assertNotEquals(b + " is also the shoot button", Controls.SHOOT_BUTTON, b);
            assertNotEquals(b + " is also the HIVE toggle button", Controls.TOGGLE_HIVE_BUTTON, b);
            assertNotEquals(b + " is also the heading zero button", Controls.HEADING_RESET_BUTTON, b);
        }
    }

    /**
     * Situation: the constants checker that runs when the TeleOp starts.
     * Expected: it reports no error about the jam-clearing settings.
     */
    @Test
    public void theStartupCheckAcceptsTheShippedJamSettings() {
        ConstantsCheck.Report report = ConstantsCheck.run();
        for (String error : report.errors) {
            assertTrue("unexpected constants error: " + error, !error.contains("UNJAM") && !error.contains("jam-clearing")
                    && !error.contains("FEEDER_REVERSE_POWER"));
        }
    }
}
