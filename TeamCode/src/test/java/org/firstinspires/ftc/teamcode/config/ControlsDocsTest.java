package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.StartChoice;

/**
 * The team docs must say what the code and the Driver Station really do with the buttons and the start pose.
 * Each test reads a doc as text and checks the sentence that keeps a student out of a known trap.
 */
public class ControlsDocsTest {
    /** Gamepad 2 joins with Menu + B. Menu + A on the second pad would take over gamepad 1 (driving). */
    @Test
    public void theDocsSayHowToConnectGamepad2WithoutTakingOverDriving() throws IOException {
        String controls = flat(read("docs/CONTROLS.md"));
        assertTrue(controls.contains("Gamepad 2 (optional, second person): press **Menu and B** together."));
        assertTrue(controls.contains("Never press Menu and A on the second pad: it takes over driving."));
        assertFalse("no plain 'press Menu and A' for every pad", controls.contains("To connect a gamepad, press **Menu and A** together on it."));
        String start = flat(read("docs/START_HERE.md"));
        assertTrue("match day step 5", start.contains("gamepad 2 (optional): press **Menu and B** together. Never press Menu and A on the second pad"));
    }

    /** The drive-mode switch is on Menu (START), so A or B pressed with it is the Driver Station's re-assign combo. */
    @Test
    public void theDocsWarnNotToPressAOrBWithMenu() throws IOException {
        assertEquals("the warning below assumes the drive-mode switch is on Menu", Button.START, Controls.DRIVE_MODE_BUTTON);
        String controls = flat(read("docs/CONTROLS.md"));
        assertTrue(controls.contains("Press Menu alone. Menu with A or B re-assigns the gamepad."));
        assertFalse("B must not be told to cancel park", controls.contains("cancels auto-score and park assist"));
    }

    /** The camera check's start place is centered on tile C1, the same as the Diagnostic's stated place and the anchor auto start. */
    @Test
    public void theCameraCheckSaysTheStatedPlaceIsTheStartPlace() throws IOException {
        assertEquals("the stated place is the middle of tile C1", TileGrid.centerX(2), AutoAimSettings.Positioning.DEFAULT_START_X_IN, 1e-9);
        assertEquals("facing the audience wall", -90.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG, 1e-9);
        String start = flat(read("docs/START_HERE.md"));
        assertTrue(start.contains("front touching the audience wall, centered on tile C1"));
        assertFalse("no tape-measure start words", start.contains("right edge 49.0 in from the red wall"));
        assertTrue(start.contains("The stated place is the middle of tile C1, the same as the start place, so dx should be about 0 in."));
    }

    /** AUTO is the default when the autonomous left a pose, and D-pad up steps NONE, AUTO, START PLACE. */
    @Test
    public void theDocsSayAutoIsAlreadyChosenAfterAnAutonomous() throws IOException {
        StartChoice c = new StartChoice();
        c.update(Pose2.ofDegrees(60, 30, 0), Pose2.ofDegrees(58, 9, -90));
        assertEquals("pre-selected after an autonomous", StartChoice.Option.AUTO, c.option());
        c.next();
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        c.next();
        assertEquals(StartChoice.Option.NONE, c.option());

        String age = String.format(Locale.US, "less than %.0f s ago, AUTO is already chosen", AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC);
        for (String doc : new String[]{"docs/CONTROLS.md", "docs/START_HERE.md", "docs/TEST_DAY.md"}) {
            String text = flat(read(doc));
            assertTrue(doc + " must say '" + age + "'", text.contains(age));
            assertTrue(doc + " must give the order", text.contains("the order is NONE, AUTO, START PLACE"));
        }
    }

    // ---- reading repo files

    /** A repo file as text (Gradle starts in TeamCode, an IDE may start in the repository root). */
    private static String read(String relativeToRepoRoot) throws IOException {
        File a = new File("../" + relativeToRepoRoot);
        File b = new File(relativeToRepoRoot);
        File use = a.exists() ? a : b;
        if (!use.exists()) {
            throw new AssertionError("Cannot find " + relativeToRepoRoot + " from " + new File(".").getAbsolutePath());
        }
        return new String(Files.readAllBytes(use.toPath()), StandardCharsets.UTF_8);
    }

    /** Text with whitespace runs turned into single spaces, so a wrapped sentence still matches. */
    private static String flat(String text) {
        return text.replaceAll("\\s+", " ");
    }
}
