package org.firstinspires.ftc.teamcode.autoshoot.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Tests the park assist settings and its button as the start-up check ({@link ConstantsCheck}) sees them.
 * A clash is two jobs on one button.
 */
public class ConstantsCheckParkTest {

    /** Every button the TeleOp already uses (as {@code ConstantsCheck.run} builds the list), and who uses it. */
    private final List<Button> others = new ArrayList<Button>();
    private final List<String> names = new ArrayList<String>();

    public ConstantsCheckParkTest() {
        add(BioBuzzConstants.Controls.SHOOT_BUTTON, "Controls.SHOOT_BUTTON");
        add(BioBuzzConstants.Controls.TOGGLE_HIVE_BUTTON, "Controls.TOGGLE_HIVE_BUTTON");
        add(BioBuzzConstants.Controls.HEADING_ZERO_BUTTON, "Controls.HEADING_ZERO_BUTTON");
        add(BioBuzzConstants.Controls.ALLIANCE_RED_BUTTON, "Controls.ALLIANCE_RED_BUTTON");
        add(BioBuzzConstants.Controls.ALLIANCE_BLUE_BUTTON, "Controls.ALLIANCE_BLUE_BUTTON");
        add(BioBuzzConstants.Controls.UNJAM_INDEXER_BUTTON, "Controls.UNJAM_INDEXER_BUTTON");
        add(BioBuzzConstants.Controls.UNJAM_SHOOTER_BUTTON, "Controls.UNJAM_SHOOTER_BUTTON");
        add(BioBuzzConstants.Controls.INTAKE_BUTTON, "Controls.INTAKE_BUTTON");
        for (Button fixed : BioBuzzConstants.Controls.FIXED_MANUAL_BUTTONS) {
            add(fixed, "a fixed manual control in BioBuzzRobot (" + fixed + ")");
        }
    }

    private void add(Button button, String name) {
        others.add(button);
        names.add(name);
    }

    private ConstantsCheck.Report checkButton(Button park) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkParkButton(r, park, others.toArray(new Button[0]), names.toArray(new String[0]));
        return r;
    }

    /**
     * Situation: the shipped settings.
     * Expected: the park button differs from every other TeleOp button; the start-up check has no error or warning about parking.
     */
    @Test
    public void theShippedParkButtonClashesWithNothing() {
        Button park = BioBuzzConstants.Controls.PARK_BUTTON;
        for (int i = 0; i < others.size(); i++) {
            assertNotEquals(park + " is also " + names.get(i), others.get(i), park);
        }
        assertTrue(checkButton(park).errors.toString(), checkButton(park).errors.isEmpty());
        ConstantsCheck.Report whole = ConstantsCheck.run();
        for (String e : whole.errors) {
            assertFalse(e, e.contains("PARK") || e.contains("Park"));
        }
        for (String w : whole.warnings) {
            assertFalse(w, w.contains("PARK") || w.contains("Park"));
        }
    }

    /**
     * Situation: the park button is set, one by one, to EACH button the TeleOp already uses.
     * Expected: an ERROR naming the park button and the other job each time (two for D-pad right, which has two jobs on purpose).
     */
    @Test
    public void aClashWithAnyOtherButtonIsAnError() {
        for (int i = 0; i < others.size(); i++) {
            ConstantsCheck.Report r = checkButton(others.get(i));
            int uses = 0;
            for (Button o : others) {
                if (o == others.get(i)) {
                    uses++;
                }
            }
            assertEquals(names.get(i) + ": " + r.errors, uses, r.errors.size());
            boolean named = false;
            for (String e : r.errors) {
                assertTrue(e, e.contains("Controls.PARK_BUTTON"));
                named |= e.contains(names.get(i));
            }
            assertTrue(names.get(i) + " must be named in " + r.errors, named);
        }
    }

    /**
     * Situation: the source text of {@code ConstantsCheck}.
     * Expected: it names every button of this test's list and the park button itself.
     */
    @Test
    public void theStartUpCheckKnowsEveryButtonThisTestKnows() throws java.io.IOException {
        String rel = "src/main/java/org/firstinspires/ftc/teamcode/autoshoot/core/ConstantsCheck.java";
        java.io.File file = new java.io.File(rel);
        if (!file.exists()) {
            file = new java.io.File("TeamCode/" + rel);
        }
        String src = new String(java.nio.file.Files.readAllBytes(file.toPath()), java.nio.charset.StandardCharsets.UTF_8);
        for (String name : new String[]{"SHOOT_BUTTON", "TOGGLE_HIVE_BUTTON", "HEADING_ZERO_BUTTON", "ALLIANCE_RED_BUTTON", "ALLIANCE_BLUE_BUTTON",
                "UNJAM_INDEXER_BUTTON", "UNJAM_SHOOTER_BUTTON", "FIXED_MANUAL_BUTTONS", "PARK_BUTTON"}) {
            assertTrue(name + " must be in the check", src.contains("Controls." + name));
        }
    }

    /**
     * Situation: the fixed manual buttons in the constants.
     * Expected: the list is empty (shoot and intake are triggers, the rest are settings); add a button here if the code reads it directly.
     */
    @Test
    public void theManualControlsReadNoFixedButtons() {
        assertEquals(0, BioBuzzConstants.Controls.FIXED_MANUAL_BUTTONS.length);
    }

    private static ConstantsCheck.Report settings(double minOverlap, double safe, double arriveIn, double arriveDeg, double arriveSpeed,
                                                  double grid, double headingStep, int checks, double zoneDepth, double clearance) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkParkSettings(r, minOverlap, safe, arriveIn, arriveDeg, arriveSpeed, grid, headingStep, checks, zoneDepth, clearance);
        return r;
    }

    /** Situation: the shipped park numbers. Expected: no error. */
    @Test
    public void theShippedSettingsPass() {
        ConstantsCheck.Report r = settings(BioBuzzConstants.Park.MIN_OVERLAP_IN, BioBuzzConstants.Auto.PARK_MIN_OVERLAP_IN,
                BioBuzzConstants.Park.ARRIVE_IN, BioBuzzConstants.Park.ARRIVE_DEG, BioBuzzConstants.Park.ARRIVE_SPEED_IN_S,
                BioBuzzConstants.Park.GRID_STEP_IN, BioBuzzConstants.Park.HEADING_STEP_DEG, BioBuzzConstants.Park.MAX_ROUTE_CHECKS,
                BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN - BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MIN_IN,
                BioBuzzConstants.AutoShoot.WALL_CLEARANCE_IN);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
    }

    /**
     * Situation: bad settings: depth over the 11.573 in zone, arrive tolerance zero or too big, zero steps, no route checks.
     * Expected: an ERROR each, naming the constant.
     */
    @Test
    public void settingsThatCannotWorkAreErrors() {
        double depth = BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MAX_IN - BioBuzzConstants.Auto.RED_LOADING_ZONE_X_MIN_IN;
        assertContains(settings(depth - 0.1, 3.0, 2.0, 10.0, 4.0, 1.0, 90.0, 150, depth, 0.25), "Park.MIN_OVERLAP_IN");
        assertContains(settings(4.0, 3.0, 2.0, 10.0, 4.0, 1.0, 90.0, 150, depth, 0.25), "Park.ARRIVE_IN");
        assertContains(settings(8.0, 3.0, 2.0, 10.0, 4.0, 0.0, 90.0, 150, depth, 0.25), "Park.GRID_STEP_IN");
        assertContains(settings(8.0, 3.0, 2.0, 10.0, 4.0, 1.0, 0.0, 150, depth, 0.25), "HEADING_STEP_DEG");
        assertContains(settings(8.0, 3.0, 2.0, 10.0, 4.0, 1.0, 90.0, 0, depth, 0.25), "MAX_ROUTE_CHECKS");
        assertContains(settings(8.0, 3.0, 0.0, 10.0, 4.0, 1.0, 90.0, 150, depth, 0.25), "ARRIVE_IN");
        assertContains(settings(0.0, 3.0, 2.0, 10.0, 4.0, 1.0, 90.0, 150, depth, 0.25), "MIN_OVERLAP_IN");
    }

    private static void assertContains(ConstantsCheck.Report r, String text) {
        assertFalse("expected an error about " + text, r.errors.isEmpty());
        boolean found = false;
        for (String e : r.errors) {
            found |= e.contains(text);
        }
        assertTrue(text + " must be named in " + r.errors, found);
    }
}
