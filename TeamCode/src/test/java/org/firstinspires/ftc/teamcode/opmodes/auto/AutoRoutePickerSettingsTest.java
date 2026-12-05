package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;

/**
 * Auto Route Picker at PLAY: a shot table edited on the laptop after INIT (Kinetic only checks each number is 0 to 2800) must
 * refuse the route with a reason, not crash start().
 */
public class AutoRoutePickerSettingsTest {
    private static final double[][] TABLE = BioBuzzConstants.Shooter.SHOT_TABLE;

    @After
    public void restore() {
        BioBuzzConstants.Shooter.SHOT_TABLE = TABLE;
    }

    /** Situation: the shipped settings. Expected: no refusal at PLAY. */
    @Test
    public void shippedSettingsAreNotRefused() {
        assertEquals("", AutoRoutePicker.settingsRefusal());
    }

    /**
     * Situation: after INIT a row {0, 1300} is added (every number is in Kinetic's 0..2800 range).
     * Expected: building the runner throws (what used to crash PLAY), and the PLAY check refuses with the shot table named.
     */
    @Test
    public void aBadShotTableEditedAfterInitIsRefused() {
        BioBuzzConstants.Shooter.SHOT_TABLE = new double[][]{{0.0, 1300.0}, {30.0, 1300.0}, {43.0, 1300.0}};
        try {
            new RouteExecutor(RemovedRoutes.wallShootPark().analyze());
            fail("a bad shot table must not build a runner");
        } catch (IllegalArgumentException expected) {
            // start() catches this too and refuses the route
        }
        String why = AutoRoutePicker.settingsRefusal();
        assertTrue(why, why.contains("SHOT_TABLE"));
    }

    /** Situation: rows out of range order, then an empty table. Expected: both refused. */
    @Test
    public void unsortedOrEmptyTablesAreRefused() {
        BioBuzzConstants.Shooter.SHOT_TABLE = new double[][]{{43.0, 1300.0}, {30.0, 1300.0}};
        assertTrue(AutoRoutePicker.settingsRefusal().contains("SHOT_TABLE"));
        BioBuzzConstants.Shooter.SHOT_TABLE = new double[0][];
        assertTrue(AutoRoutePicker.settingsRefusal().contains("SHOT_TABLE"));
    }
}
