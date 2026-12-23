package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.AutoShoot;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Tags;
import org.firstinspires.ftc.teamcode.config.AutoPlanning.Checker;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto;

/** The ranges and rules of the fixed constants: only a code change can break them, so a test guards them instead of the INIT check. */
public class FixedSettingsTest {
    /** Stands for "above 0". */
    private static final double SOME = 1e-6;
    private static final double ANY = Double.POSITIVE_INFINITY;

    /** Group.NAME, lowest, highest. */
    private static final Object[][] RANGES = {
            {"Shooter.AT_SPEED_FLOOR_TPS", 0.0, ANY},
            {"Shooter.AT_SPEED_RISE_SEC", 0.0, ANY},
            {"Shooter.AT_SPEED_FALL_SEC", 0.0, ANY},
            {"Shooter.FEED_SECONDS_PER_SHOT", SOME, ANY},
            {"Shooter.AFTER_FLOWER_FIRST_BALL_EXTRA_SEC", 0.0, 3.0},
            {"Shooter.AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC", 0.7, 3.0},
            {"Shovel.COLLECT_WIGGLE_STALL_SEC", 0.05, 2.0},
            {"Shovel.COLLECT_PROGRESS_IN", 0.01, 1.0},
            {"Shovel.COLLECT_STALL_SEC", 0.05, 2.0},
            {"Shovel.COLLECT_CENTER_MIN_POWER", 0.0, 0.2},
            {"Shovel.STOW_TIMEOUT_SEC", 0.5, 10.0},
            {"Shovel.V2_EXTEND_SEC", 0.05, 2.0},
            {"Shovel.V2_COLLECT_JOG_DEG", 0.0, 90.0},
            {"Shovel.V2_COLLECT_JOG_COUNT", 0.0, 4.0},
            {"Shovel.V2_COLLECT_JOG_HALF_SEC", 0.05, 1.0},
            {"Shovel.V2_COLLECT_WIGGLE_IN", 0.0, 4.0},
            {"Shovel.V2_COLLECT_WIGGLE_COUNT", 1.0, 4.0},
            {"Shovel.V2_COLLECT_SIDE_WIGGLE_IN", 0.0, 3.0},
            {"CameraServo.GAP_MAX_SEC", SOME, ANY},
            {"CameraServo.MAX_FRAME_AGE_SEC", SOME, ANY},
            {"Driving.BIOBUZZROBOT_STICK_DEADBAND", 0.0, 0.99},
            {"Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING", 0.0, 1.0},
            {"Auto.ODOMETRY_FIX_MAX_IN", 0.0, 24.0},
            {"Auto.ODOMETRY_FIX_STILL_IN_S", 0.1, 10.0},
            {"Auto.ODOMETRY_FIX_STILL_DEG_S", 1.0, 60.0},
            {"Auto.GARDEN_WALL_STALL_SEC", 0.05, 0.5},
            {"Auto.GARDEN_SEAT_SPINUP_SEC", 0.0, 1.0},
            {"Auto.GARDEN_SEAT_STRAFE_POWER", 0.1, 0.5},
            {"Auto.GARDEN_SEAT_MAX_CORRECTION_IN", 0.0, 8.0},
            {"Auto.GARDEN_SIDE_PRESS_IN", 0.0, 1.0},
            {"Auto.TIP_SETTLE_PLAN_SEC", 0.0, ANY},
            {"Auto.BALL_FLIGHT_SEC", SOME, ANY},
            {"Auto.TIP_STOP_LATENCY_SEC", 0.0, ANY},
            {"AutoShoot.SHOOT_CONE_STEP_DEG", SOME, ANY},
            {"AutoShoot.SHOOT_RANGE_STEP_IN", SOME, ANY},
            {"AutoShoot.ALIGN_POS_TOL_IN", SOME, ANY},
            {"AutoShoot.ALIGN_HEADING_TOL_DEG", SOME, ANY},
            {"AutoShoot.DRIVER_OVERRIDE_STICK", SOME, 1.0},
            {"AutoShoot.PATH_SWEEP_STEP_DEG", SOME, ANY},
            {"AutoShoot.PATH_SWEEP_MIN_STEP_IN", SOME, AutoShoot.PATH_SWEEP_STEP_IN},
            {"AutoShoot.PATH_SWEEP_TOLERANCE_IN", 0.0, AutoShoot.WALL_CLEARANCE_IN - SOME},
            {"AutoShoot.PATH_MAX_TURN_DEG_PER_IN", SOME, ANY},
            {"AutoShoot.PATH_TURN_SETTLE_IN", 0.0, ANY},
            {"AutoShoot.PATH_DETOUR_ANGLE_STEP_DEG", SOME, ANY},
            // at most the hand-off heading error would turn every approach into a new one
            {"AutoShoot.REAPPROACH_HEADING_DEG", AutoShoot.APPROACH_HANDOFF_DEG + SOME, 180.0},
            {"AutoShoot.PRESPIN_MAX_RANGE_IN", 0.0, 144.0},
            {"Park.ARRIVE_IN", SOME, ANY},
            {"Park.ARRIVE_DEG", SOME, ANY},
            {"Park.ARRIVE_SPEED_IN_S", SOME, ANY},
            {"Park.GRID_STEP_IN", SOME, ANY},
            {"Park.HEADING_STEP_DEG", SOME, ANY},
            {"Park.MAX_ROUTE_CHECKS", 1.0, ANY},
            {"Tags.TAG_MIN_RANGE_IN", 0.0, Tags.TAG_MAX_RANGE_IN - SOME},
            {"Tags.HIVE_CONFIRM_FRAMES", 1.0, ANY},
            {"Tags.TS_DISTRUST_AFTER_REPLIES", 1.0, ANY},
            {"Positioning.POSITION_FILTER_ALPHA", SOME, 1.0},
            {"Positioning.HEADING_OUTLIER_FRAMES", 2.0, ANY},
            {"Positioning.FIRST_LOCK_FRAMES", 2.0, ANY},
            {"Positioning.HEADING_OUTLIER_DEG", SOME, ANY},
            {"Positioning.POSITION_OUTLIER_IN", SOME, ANY},
            {"Positioning.FIRST_LOCK_AGREE_IN", SOME, ANY},
            {"Positioning.FIRST_LOCK_AGREE_DEG", SOME, ANY},
            {"Checker.PARK_MIN_OVERLAP_IN", SOME, ANY},
            {"Checker.START_SEARCH_STEP_IN", SOME, ANY},
            {"Checker.START_SEARCH_MAX_VALIDATIONS", 1.0, ANY},
            {"Checker.START_SEARCH_TIE_SEC", 0.0, ANY},
            {"Checker.START_PLACEMENT_MARGIN_IN", 0.0, 3.0},
            {"Checker.START_PLACEMENT_MARGIN_DEG", 0.0, 15.0},
            {"Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG", 0.0, 44.9},
            {"Diagram.RENDER_START_BAND_THICKNESS_IN", SOME, 17.9},
            {"Diagram.RENDER_START_BAND_OPACITY", SOME, 1.0},
    };

    private static double valueOf(String name) throws Exception {
        String[] parts = name.split("\\.");
        for (Class<?> file : new Class<?>[]{BioBuzzConstants.class, AutoAimSettings.class, AutoPlanning.class}) {
            for (Class<?> group : file.getDeclaredClasses()) {
                if (group.getSimpleName().equals(parts[0])) {
                    Field f = group.getField(parts[1]);
                    return ((Number) f.get(null)).doubleValue();
                }
            }
        }
        throw new AssertionError("no group " + parts[0]);
    }

    @Test
    public void everyFixedSettingIsInItsRange() throws Exception {
        for (Object[] row : RANGES) {
            double v = valueOf((String) row[0]);
            assertTrue(row[0] + " (" + v + ") must be " + row[1] + " to " + row[2], v >= (Double) row[1] && v <= (Double) row[2]);
        }
    }

    /** The Limelight accepts 1 to 250 pictures per second. */
    @Test
    public void hardwareAndGameNumbersFit() {
        assertTrue(HardwareNames.POLL_RATE_HZ >= 1 && HardwareNames.POLL_RATE_HZ <= 250);
        assertTrue("rule: at most 4 POLLEN", GameRules.POLLEN_CAPACITY >= 1 && GameRules.POLLEN_CAPACITY <= 4);
        assertTrue("what falls out of a tipped cell lands past its mouth", GameRules.TIP_SPILL_REACH_IN > FieldGeometry.DOWN_CELL_PLAN_OUT_FAR_IN);
        assertTrue(GameRules.TIP_SPILL_MARGIN_IN >= 0.0 && GameRules.TIP_FALL_WINDOW_SEC >= 0.0);
        double steps = 90.0 / Checker.START_SEARCH_HEADING_STEP_DEG;
        assertEquals("the start search must try the straight headings", Math.rint(steps), steps, 1e-9);
        assertEquals("the Shooter Tuner slider", BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS, DiagnosticsSettings.SHOOTER_TUNER_MAX_TPS, 0.0);
        assertTrue(DiagnosticsSettings.SHOOTER_TUNER_MAX_RANGE_IN >= FieldGeometry.SIZE_IN);
    }

    /** The GARDEN seat has time to spin up, slide 0.2 s and stall, and the plan is not longer than the robot ever slides. */
    @Test
    public void theGardenSeatTimesFit() {
        assertTrue(Auto.GARDEN_SEAT_TIMEOUT_SEC == 0.0
                || Auto.GARDEN_SEAT_TIMEOUT_SEC >= Auto.GARDEN_SEAT_SPINUP_SEC + Auto.GARDEN_WALL_STALL_SEC + 0.2);
        assertTrue(Auto.GARDEN_SEAT_PLAN_SEC <= Auto.GARDEN_SEAT_TIMEOUT_SEC);
    }

    /** Tiles cover the floor, the red cell is in the red half of the HIVE, every FLOWER is on a wall and the zone touches the red wall. */
    @Test
    public void theFieldNumbersFitEachOther() {
        double size = FieldGeometry.SIZE_IN;
        double tiled = FieldGeometry.TILE_PITCH_IN * FieldGeometry.TILES_PER_SIDE;
        assertTrue(tiled <= size + 0.01 && size - tiled <= 2.0);
        double halfOpening = FieldGeometry.CELL_OPENING_WIDTH_IN / 2.0;
        assertTrue(FieldGeometry.RED_HIVE_AXIS_X_IN - halfOpening >= FieldGeometry.CENTER_IN - FieldGeometry.HIVE_FRAME_WIDTH_X_IN / 2.0 - 0.01);
        assertTrue(FieldGeometry.RED_HIVE_AXIS_X_IN + halfOpening <= FieldGeometry.CENTER_IN + 0.01);
        for (double[] c : FieldGeometry.FLOWER_CENTERS_IN) {
            double nearest = Math.min(Math.min(c[0], size - c[0]), Math.min(c[1], size - c[1]));
            assertEquals(FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN, nearest, 0.01);
        }
        assertEquals(0.0, FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, 0.01);
        assertTrue(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN > 0.0 && FieldGeometry.RED_LOADING_ZONE_X_MAX_IN < FieldGeometry.CENTER_IN);
        assertTrue(FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN >= 0.0 && FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN < FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN
                && FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN <= size);
        ConstantsCheck.Report cells = new ConstantsCheck.Report();
        ConstantsCheck.checkClusterGeometry(cells, FieldGeometry.UP_CELL_TAG_ROW_OUT_IN, FieldGeometry.UP_CELL_TAG_ROW_Z_IN,
                FieldGeometry.UP_CELL_ORIGIN_OUT_IN, FieldGeometry.UP_CELL_ORIGIN_Z_IN, FieldGeometry.DOWN_CELL_TAG_ROW_OUT_IN,
                FieldGeometry.DOWN_CELL_TAG_ROW_Z_IN, FieldGeometry.HIVE_PIVOT_Z_IN, FieldGeometry.HIVE_TIP_ANGLE_DEG, FieldGeometry.CELL_TILT_DEG,
                FieldGeometry.TAG_ROW_BEHIND_CELL_FRONT_IN, FieldGeometry.CLUSTER_ORIGIN_ABOVE_STICKER_IN);
        assertEquals("[]", cells.errors.toString());
    }
}
