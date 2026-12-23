// RARELY changed: settings of the test OpModes 00 Robot Check, Pinpoint Live and Shooter Tuner.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Settings of the test OpModes: the Shooter Tuner's Kinetic sliders, the guided 00 Robot Check (RobotCheck) and Pinpoint Live
 * (PinpointLive). Robot Check's buttons are in Controls; the Shooter Tuner's are fixed in ShooterTuner.
 */
public final class DiagnosticsSettings {
    private DiagnosticsSettings() {
    }

    /** Derived: top of the Shooter Tuner speed slider on Kinetic (ticks/s) = Shooter.FLYWHEEL_MAX_TPS. */
    public static final double SHOOTER_TUNER_MAX_TPS = BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS;
    /** FIXED: top of the Shooter Tuner range slider on Kinetic (in); about one field width. */
    public static final double SHOOTER_TUNER_MAX_RANGE_IN = 144.0;
    /** FIXED: Shooter Tuner speed slider step (ticks/s). */
    public static final double SHOOTER_TUNER_SPEED_STEP_TPS = 10.0;
    /** FIXED: Shooter Tuner range slider step (in). */
    public static final double SHOOTER_TUNER_RANGE_STEP_IN = 1.0;
    /** FIXED: Driver Station line in INIT of the match OpModes while Kinetic competition mode is OFF (text). */
    public static final String KINETIC_LINK_ON_LINE = "Kinetic link ON: run Competition Mode";

    /** 00 ROBOT CHECK (logic in logic/robotcheck/RobotCheck*.java). */
    @KineticTunable(label = "Robot Check",
            description = "Limits and step times of the guided 00 Robot Check, from the battery and wheels to the Limelight and gamepad.")
    public static final class RobotCheck {
        private RobotCheck() {
        }

        // ---- live on Kinetic ----
        /** TUNE: step 7 feeder test power (0.01 to POWER_LIMIT). */
        @KineticTunable(label = "Feeder test power", min = 0.01, max = RobotCheck.POWER_LIMIT,
                description = "Feeder power in step 7, forward and backward.")
        public static double FEEDER_TEST_POWER = 0.3;

        // ---- fixed ----
        /** TUNE: presses are ignored this soon after the screen changes (s), so a double click skips nothing. */
        public static final double BUTTON_LOCKOUT_SEC = 0.4;
        /** FIXED (safety): no motor or servo power in this OpMode may exceed this (0-1). */
        public static final double POWER_LIMIT = 0.6;

        // ---- step 1: battery, step 3: drive wheels ----
        /** TUNE: battery PASS at or above this (V); WARN down to BATTERY_FAIL_VOLTS. */
        public static final double BATTERY_PASS_VOLTS = 12.4;
        /** TUNE: battery FAIL below this (V). */
        public static final double BATTERY_FAIL_VOLTS = 11.0;
        /** TUNE: power of each wheel test (0.01 to POWER_LIMIT). */
        public static final double DRIVE_TEST_POWER = 0.25;
        /** TUNE: time of each wheel test (s, at least 0.6 so the encoder check fits). */
        public static final double DRIVE_TEST_SEC = 0.6;
        /** TUNE: an encoder slower than this under power = its cable is not reporting (ticks/s); that motor runs away in Manual TeleOp. */
        public static final double ENCODER_SILENT_TPS = 20.0;
        /** TUNE: the encoder is read after this much power (s, 0-0.5, before the shortest test ends). */
        public static final double ENCODER_CHECK_AFTER_SEC = 0.3;

        // ---- step 4: Pinpoint odometry ----
        /** FIXED: push the robot forward one ruler length (in). */
        public static final double PINPOINT_PUSH_DISTANCE_IN = 12.0;
        /** TUNE: allowed error of that push (in). */
        public static final double PINPOINT_PUSH_TOLERANCE_IN = 3.0;
        /** TUNE: more sideways drift than this in the push is a WARN (in). */
        public static final double PINPOINT_PUSH_SIDEWAYS_MAX_IN = 3.0;
        /** TUNE: less movement than this = nothing moved (in, above 0). */
        public static final double PINPOINT_NO_MOVEMENT_IN = 1.0;
        /** FIXED: turn the robot a quarter turn counter-clockwise (deg). */
        public static final double PINPOINT_TURN_DEG = 90.0;
        /** TUNE: allowed error of that turn (deg). */
        public static final double PINPOINT_TURN_TOLERANCE_DEG = 15.0;
        /** TUNE: less heading change than this = it did not turn (deg). */
        public static final double PINPOINT_NO_TURN_DEG = 5.0;
        /** TUNE: more position drift than this in the turn is a WARN (in); check the pod offsets. */
        public static final double PINPOINT_TURN_DRIFT_WARN_IN = 3.0;

        // ---- step 5: intake, step 6: flywheel, step 7: feeder ----
        /** TUNE: test power of the intake roller (0.01 to POWER_LIMIT). */
        public static final double INTAKE_MOTOR_POWER = 0.4;
        /** TUNE: run time of the roller (s, at least 0.6 so the encoder check fits). */
        public static final double INTAKE_RUN_SEC = 1.5;
        /** TUNE: a flywheel never faster than this counts as not turning (ticks/s, above 0). */
        public static final double FLYWHEEL_NOT_TURNING_TPS = 50.0;
        /** TUNE: feeder time forward in step 7 (s). */
        public static final double FEEDER_FORWARD_SEC = 1.0;
        /** TUNE: feeder time backward in step 7 (s). */
        public static final double FEEDER_REVERSE_SEC = 0.5;

        // ---- step 8: gate arm (it opens like a shot: Gate settings, waits Gate.OPEN_SEC to be fully open) ----
        /** TUNE: the arm stays fully open this long (s). */
        public static final double GATE_OPEN_HOLD_SEC = 1.0;
        /** TUNE: then closed this long before the question (s). */
        public static final double GATE_CLOSED_SEC = 1.0;

        // ---- step 9: shovel (it swings out like in a FLOWER collect: Shovel settings, waits Shovel.EXTEND_SEC to be fully out) ----
        /** TUNE: the shovel stays fully out this long (s); it must hold. */
        public static final double SHOVEL_HOLD_SEC = 2.0;
        /** TUNE: then stowed this long before the question (s). */
        public static final double SHOVEL_STOWED_SEC = 1.0;

        // ---- step 10: Limelight, step 11: gamepad, step 12: summary ----
        /** TUNE: watch the camera this long (s). */
        public static final double LIMELIGHT_CHECK_SEC = 1.0;
        /** TUNE: new pictures needed in that time. */
        public static final int LIMELIGHT_MIN_NEW_FRAMES = 3;
        /** TUNE: time to hold a HIVE tag in front of the camera (s). */
        public static final double LIMELIGHT_TAG_TIMEOUT_SEC = 20.0;
        /** FIXED (manual 9.9): lowest HIVE AprilTag ID. */
        public static final int HIVE_TAG_ID_MIN = FieldGeometry.RED_REAR_BASE_TAG_ID;
        /** FIXED (manual 9.9): highest HIVE AprilTag ID. */
        public static final int HIVE_TAG_ID_MAX = FieldGeometry.BLUE_REAR_BASE_TAG_ID + FieldGeometry.TAGS_PER_CLUSTER - 1;
        /** TUNE: the gamepad step ends by itself after this (s). */
        public static final double GAMEPAD_TIMEOUT_SEC = 90.0;
        /** TUNE: summary lines shown at once; 14 = a clean run (2 lines + 12 steps) fits. */
        public static final int SUMMARY_LINES_PER_PAGE = 14;
    }

    /** PINPOINT LIVE (shows what the two odometry pods count while the robot is pushed by hand). */
    @KineticTunable(label = "Pinpoint Live",
            description = "Hand-push test that shows what the two odometry pods count, with the motors off.")
    public static final class PinpointLive {
        private PinpointLive() {
        }

        /** FIXED (goBILDA data sheet): encoder ticks per mm of the 4-BAR odometry pod. */
        public static final double FOUR_BAR_TICKS_PER_MM = 19.89436789;
        /** FIXED (goBILDA data sheet): the same for the SWINGARM pod. */
        public static final double SWINGARM_TICKS_PER_MM = 13.26291192;
        /** TUNE: how far the student pushes the robot by hand (in), as in the Pedro tuners. */
        public static final double PUSH_DISTANCE_IN = 48.0;
    }
}
