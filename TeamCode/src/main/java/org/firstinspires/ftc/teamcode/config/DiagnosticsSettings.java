// RARELY changed: settings of the 00 Robot Check and Pinpoint Live test OpModes (their buttons are in Controls).
package org.firstinspires.ftc.teamcode.config;

/**
 * Settings of the test OpModes: the guided 00 Robot Check (RobotCheck) and Pinpoint Live (PinpointLive).
 */
public final class DiagnosticsSettings {
    private DiagnosticsSettings() {
    }

    /** 00 ROBOT CHECK (logic in logic/robotcheck/RobotCheck*.java). */
    public static final class RobotCheck {
        private RobotCheck() {
        }

        /** TUNE: presses are ignored this soon after the screen changes (s), so a double click skips nothing. */
        public static double BUTTON_LOCKOUT_SEC = 0.4;
        /** FIXED (safety): no motor or servo power in this OpMode may exceed this (0-1). */
        public static final double POWER_LIMIT = 0.6;

        // ---- step 1: battery, step 3: drive wheels ----
        /** TUNE: battery PASS at or above this (V), FAIL below BATTERY_FAIL_VOLTS (V), WARN between. */
        public static double BATTERY_PASS_VOLTS = 12.4;
        public static double BATTERY_FAIL_VOLTS = 11.0;
        /** TUNE: power (0-1) and time (s) of each wheel test. */
        public static double DRIVE_TEST_POWER = 0.25;
        public static double DRIVE_TEST_SEC = 0.6;

        // ---- step 4: Pinpoint odometry ----
        /** FIXED: push the robot forward one ruler length (in), within PINPOINT_PUSH_TOLERANCE_IN (in). */
        public static final double PINPOINT_PUSH_DISTANCE_IN = 12.0;
        public static double PINPOINT_PUSH_TOLERANCE_IN = 3.0;
        /** TUNE: more sideways drift than this in the push is a WARN (in). */
        public static double PINPOINT_PUSH_SIDEWAYS_MAX_IN = 3.0;
        /** TUNE: less movement than this = nothing moved (in). */
        public static double PINPOINT_NO_MOVEMENT_IN = 1.0;
        /** FIXED: turn the robot a quarter turn counter-clockwise (deg), within PINPOINT_TURN_TOLERANCE_DEG (deg). */
        public static final double PINPOINT_TURN_DEG = 90.0;
        public static double PINPOINT_TURN_TOLERANCE_DEG = 15.0;
        /** TUNE: less heading change than this = it did not turn (deg). */
        public static double PINPOINT_NO_TURN_DEG = 5.0;
        /** TUNE: more position drift than this in the turn is a WARN (in); check the pod offsets. */
        public static double PINPOINT_TURN_DRIFT_WARN_IN = 3.0;

        // ---- step 5: intake, step 6: flywheel, step 7: feeder ----
        /** TUNE: test power of the intake roller and of each corner servo (0-1). */
        public static double INTAKE_MOTOR_POWER = 0.4;
        public static double INTAKE_SERVO_POWER = 0.5;
        /** TUNE: run time of the roller, then of each corner servo (s). */
        public static double INTAKE_RUN_SEC = 1.5;
        /** TUNE: a flywheel never faster than this counts as not turning (ticks/s). */
        public static double FLYWHEEL_NOT_TURNING_TPS = 50.0;
        /** TUNE: feeder test power (0-1; same as Shooter.FEEDER_FORWARD_POWER today), forward then backward time (s). */
        public static double FEEDER_TEST_POWER = 0.3;
        public static double FEEDER_FORWARD_SEC = 1.0;
        public static double FEEDER_REVERSE_SEC = 0.5;

        // ---- step 8: Limelight, step 9: gamepad, step 10: summary ----
        /** TUNE: watch the camera this long (s) for at least LIMELIGHT_MIN_NEW_FRAMES new pictures. */
        public static double LIMELIGHT_CHECK_SEC = 1.0;
        public static int LIMELIGHT_MIN_NEW_FRAMES = 3;
        /** TUNE: time to hold a HIVE tag in front of the camera (s). */
        public static double LIMELIGHT_TAG_TIMEOUT_SEC = 20.0;
        /** FIXED (manual 9.9): lowest and highest HIVE AprilTag ID. */
        public static final int HIVE_TAG_ID_MIN = FieldGeometry.RED_REAR_BASE_TAG_ID;
        public static final int HIVE_TAG_ID_MAX = FieldGeometry.BLUE_REAR_BASE_TAG_ID + FieldGeometry.TAGS_PER_CLUSTER - 1;
        /** TUNE: the gamepad step ends by itself after this (s). */
        public static double GAMEPAD_TIMEOUT_SEC = 90.0;
        /** TUNE: summary lines shown at once. */
        public static int SUMMARY_LINES_PER_PAGE = 12;
    }

    /** PINPOINT LIVE (shows what the two odometry pods count while the robot is pushed by hand). */
    public static final class PinpointLive {
        private PinpointLive() {
        }

        /** FIXED (goBILDA data sheet): encoder ticks per mm of the 4-BAR and SWINGARM odometry pods. */
        public static final double FOUR_BAR_TICKS_PER_MM = 19.89436789;
        public static final double SWINGARM_TICKS_PER_MM = 13.26291192;
        /** TUNE: how far the student pushes the robot by hand (in), as in the Pedro tuners. */
        public static double PUSH_DISTANCE_IN = 48.0;
    }
}
