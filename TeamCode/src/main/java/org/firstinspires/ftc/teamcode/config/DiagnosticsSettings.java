// RARELY changed: settings of the 00 Robot Check, Pinpoint Live and Shooter Tuner test OpModes (Robot Check buttons are in Controls; Shooter Tuner buttons are hard-wired in ShooterTuner).
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Settings of the test OpModes: the guided 00 Robot Check (RobotCheck), Pinpoint Live (PinpointLive), the Shooter Tuner sliders
 * and the shop bench tests of group "Bench" (Bench).
 */
public final class DiagnosticsSettings {
    private DiagnosticsSettings() {
    }

    /** Derived: top of the Shooter Tuner speed slider on Kinetic (ticks/s) = Shooter.FLYWHEEL_MAX_TPS. */
    public static final double SHOOTER_TUNER_MAX_TPS = BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS;
    /** FIXED: top of the Shooter Tuner range slider on Kinetic (in); about one field width. */
    public static final double SHOOTER_TUNER_MAX_RANGE_IN = 144.0;
    /** FIXED: Shooter Tuner slider steps: speed (ticks/s) and range (in). */
    public static final double SHOOTER_TUNER_SPEED_STEP_TPS = 10.0;
    public static final double SHOOTER_TUNER_RANGE_STEP_IN = 1.0;
    /** FIXED: Driver Station line in INIT of the match OpModes while Kinetic competition mode is OFF (text). */
    public static final String KINETIC_LINK_ON_LINE = "Kinetic laptop link ON: run 'Kinetic Competition Mode' before matches";

    /** 00 ROBOT CHECK (logic in logic/robotcheck/RobotCheck*.java). */
    public static final class RobotCheck {
        private RobotCheck() {
        }

        /** TUNE: presses are ignored this soon after the screen changes (s), so a double click skips nothing. */
        @KineticTunable(units = "s", min = 0)
        public static double BUTTON_LOCKOUT_SEC = 0.4;
        /** FIXED (safety): no motor or servo power in this OpMode may exceed this (0-1). */
        public static final double POWER_LIMIT = 0.6;

        // ---- step 1: battery, step 3: drive wheels ----
        /** TUNE: battery PASS at or above this (V, at least 12), FAIL below BATTERY_FAIL_VOLTS (V, above 0, at most 11.9), WARN between. */
        @KineticTunable(units = "V", min = 12)
        public static double BATTERY_PASS_VOLTS = 12.4;
        @KineticTunable(units = "V", min = 0.01, max = 11.9)
        public static double BATTERY_FAIL_VOLTS = 11.0;
        /** TUNE: power (0.01 to POWER_LIMIT) and time (s, at least 0.6 so the encoder check fits) of each wheel test. */
        @KineticTunable(min = 0.01, max = POWER_LIMIT)
        public static double DRIVE_TEST_POWER = 0.25;
        @KineticTunable(units = "s", min = 0.6)
        public static double DRIVE_TEST_SEC = 0.6;
        /**
         * TUNE: a wheel or intake roller encoder slower than this (ticks/s) while its motor has power = its encoder cable is not
         * reporting (that motor runs away in Manual TeleOp). Read only after ENCODER_CHECK_AFTER_SEC (s) of power, so it can start.
         */
        @KineticTunable(units = "ticks/s", min = 0.01)
        public static double ENCODER_SILENT_TPS = 20.0;
        /** TUNE: 0-0.5 s, so it always ends before the shortest wheel or roller test (0.6 s). */
        @KineticTunable(units = "s", min = 0, max = 0.5)
        public static double ENCODER_CHECK_AFTER_SEC = 0.3;

        // ---- step 4: Pinpoint odometry ----
        /** FIXED: push the robot forward one ruler length (in), within PINPOINT_PUSH_TOLERANCE_IN (in). */
        public static final double PINPOINT_PUSH_DISTANCE_IN = 12.0;
        public static double PINPOINT_PUSH_TOLERANCE_IN = 3.0;
        /** TUNE: more sideways drift than this in the push is a WARN (in). */
        public static double PINPOINT_PUSH_SIDEWAYS_MAX_IN = 3.0;
        /** TUNE: less movement than this = nothing moved (in, above 0). */
        @KineticTunable(units = "in", min = 0.01)
        public static double PINPOINT_NO_MOVEMENT_IN = 1.0;
        /** FIXED: turn the robot a quarter turn counter-clockwise (deg), within PINPOINT_TURN_TOLERANCE_DEG (deg). */
        public static final double PINPOINT_TURN_DEG = 90.0;
        public static double PINPOINT_TURN_TOLERANCE_DEG = 15.0;
        /** TUNE: less heading change than this = it did not turn (deg). */
        public static double PINPOINT_NO_TURN_DEG = 5.0;
        /** TUNE: more position drift than this in the turn is a WARN (in); check the pod offsets. */
        public static double PINPOINT_TURN_DRIFT_WARN_IN = 3.0;

        // ---- step 5: intake, step 6: flywheel, step 7: feeder ----
        /** TUNE: test power of the intake roller (0.01 to POWER_LIMIT). */
        @KineticTunable(min = 0.01, max = POWER_LIMIT)
        public static double INTAKE_MOTOR_POWER = 0.4;
        /** TUNE: run time of the roller (s, at least 0.6 so the encoder check fits). */
        @KineticTunable(units = "s", min = 0.6)
        public static double INTAKE_RUN_SEC = 1.5;
        /** TUNE: a flywheel never faster than this counts as not turning (ticks/s, above 0). */
        @KineticTunable(units = "ticks/s", min = 0.01)
        public static double FLYWHEEL_NOT_TURNING_TPS = 50.0;
        /** TUNE: feeder test power (0.01 to POWER_LIMIT; same as Shooter.FEEDER_FORWARD_POWER today), forward then backward time (s). */
        @KineticTunable(min = 0.01, max = POWER_LIMIT)
        public static double FEEDER_TEST_POWER = 0.3;
        @KineticTunable(units = "s", min = 0.01)
        public static double FEEDER_FORWARD_SEC = 1.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double FEEDER_REVERSE_SEC = 0.5;

        // ---- step 8: gate arm (it opens like a shot: Gate settings, waits Gate.OPEN_SEC to be fully open) ----
        /** TUNE: time (s) the arm stays fully open, then time (s) it stays closed before the question. */
        @KineticTunable(units = "s", min = 0.01)
        public static double GATE_OPEN_HOLD_SEC = 1.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double GATE_CLOSED_SEC = 1.0;

        // ---- step 9: shovel (it swings out like in a FLOWER collect: Shovel settings, waits Shovel.EXTEND_SEC to be fully out) ----
        /** TUNE: time (s) the shovel stays fully out (it must hold), then time (s) it stays stowed before the question. */
        @KineticTunable(units = "s", min = 0.01)
        public static double SHOVEL_HOLD_SEC = 2.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double SHOVEL_STOWED_SEC = 1.0;

        // ---- step 10: Limelight, step 11: gamepad, step 12: summary ----
        /** TUNE: watch the camera this long (s) for at least LIMELIGHT_MIN_NEW_FRAMES new pictures. */
        @KineticTunable(units = "s", min = 0.01)
        public static double LIMELIGHT_CHECK_SEC = 1.0;
        @KineticTunable(min = 1)
        public static int LIMELIGHT_MIN_NEW_FRAMES = 3;
        /** TUNE: time to hold a HIVE tag in front of the camera (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double LIMELIGHT_TAG_TIMEOUT_SEC = 20.0;
        /** FIXED (manual 9.9): lowest and highest HIVE AprilTag ID. */
        public static final int HIVE_TAG_ID_MIN = FieldGeometry.RED_REAR_BASE_TAG_ID;
        public static final int HIVE_TAG_ID_MAX = FieldGeometry.BLUE_REAR_BASE_TAG_ID + FieldGeometry.TAGS_PER_CLUSTER - 1;
        /** TUNE: the gamepad step ends by itself after this (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double GAMEPAD_TIMEOUT_SEC = 90.0;
        /** TUNE: summary lines shown at once (at least 4). 14 = a clean run (2 lines + 12 steps) fits on one screen. */
        @KineticTunable(min = 4)
        public static int SUMMARY_LINES_PER_PAGE = 14;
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

    /**
     * SHOP BENCH tests (group "Bench", opmodes/bench): can one Control Hub read a SECOND Limelight 3A? Stock tools only; nothing on
     * the hub is changed, so a reboot restores stock. No motor or servo is commanded.
     */
    public static final class Bench {
        private Bench() {
        }

        /** FIXED: name of the second camera in Configure Robot, if the RC app's scan finds it (method 0, fully stock). */
        public static final String LL2_DEVICE_NAME = "limelight2";
        /** VERIFY: address of LL #1 (Limelight docs: a 3A with USB ID 0 is 172.29.0.1). Used only for the subnet log and a control GET. */
        public static String LL1_IP = "172.29.0.1";
        /** VERIFY: address of LL #2, set in its web UI (Limelight docs pair USB ID 1 with 172.29.1.1). */
        public static String LL2_IP = "172.29.1.1";
        /** FIXED (Limelight3A SDK source): the camera's HTTP port, for both cameras. */
        public static final int LL2_PORT = 5807;
        /** FIXED (Limelight3A SDK source): connected = a reply within this time (ms), as Limelight3A.isConnected(). */
        public static final int CONNECTED_MS = 250;

        /** TUNE: length of the FL-CP-1 run after PLAY (min). */
        @KineticTunable(units = "min", min = 0.1, whileRunning = false)
        public static double RUN_MINUTES = 10.0;
        /** TUNE: how often each camera is polled (Hz, 1-250; read at INIT). The match code uses HardwareNames.POLL_RATE_HZ. */
        @KineticTunable(units = "Hz", min = 1, max = 250, whileRunning = false)
        public static int POLL_HZ = 100;
        /** TUNE: how often the bench looks at a camera's latest result (Hz, 1-500), above POLL_HZ so no frame is missed. */
        @KineticTunable(units = "Hz", min = 1, max = 500, whileRunning = false)
        public static int SAMPLE_HZ = 200;
        /** TUNE: a gap between new frames longer than this is a dropout (ms). */
        @KineticTunable(units = "ms", min = 1, whileRunning = false)
        public static double DROPOUT_MS = 250.0;
        /** TUNE: PASS allows at most this many dropouts per camera. */
        @KineticTunable(min = 0)
        public static int MAX_DROPOUTS = 0;
        /** TUNE: PASS needs each camera connected at least this share of the run (0-1). */
        @KineticTunable(min = 0, max = 1)
        public static double MIN_CONNECTED_FRACTION = 0.999;
        /** TUNE: a summary line goes to the log this often during the run (s). */
        @KineticTunable(units = "s", min = 1)
        public static double LOG_EVERY_SEC = 30.0;
        /**
         * TUNE: DS link check: a gap between two gamepad packets longer than this is the driver resting, not the link (s). The
         * Driver Station sends a gamepad only when it changes, so only gaps while a stick is moving are timed.
         */
        @KineticTunable(units = "s", min = 0.1, whileRunning = false)
        public static double GAMEPAD_IDLE_SEC = 1.0;

        /** TUNE: INIT probe timeouts (ms): connect, then read. Longer than in the run, so a slow first reply still counts. */
        @KineticTunable(units = "ms", min = 1, whileRunning = false)
        public static int PROBE_CONNECT_TIMEOUT_MS = 500;
        @KineticTunable(units = "ms", min = 1, whileRunning = false)
        public static int PROBE_READ_TIMEOUT_MS = 1000;
        /** TUNE: timeout of each run poll (ms), connect and read; the SDK uses 100 ms. */
        @KineticTunable(units = "ms", min = 1, whileRunning = false)
        public static int POLL_TIMEOUT_MS = 100;
        /** TUNE: while LL #2 is not reached, INIT tries all methods again this often (s); a camera needs about 20 s to boot. */
        @KineticTunable(units = "s", min = 1)
        public static double PROBE_RETRY_SEC = 5.0;
        /** TUNE: a read-only listing command ("ip addr") is stopped after this (ms); its lines kept in the log (at most). */
        @KineticTunable(units = "ms", min = 1)
        public static int EXEC_TIMEOUT_MS = 2000;
        @KineticTunable(min = 1)
        public static int EXEC_MAX_LINES = 80;
        /** TUNE: at STOP, wait at most this long for the bench threads to end (ms); short, so STOP stays quick. */
        @KineticTunable(units = "ms", min = 0, max = 500)
        public static int STOP_WAIT_MS = 200;
        /** TUNE: biggest HTTP reply read (bytes); a /results reply is a few kB. */
        @KineticTunable(units = "bytes", min = 1024, whileRunning = false)
        public static int MAX_REPLY_BYTES = 262144;

        // ---- "Bench: Pipeline Switch" (rear AprilTag backup design: one camera switches between a ball and a tag pipeline)
        /**
         * TUNE: the camera the Pipeline Switch bench uses (read at INIT): 1 = LL #1, the configured "limelight"; 2 = LL #2, the
         * configured LL2_DEVICE_NAME, else the SDK class at LL2_IP (works only if plain routing reaches it, FL-CP-1 method a).
         * On LL #1 only the POSE and REAR checks run (tag pipeline = the match pipeline), unless ALLOW_LL1_PIPELINE_CHANGES.
         */
        @KineticTunable(min = 1, max = 2, whileRunning = false)
        public static int SWITCH_CAMERA = 2;
        /**
         * TUNE: false = the Pipeline Switch and Python benches refuse (FAIL line, no request sent) anything that moves LL #1, the
         * match camera, off the match pipeline or sends it Python inputs. True only with a mentor's OK (bench procedure).
         */
        @KineticTunable(whileRunning = false)
        public static boolean ALLOW_LL1_PIPELINE_CHANGES = false;
        /** VERIFY: index of the ball (Python) pipeline in the camera's web UI (the plan's P0, switched away from the tags). */
        @KineticTunable(min = 0, max = 9, whileRunning = false)
        public static int BALL_PIPELINE = 1;
        /** VERIFY: index of the AprilTag pipeline, set up for MegaTag2 in the web UI; the match code's HardwareNames.PIPELINE_INDEX. */
        @KineticTunable(min = 0, max = 9, whileRunning = false)
        public static int TAG_PIPELINE = HardwareNames.PIPELINE_INDEX;
        /** TUNE: switch requests in one run, ball and tag in turn (FL-CP-4: 100); the run always ends on the tag pipeline. */
        @KineticTunable(min = 2, max = 1000, whileRunning = false)
        public static int SWITCHES = 100;
        /** TUNE: a switch times out when no frame of the new pipeline comes this long after the request (ms). */
        @KineticTunable(units = "ms", min = 50, max = 15000, whileRunning = false)
        public static int SETTLE_TIMEOUT_MS = 1000;
        /** TUNE: the same for the first switch into the ball pipeline, a possible cold start of the Python script (ms). */
        @KineticTunable(units = "ms", min = 50, max = 15000, whileRunning = false)
        public static int COLD_SETTLE_TIMEOUT_MS = 5000;
        /** TUNE: switch requests a second (Hz); 2 Hz = one every 0.5 s, the planned top rate (FL-CP-4). */
        @KineticTunable(units = "Hz", min = 0.1, max = 20, whileRunning = false)
        public static double SWITCH_HZ = 2.0;
        /** TUNE: while the tag pipeline runs, the hub IMU yaw goes to the camera this often for MegaTag2 (Hz, 20-50 planned). */
        @KineticTunable(units = "Hz", min = 1, max = 100, whileRunning = false)
        public static double ORIENT_HZ = 30.0;
        /** TUNE: PASS needs p95 of request-to-first-new-pipeline-frame at or below this (ms; FL-CP-4 card estimate). */
        @KineticTunable(units = "ms", min = 1)
        public static double PASS_P95_MS = 150.0;
        /** TUNE: frames of one tag recorded per pose check sample. */
        @KineticTunable(min = 1, max = 1000, whileRunning = false)
        public static int POSE_FRAMES = 30;
        /** TUNE: a pose check sample gives up when the frames have not come in this time (s). */
        @KineticTunable(units = "s", min = 1, max = 120, whileRunning = false)
        public static double POSE_TIMEOUT_SEC = 10.0;
        /** FIXED (pose check card): the tape-measured camera-to-tag distances the D-pad steps through (m). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final double[] POSE_TAPE_M = {1.0, 2.0, 3.0};
        /**
         * TUNE: the robot's heading in the Limelight field map while on the bench (deg). The yaw sent for MegaTag2 = this plus the
         * hub IMU's turn since PLAY; compare it with the MegaTag1 yaw in the log.
         */
        @KineticTunable(units = "deg", min = -180, max = 180, whileRunning = false)
        public static double BENCH_FIELD_YAW_DEG = 0.0;
        /** FIXED (README camera setup): the Limelight marker size of the printed 36h11 tags (mm), shown on the pose check screen. */
        public static final double TAG_MARKER_MM = 82.55;

        // ---- "Bench: Pipeline Switch", REAR TAG mode (FL-CP-5): the camera clamped at the rear lens height and pitch, facing a HIVE tag
        /** TUNE: lens height above the floor at the clamp (mm); the plan's rear lens is at 410 mm. Logged with every mark. */
        @KineticTunable(units = "mm", min = 0, max = 1000, whileRunning = false)
        public static double REAR_LENS_HEIGHT_MM = 410.0;
        /** TUNE: camera pitch at the clamp (deg, + = up), set with a phone inclinometer; the plan's decision CP-3 is 5 deg up. */
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false)
        public static double REAR_PITCH_DEG = 5.0;
        /** FIXED (FL-CP-5 card): the tape-measured slant ranges, lens to tag center, the D-pad up/down steps through (m). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final double[] REAR_SLANT_M = {1.0, 1.6, 2.0, 2.6};
        /** FIXED (FL-CP-5 card): the angles off the tag normal the D-pad left/right steps through (deg). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final double[] REAR_ANGLE_DEG = {0.0, 30.0, 60.0};
        /** FIXED (FL-CP-5 card): the slant range of the PASS hint (m); one of REAR_SLANT_M. */
        public static final double REAR_HINT_SLANT_M = 2.0;
        /** TUNE: PASS hint: XY sigma at or below this at REAR_HINT_SLANT_M (mm; FL-CP-5 card estimate). */
        @KineticTunable(units = "mm", min = 1)
        public static double REAR_HINT_XY_SIGMA_MM = 30.0;
        /** VERIFY: the tag pipeline's picture size (px), only for the tag size from ta when a result has no corners. */
        @KineticTunable(units = "px", min = 1, max = 2000, whileRunning = false)
        public static int TAG_PICTURE_WIDTH_PX = 640;
        @KineticTunable(units = "px", min = 1, max = 2000, whileRunning = false)
        public static int TAG_PICTURE_HEIGHT_PX = 480;

        // ---- "Bench: Python Pipeline (FL-CP-2)": the rear-camera SnapScript limelight/snapscript/biobuzz_rear_balls.py
        /**
         * TUNE: the camera the Python Pipeline bench uses (read at INIT): 1 = LL #1, the configured "limelight"; 2 = LL #2, the
         * configured LL2_DEVICE_NAME, else the SDK class at LL2_IP (works only if plain routing reaches it, FL-CP-1 method a).
         * LL #1 is refused unless ALLOW_LL1_PIPELINE_CHANGES.
         */
        @KineticTunable(min = 1, max = 2, whileRunning = false)
        public static int PYTHON_CAMERA = 2;
        /** VERIFY: index of the Python SnapScript pipeline slot in the camera's web UI (bench procedure: slot 2). */
        @KineticTunable(min = 0, max = 9, whileRunning = false)
        public static int PYTHON_PIPELINE = 2;
        /** TUNE: how often the bench GETs /results itself for the whole llpython array (Hz); the SDK's getPythonOutput() keeps 32. */
        @KineticTunable(units = "Hz", min = 1, max = 100, whileRunning = false)
        public static double PY_GET_HZ = 20.0;
        /** TUNE: PASS needs at least this many new frames a second from the Python pipeline (plan estimate 20 to 45 fps). */
        @KineticTunable(units = "fps", min = 1)
        public static double PY_MIN_FPS = 20.0;
        /** TUNE: PASS needs p90 of capture + targeting + staleness at or below this (ms; plan estimate 25 to 50 ms). */
        @KineticTunable(units = "ms", min = 1)
        public static double PY_MAX_LATENCY_MS = 50.0;
        /** TUNE: PASS allows at most this many bad llpython arrays (wrong version, length or ids) after the sweep. */
        @KineticTunable(min = 0)
        public static int PY_MAX_BAD_ARRAYS = 0;
        /** TUNE: frames needed after the sweep before the rate and latency lines say PASS or FAIL. */
        @KineticTunable(min = 1, whileRunning = false)
        public static int PY_MIN_FRAMES = 100;
        /** FIXED (FL-CP-2 card): llpython lengths the length-cap sweep asks for (the planned layout is 98). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final int[] PY_SWEEP_LENGTHS = {8, 16, 32, 64, 98, 99, 128, 256, 512};
        /** TUNE: a sweep step gives up when no answer comes in this time (ms). */
        @KineticTunable(units = "ms", min = 100, max = 15000, whileRunning = false)
        public static int PY_SWEEP_TIMEOUT_MS = 3000;
        /** TUNE: frames ignored after each sweep request (may be from the length before), then frames in a row that prove a cap. */
        @KineticTunable(min = 0, max = 20, whileRunning = false)
        public static int PY_SWEEP_SKIP_FRAMES = 2;
        @KineticTunable(min = 1, max = 20, whileRunning = false)
        public static int PY_SWEEP_CONFIRM_FRAMES = 3;
        /** FIXED (FL-CP-2 card): the tape-measured distances, camera lens to the target, the D-pad steps through (m). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final double[] PY_MARK_M = {1.0, 2.0, 3.0, 4.0};
        /** TUNE: frames recorded per distance mark, and the most time a mark may take (s). */
        @KineticTunable(min = 1, max = 1000, whileRunning = false)
        public static int PY_MARK_FRAMES = 30;
        @KineticTunable(units = "s", min = 1, max = 120, whileRunning = false)
        public static double PY_MARK_TIMEOUT_SEC = 10.0;
        /** TUNE: the FLOWER box sent to the script (llrobot 0-3): two corners, tx0, ty0, tx1, ty1 (deg); all 0 = whole picture. */
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false)
        public static double PY_FLOWER_TX0_DEG = 0.0;
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false)
        public static double PY_FLOWER_TY0_DEG = 0.0;
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false)
        public static double PY_FLOWER_TX1_DEG = 0.0;
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false)
        public static double PY_FLOWER_TY1_DEG = 0.0;
    }
}
