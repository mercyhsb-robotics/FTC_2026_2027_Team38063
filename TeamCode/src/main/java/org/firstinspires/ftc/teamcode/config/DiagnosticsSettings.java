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
    @KineticTunable(label = "Robot Check",
            description = "Limits and step times of the guided 00 Robot Check, from the battery and wheels to the Limelight and gamepad.")
    public static final class RobotCheck {
        private RobotCheck() {
        }

        /** TUNE: presses are ignored this soon after the screen changes (s), so a double click skips nothing. */
        @KineticTunable(units = "s", min = 0,
                description = "Presses are ignored this long after the screen changes; raise it if a double click skips a step.")
        public static double BUTTON_LOCKOUT_SEC = 0.4;
        /** FIXED (safety): no motor or servo power in this OpMode may exceed this (0-1). */
        public static final double POWER_LIMIT = 0.6;

        // ---- step 1: battery, step 3: drive wheels ----
        /** TUNE: battery PASS at or above this (V, at least 12), FAIL below BATTERY_FAIL_VOLTS (V, above 0, at most 11.9), WARN between. */
        @KineticTunable(units = "V", min = 12,
                description = "Battery at or above this passes step 1; raising it demands a fuller battery for a PASS.")
        public static double BATTERY_PASS_VOLTS = 12.4;
        @KineticTunable(units = "V", min = 0.01, max = 11.9,
                description = "Battery below this fails step 1 and between it and the pass level warns; raising it fails more tired batteries.")
        public static double BATTERY_FAIL_VOLTS = 11.0;
        /** TUNE: power (0.01 to POWER_LIMIT) and time (s, at least 0.6 so the encoder check fits) of each wheel test. */
        @KineticTunable(min = 0.01, max = POWER_LIMIT,
                description = "Motor power of each drive wheel test in step 3 (0.01 to POWER_LIMIT); higher spins each wheel faster.")
        public static double DRIVE_TEST_POWER = 0.25;
        @KineticTunable(units = "s", min = 0.6,
                description = "How long each drive wheel runs in step 3; at least 0.6 s so the encoder check fits, longer makes the step slower.")
        public static double DRIVE_TEST_SEC = 0.6;
        /**
         * TUNE: a wheel or intake roller encoder slower than this (ticks/s) while its motor has power = its encoder cable is not
         * reporting (that motor runs away in Manual TeleOp). Read only after ENCODER_CHECK_AFTER_SEC (s) of power, so it can start.
         */
        @KineticTunable(units = "ticks/s", min = 0.01,
                description = "A powered wheel or roller encoder slower than this is reported as not reporting; raising it flags slow encoders too.")
        public static double ENCODER_SILENT_TPS = 20.0;
        /** TUNE: 0-0.5 s, so it always ends before the shortest wheel or roller test (0.6 s). */
        @KineticTunable(units = "s", min = 0, max = 0.5,
                description = "Encoder speed is read only after this much power time so the motor can start; it must end inside the 0.6 s test.")
        public static double ENCODER_CHECK_AFTER_SEC = 0.3;

        // ---- step 4: Pinpoint odometry ----
        /** FIXED: push the robot forward one ruler length (in), within PINPOINT_PUSH_TOLERANCE_IN (in). */
        public static final double PINPOINT_PUSH_DISTANCE_IN = 12.0;
        @KineticTunable(units = "in",
                description = "Allowed distance error on the ruler-length forward push of step 4; raising it passes a less accurate Pinpoint.")
        public static double PINPOINT_PUSH_TOLERANCE_IN = 3.0;
        /** TUNE: more sideways drift than this in the push is a WARN (in). */
        @KineticTunable(units = "in",
                description = "Sideways drift above this during the forward push is a WARN; raising it tolerates a more crooked push.")
        public static double PINPOINT_PUSH_SIDEWAYS_MAX_IN = 3.0;
        /** TUNE: less movement than this = nothing moved (in, above 0). */
        @KineticTunable(units = "in", min = 0.01,
                description = "Less push movement than this means the Pinpoint saw nothing move; raising it calls more short pushes a failure.")
        public static double PINPOINT_NO_MOVEMENT_IN = 1.0;
        /** FIXED: turn the robot a quarter turn counter-clockwise (deg), within PINPOINT_TURN_TOLERANCE_DEG (deg). */
        public static final double PINPOINT_TURN_DEG = 90.0;
        @KineticTunable(units = "deg",
                description = "Allowed heading error on the quarter turn of step 4; raising it passes a less accurate turn reading.")
        public static double PINPOINT_TURN_TOLERANCE_DEG = 15.0;
        /** TUNE: less heading change than this = it did not turn (deg). */
        @KineticTunable(units = "deg",
                description = "Less heading change than this means the robot did not turn; raising it calls more small turns a failure.")
        public static double PINPOINT_NO_TURN_DEG = 5.0;
        /** TUNE: more position drift than this in the turn is a WARN (in); check the pod offsets. */
        @KineticTunable(units = "in",
                description = "Position drift above this during the quarter turn is a WARN to check pod offsets; raising it warns less often.")
        public static double PINPOINT_TURN_DRIFT_WARN_IN = 3.0;

        // ---- step 5: intake, step 6: flywheel, step 7: feeder ----
        /** TUNE: test power of the intake roller (0.01 to POWER_LIMIT). */
        @KineticTunable(min = 0.01, max = POWER_LIMIT,
                description = "Intake roller power in step 5 (0.01 to POWER_LIMIT); higher spins the roller faster during the test.")
        public static double INTAKE_MOTOR_POWER = 0.4;
        /** TUNE: run time of the roller (s, at least 0.6 so the encoder check fits). */
        @KineticTunable(units = "s", min = 0.6,
                description = "How long the intake roller runs in step 5; at least 0.6 s so the encoder check fits, longer gives more time to watch.")
        public static double INTAKE_RUN_SEC = 1.5;
        /** TUNE: a flywheel never faster than this counts as not turning (ticks/s, above 0). */
        @KineticTunable(units = "ticks/s", min = 0.01,
                description = "A flywheel that never beats this speed in step 6 counts as not turning; raising it fails a weakly spinning flywheel.")
        public static double FLYWHEEL_NOT_TURNING_TPS = 50.0;
        /** TUNE: feeder test power (0.01 to POWER_LIMIT; same as Shooter.FEEDER_FORWARD_POWER today), forward then backward time (s). */
        @KineticTunable(min = 0.01, max = POWER_LIMIT,
                description = "Feeder motor power in step 7 (0.01 to POWER_LIMIT); higher moves the feeder faster in both directions.")
        public static double FEEDER_TEST_POWER = 0.3;
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the feeder runs forward in step 7; longer gives more time to see it feed.")
        public static double FEEDER_FORWARD_SEC = 1.0;
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the feeder then runs backward in step 7; longer backs it out further.")
        public static double FEEDER_REVERSE_SEC = 0.5;

        // ---- step 8: gate arm (it opens like a shot: Gate settings, waits Gate.OPEN_SEC to be fully open) ----
        /** TUNE: time (s) the arm stays fully open, then time (s) it stays closed before the question. */
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the gate arm stays fully open in step 8; longer gives more time to see it open.")
        public static double GATE_OPEN_HOLD_SEC = 1.0;
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the gate arm stays closed in step 8 before the pass question; longer gives more time to see it close.")
        public static double GATE_CLOSED_SEC = 1.0;

        // ---- step 9: shovel (it swings out like in a FLOWER collect: Shovel settings, waits Shovel.EXTEND_SEC to be fully out) ----
        /** TUNE: time (s) the shovel stays fully out (it must hold), then time (s) it stays stowed before the question. */
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the shovel stays fully out in step 9 to prove it holds; longer makes it a harder hold test.")
        public static double SHOVEL_HOLD_SEC = 2.0;
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the shovel stays stowed in step 9 before the pass question; longer gives more time to see it stow.")
        public static double SHOVEL_STOWED_SEC = 1.0;

        // ---- step 10: Limelight, step 11: gamepad, step 12: summary ----
        /** TUNE: watch the camera this long (s) for at least LIMELIGHT_MIN_NEW_FRAMES new pictures. */
        @KineticTunable(units = "s", min = 0.01,
                description = "How long step 10 watches the Limelight for new frames; longer gives a slow camera more time to pass.")
        public static double LIMELIGHT_CHECK_SEC = 1.0;
        @KineticTunable(units = "frames", min = 1,
                description = "New camera frames needed within LIMELIGHT_CHECK_SEC to pass step 10; raising it demands a faster camera.")
        public static int LIMELIGHT_MIN_NEW_FRAMES = 3;
        /** TUNE: time to hold a HIVE tag in front of the camera (s). */
        @KineticTunable(units = "s", min = 0.01,
                description = "Time allowed to hold a HIVE tag in front of the camera in step 10; longer waits more before giving up.")
        public static double LIMELIGHT_TAG_TIMEOUT_SEC = 20.0;
        /** FIXED (manual 9.9): lowest and highest HIVE AprilTag ID. */
        public static final int HIVE_TAG_ID_MIN = FieldGeometry.RED_REAR_BASE_TAG_ID;
        public static final int HIVE_TAG_ID_MAX = FieldGeometry.BLUE_REAR_BASE_TAG_ID + FieldGeometry.TAGS_PER_CLUSTER - 1;
        /** TUNE: the gamepad step ends by itself after this (s). */
        @KineticTunable(units = "s", min = 0.01,
                description = "The gamepad step 11 ends by itself after this; longer leaves more time to press every button.")
        public static double GAMEPAD_TIMEOUT_SEC = 90.0;
        /** TUNE: summary lines shown at once (at least 4). 14 = a clean run (2 lines + 12 steps) fits on one screen. */
        @KineticTunable(min = 4,
                description = "Summary lines shown per screen (at least 4); 14 fits a clean run, higher shows more but may overflow the screen.")
        public static int SUMMARY_LINES_PER_PAGE = 14;
    }

    /** PINPOINT LIVE (shows what the two odometry pods count while the robot is pushed by hand). */
    @KineticTunable(label = "Pinpoint Live",
            description = "Hand-push test that shows what the two odometry pods count, with the motors off.")
    public static final class PinpointLive {
        private PinpointLive() {
        }

        /** FIXED (goBILDA data sheet): encoder ticks per mm of the 4-BAR and SWINGARM odometry pods. */
        public static final double FOUR_BAR_TICKS_PER_MM = 19.89436789;
        public static final double SWINGARM_TICKS_PER_MM = 13.26291192;
        /** TUNE: how far the student pushes the robot by hand (in), as in the Pedro tuners. */
        @KineticTunable(units = "in",
                description = "Hand-push distance shown as the target in Pinpoint Live; a longer push makes small measuring errors matter less.")
        public static double PUSH_DISTANCE_IN = 48.0;
    }

    /**
     * SHOP BENCH tests (group "Bench", opmodes/bench): can one Control Hub read a SECOND Limelight 3A? Stock tools only; nothing on
     * the hub is changed, so a reboot restores stock. No motor or servo is commanded.
     */
    @KineticTunable(label = "Bench tests",
            description = "Shop bench tests of a second Limelight 3A, pipeline switching and the Python pipeline; no motor or servo runs.")
    public static final class Bench {
        private Bench() {
        }

        /** FIXED: name of the second camera in Configure Robot, if the RC app's scan finds it (method 0, fully stock). */
        public static final String LL2_DEVICE_NAME = "limelight2";
        /** VERIFY: address of LL #1 (Limelight docs: a 3A with USB ID 0 is 172.29.0.1). Used only for the subnet log and a control GET. */
        @KineticTunable(description = "Address of Limelight 1, used only for the subnet log and a control GET; change it if that camera uses another address.")
        public static String LL1_IP = "172.29.0.1";
        /** VERIFY: address of LL #2, set in its web UI (Limelight docs pair USB ID 1 with 172.29.1.1). */
        @KineticTunable(description = "Address of Limelight 2 as set in its web UI, used to reach the second camera; it must match that camera's setting.")
        public static String LL2_IP = "172.29.1.1";
        /** FIXED (Limelight3A SDK source): the camera's HTTP port, for both cameras. */
        public static final int LL2_PORT = 5807;
        /** FIXED (Limelight3A SDK source): connected = a reply within this time (ms), as Limelight3A.isConnected(). */
        public static final int CONNECTED_MS = 250;

        /** TUNE: length of the FL-CP-1 run after PLAY (min). */
        @KineticTunable(units = "min", min = 0.1, whileRunning = false,
                description = "Length of the two-camera FL-CP-1 run after PLAY; longer gives a stronger dropout test but takes more bench time.")
        public static double RUN_MINUTES = 10.0;
        /** TUNE: how often each camera is polled (Hz, 1-250; read at INIT). The match code uses HardwareNames.POLL_RATE_HZ. */
        @KineticTunable(units = "Hz", min = 1, max = 250, whileRunning = false,
                description = "How often each camera is polled, read at INIT; higher gets fresher frames but loads the hub and network more.")
        public static int POLL_HZ = 100;
        /** TUNE: how often the bench looks at a camera's latest result (Hz, 1-500), above POLL_HZ so no frame is missed. */
        @KineticTunable(units = "Hz", min = 1, max = 500, whileRunning = false,
                description = "How often the bench looks at each camera's latest result; keep it above POLL_HZ so no frame is missed.")
        public static int SAMPLE_HZ = 200;
        /** TUNE: a gap between new frames longer than this is a dropout (ms). */
        @KineticTunable(units = "ms", min = 1, whileRunning = false,
                description = "A gap between new frames longer than this counts as a dropout; raising it ignores longer stalls.")
        public static double DROPOUT_MS = 250.0;
        /** TUNE: PASS allows at most this many dropouts per camera. */
        @KineticTunable(min = 0,
                description = "Most dropouts per camera that still PASS the run; raising it accepts a less steady camera link.")
        public static int MAX_DROPOUTS = 0;
        /** TUNE: PASS needs each camera connected at least this share of the run (0-1). */
        @KineticTunable(min = 0, max = 1,
                description = "Share of the run each camera must stay connected to PASS (0-1); raising it demands a steadier link.")
        public static double MIN_CONNECTED_FRACTION = 0.999;
        /** TUNE: a summary line goes to the log this often during the run (s). */
        @KineticTunable(units = "s", min = 1,
                description = "How often a summary line goes to the log during a run; lower writes more lines.")
        public static double LOG_EVERY_SEC = 30.0;
        /**
         * TUNE: DS link check: a gap between two gamepad packets longer than this is the driver resting, not the link (s). The
         * Driver Station sends a gamepad only when it changes, so only gaps while a stick is moving are timed.
         */
        @KineticTunable(units = "s", min = 0.1, whileRunning = false,
                description = "A gamepad packet gap longer than this is the driver resting, not the link; raising it times longer gaps as link gaps.")
        public static double GAMEPAD_IDLE_SEC = 1.0;

        /** TUNE: INIT probe timeouts (ms): connect, then read. Longer than in the run, so a slow first reply still counts. */
        @KineticTunable(units = "ms", min = 1, whileRunning = false,
                description = "INIT probe wait to connect to a camera; longer lets a slow first connection still count.")
        public static int PROBE_CONNECT_TIMEOUT_MS = 500;
        @KineticTunable(units = "ms", min = 1, whileRunning = false,
                description = "INIT probe wait for a camera's reply once connected; longer lets a slow first answer still count.")
        public static int PROBE_READ_TIMEOUT_MS = 1000;
        /** TUNE: timeout of each run poll (ms), connect and read; the SDK uses 100 ms. */
        @KineticTunable(units = "ms", min = 1, whileRunning = false,
                description = "Connect and read timeout of each poll during the run; longer waits more on a slow reply before it is missed.")
        public static int POLL_TIMEOUT_MS = 100;
        /** TUNE: while LL #2 is not reached, INIT tries all methods again this often (s); a camera needs about 20 s to boot. */
        @KineticTunable(units = "s", min = 1,
                description = "While LL #2 is not reached, INIT tries every method again this often; lower retries sooner while the camera boots.")
        public static double PROBE_RETRY_SEC = 5.0;
        /** TUNE: a read-only listing command ("ip addr") is stopped after this (ms); its lines kept in the log (at most). */
        @KineticTunable(units = "ms", min = 1,
                description = "A read-only listing command such as ip addr is stopped after this; longer waits more for slow output.")
        public static int EXEC_TIMEOUT_MS = 2000;
        @KineticTunable(min = 1,
                description = "Most output lines of a listing command kept in the log; higher keeps longer listings.")
        public static int EXEC_MAX_LINES = 80;
        /** TUNE: at STOP, wait at most this long for the bench threads to end (ms); short, so STOP stays quick. */
        @KineticTunable(units = "ms", min = 0, max = 500,
                description = "At STOP, the most time to wait for the bench threads to end; longer lets them finish but makes STOP slower.")
        public static int STOP_WAIT_MS = 200;
        /** TUNE: biggest HTTP reply read (bytes); a /results reply is a few kB. */
        @KineticTunable(units = "bytes", min = 1024, whileRunning = false,
                description = "Largest HTTP reply read from a camera; higher accepts bigger replies but uses more memory.")
        public static int MAX_REPLY_BYTES = 262144;

        // ---- "Bench: Pipeline Switch" (rear AprilTag backup design: one camera switches between a ball and a tag pipeline)
        /**
         * TUNE: the camera the Pipeline Switch bench uses (read at INIT): 1 = LL #1, the configured "limelight"; 2 = LL #2, the
         * configured LL2_DEVICE_NAME, else the SDK class at LL2_IP (works only if plain routing reaches it, FL-CP-1 method a).
         * On LL #1 only the POSE and REAR checks run (tag pipeline = the match pipeline), unless ALLOW_LL1_PIPELINE_CHANGES.
         */
        @KineticTunable(min = 1, max = 2, whileRunning = false,
                description = "Camera of the Pipeline Switch bench, read at INIT: 1 is the match Limelight, 2 is the second camera.")
        public static int SWITCH_CAMERA = 2;
        /**
         * TUNE: false = the Pipeline Switch and Python benches refuse (FAIL line, no request sent) anything that moves LL #1, the
         * match camera, off the match pipeline or sends it Python inputs. True only with a mentor's OK (bench procedure).
         */
        @KineticTunable(whileRunning = false,
                description = "When true, the Pipeline Switch and Python benches may move the match camera off its pipeline; mentor OK only.")
        public static boolean ALLOW_LL1_PIPELINE_CHANGES = false;
        /** VERIFY: index of the ball (Python) pipeline in the camera's web UI (the plan's P0, switched away from the tags). */
        @KineticTunable(min = 0, max = 9, whileRunning = false,
                description = "Index of the ball (Python) pipeline in the camera web UI; it must match the slot set up there.")
        public static int BALL_PIPELINE = 1;
        /** VERIFY: index of the AprilTag pipeline, set up for MegaTag2 in the web UI; the match code's HardwareNames.PIPELINE_INDEX. */
        @KineticTunable(min = 0, max = 9, whileRunning = false,
                description = "Index of the MegaTag2 AprilTag pipeline in the camera web UI; by default the same as the match code's.")
        public static int TAG_PIPELINE = HardwareNames.PIPELINE_INDEX;
        /** TUNE: switch requests in one run, ball and tag in turn (FL-CP-4: 100); the run always ends on the tag pipeline. */
        @KineticTunable(min = 2, max = 1000, whileRunning = false,
                description = "Ball and tag switch requests in one Pipeline Switch run (FL-CP-4 uses 100); more switches give a stronger test.")
        public static int SWITCHES = 100;
        /** TUNE: a switch times out when no frame of the new pipeline comes this long after the request (ms). */
        @KineticTunable(units = "ms", min = 50, max = 15000, whileRunning = false,
                description = "A switch times out if no frame from the new pipeline arrives this soon; raising it accepts slower switches.")
        public static int SETTLE_TIMEOUT_MS = 1000;
        /** TUNE: the same for the first switch into the ball pipeline, a possible cold start of the Python script (ms). */
        @KineticTunable(units = "ms", min = 50, max = 15000, whileRunning = false,
                description = "Timeout of the first switch into the ball pipeline, which may cold start the Python script; raise it for slow starts.")
        public static int COLD_SETTLE_TIMEOUT_MS = 5000;
        /** TUNE: switch requests a second (Hz); 2 Hz = one every 0.5 s, the planned top rate (FL-CP-4). */
        @KineticTunable(units = "Hz", min = 0.1, max = 20, whileRunning = false,
                description = "Pipeline switch requests per second (2 Hz is the planned top rate); higher stresses the camera harder.")
        public static double SWITCH_HZ = 2.0;
        /** TUNE: while the tag pipeline runs, the hub IMU yaw goes to the camera this often for MegaTag2 (Hz, 20-50 planned). */
        @KineticTunable(units = "Hz", min = 1, max = 100, whileRunning = false,
                description = "How often the hub IMU yaw goes to the camera for MegaTag2 while the tag pipeline runs; higher keeps the yaw fresher.")
        public static double ORIENT_HZ = 30.0;
        /** TUNE: PASS needs p95 of request-to-first-new-pipeline-frame at or below this (ms; FL-CP-4 card estimate). */
        @KineticTunable(units = "ms", min = 1,
                description = "PASS needs the p95 time from switch request to first new pipeline frame at or below this; raising it is more lenient.")
        public static double PASS_P95_MS = 150.0;
        /** TUNE: frames of one tag recorded per pose check sample. */
        @KineticTunable(units = "frames", min = 1, max = 1000, whileRunning = false,
                description = "Frames of one tag recorded per pose check sample; more frames give a steadier average but take longer.")
        public static int POSE_FRAMES = 30;
        /** TUNE: a pose check sample gives up when the frames have not come in this time (s). */
        @KineticTunable(units = "s", min = 1, max = 120, whileRunning = false,
                description = "A pose check sample gives up if its frames have not come in this time; longer waits more on a slow tag view.")
        public static double POSE_TIMEOUT_SEC = 10.0;
        /** FIXED (pose check card): the tape-measured camera-to-tag distances the D-pad steps through (m). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final double[] POSE_TAPE_M = {1.0, 2.0, 3.0};
        /**
         * TUNE: the robot's heading in the Limelight field map while on the bench (deg). The yaw sent for MegaTag2 = this plus the
         * hub IMU's turn since PLAY; compare it with the MegaTag1 yaw in the log.
         */
        @KineticTunable(units = "deg", min = -180, max = 180, whileRunning = false,
                description = "Robot heading in the Limelight field map on the bench; the MegaTag2 yaw sent is this plus the IMU turn since PLAY.")
        public static double BENCH_FIELD_YAW_DEG = 0.0;
        /** FIXED (README camera setup): the Limelight marker size of the printed 36h11 tags (mm), shown on the pose check screen. */
        public static final double TAG_MARKER_MM = 82.55;

        // ---- "Bench: Pipeline Switch", REAR TAG mode (FL-CP-5): the camera clamped at the rear lens height and pitch, facing a HIVE tag
        /** TUNE: lens height above the floor at the clamp (mm); the plan's rear lens is at 410 mm. Logged with every mark. */
        @KineticTunable(units = "mm", min = 0, max = 1000, whileRunning = false,
                description = "Lens height above the floor at the rear tag clamp, logged with every mark; set it to the measured height.")
        public static double REAR_LENS_HEIGHT_MM = 410.0;
        /** TUNE: camera pitch at the clamp (deg, + = up), set with a phone inclinometer; the plan's decision CP-3 is 5 deg up. */
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false,
                description = "Camera pitch at the rear tag clamp, plus is up, measured with a phone inclinometer; set it to the measured angle.")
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
        @KineticTunable(units = "mm", min = 1,
                description = "The rear tag PASS hint needs XY sigma at or below this at REAR_HINT_SLANT_M; raising it accepts noisier poses.")
        public static double REAR_HINT_XY_SIGMA_MM = 30.0;
        /** VERIFY: the tag pipeline's picture size (px), only for the tag size from ta when a result has no corners. */
        @KineticTunable(units = "px", min = 1, max = 2000, whileRunning = false,
                description = "Width of the tag pipeline picture, used only to size a tag from ta when a result has no corners.")
        public static int TAG_PICTURE_WIDTH_PX = 640;
        @KineticTunable(units = "px", min = 1, max = 2000, whileRunning = false,
                description = "Picture height of the tag pipeline, the partner of TAG_PICTURE_WIDTH_PX when a tag is sized from ta.")
        public static int TAG_PICTURE_HEIGHT_PX = 480;

        // ---- "Bench: Python Pipeline (FL-CP-2)": the rear-camera SnapScript limelight/snapscript/biobuzz_rear_balls.py
        /**
         * TUNE: the camera the Python Pipeline bench uses (read at INIT): 1 = LL #1, the configured "limelight"; 2 = LL #2, the
         * configured LL2_DEVICE_NAME, else the SDK class at LL2_IP (works only if plain routing reaches it, FL-CP-1 method a).
         * LL #1 is refused unless ALLOW_LL1_PIPELINE_CHANGES.
         */
        @KineticTunable(min = 1, max = 2, whileRunning = false,
                description = "Camera of the Python Pipeline bench, read at INIT: 2 is the second camera, 1 the match one if LL1 changes are allowed.")
        public static int PYTHON_CAMERA = 2;
        /** VERIFY: index of the Python SnapScript pipeline slot in the camera's web UI (bench procedure: slot 2). */
        @KineticTunable(min = 0, max = 9, whileRunning = false,
                description = "Slot of the Python SnapScript pipeline in the camera web UI (the bench procedure uses 2); it must match that slot.")
        public static int PYTHON_PIPELINE = 2;
        /** TUNE: how often the bench GETs /results itself for the whole llpython array (Hz); the SDK's getPythonOutput() keeps 32. */
        @KineticTunable(units = "Hz", min = 1, max = 100, whileRunning = false,
                description = "How often the bench GETs /results itself for the whole llpython array; higher catches more frames but loads the camera.")
        public static double PY_GET_HZ = 20.0;
        /** TUNE: PASS needs at least this many new frames a second from the Python pipeline (plan estimate 20 to 45 fps). */
        @KineticTunable(units = "fps", min = 1,
                description = "PASS needs at least this many new Python pipeline frames a second; raising it demands a faster script.")
        public static double PY_MIN_FPS = 20.0;
        /** TUNE: PASS needs p90 of capture + targeting + staleness at or below this (ms; plan estimate 25 to 50 ms). */
        @KineticTunable(units = "ms", min = 1,
                description = "PASS needs the p90 of capture, targeting and staleness at or below this; raising it accepts a slower pipeline.")
        public static double PY_MAX_LATENCY_MS = 50.0;
        /** TUNE: PASS allows at most this many bad llpython arrays (wrong version, length or ids) after the sweep. */
        @KineticTunable(min = 0,
                description = "Most bad llpython arrays (wrong version, length or ids) after the sweep that still PASS; raising it is more lenient.")
        public static int PY_MAX_BAD_ARRAYS = 0;
        /** TUNE: frames needed after the sweep before the rate and latency lines say PASS or FAIL. */
        @KineticTunable(units = "frames", min = 1, whileRunning = false,
                description = "Frames needed after the sweep before the rate and latency lines give PASS or FAIL; more frames give a surer verdict.")
        public static int PY_MIN_FRAMES = 100;
        /** FIXED (FL-CP-2 card): llpython lengths the length-cap sweep asks for (the planned layout is 98). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final int[] PY_SWEEP_LENGTHS = {8, 16, 32, 64, 98, 99, 128, 256, 512};
        /** TUNE: a sweep step gives up when no answer comes in this time (ms). */
        @KineticTunable(units = "ms", min = 100, max = 15000, whileRunning = false,
                description = "A length-cap sweep step gives up if no answer comes in this time; raising it waits longer on each step.")
        public static int PY_SWEEP_TIMEOUT_MS = 3000;
        /** TUNE: frames ignored after each sweep request (may be from the length before), then frames in a row that prove a cap. */
        @KineticTunable(units = "frames", min = 0, max = 20, whileRunning = false,
                description = "Frames ignored after each sweep request, since they may carry the old length; raise it if stale frames slip in.")
        public static int PY_SWEEP_SKIP_FRAMES = 2;
        @KineticTunable(units = "frames", min = 1, max = 20, whileRunning = false,
                description = "Frames in a row needed to prove a length cap in the sweep; raising it gives a surer but slower sweep.")
        public static int PY_SWEEP_CONFIRM_FRAMES = 3;
        /** FIXED (FL-CP-2 card): the tape-measured distances, camera lens to the target, the D-pad steps through (m). */
        @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
        public static final double[] PY_MARK_M = {1.0, 2.0, 3.0, 4.0};
        /** TUNE: frames recorded per distance mark, and the most time a mark may take (s). */
        @KineticTunable(units = "frames", min = 1, max = 1000, whileRunning = false,
                description = "Frames recorded at each distance mark of the Python bench; more frames give a steadier result per mark.")
        public static int PY_MARK_FRAMES = 30;
        @KineticTunable(units = "s", min = 1, max = 120, whileRunning = false,
                description = "Most time one distance mark may take before it gives up; longer waits more on a slow pipeline.")
        public static double PY_MARK_TIMEOUT_SEC = 10.0;
        /** TUNE: the FLOWER box sent to the script (llrobot 0-3): two corners, tx0, ty0, tx1, ty1 (deg); all 0 = whole picture. */
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false,
                description = "Horizontal angle tx0 of the FLOWER box first corner, sent as llrobot 0; all four at 0 means the whole picture.")
        public static double PY_FLOWER_TX0_DEG = 0.0;
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false,
                description = "Vertical angle ty0 of the FLOWER box first corner, sent as llrobot 1; with ty1 it sets the box height.")
        public static double PY_FLOWER_TY0_DEG = 0.0;
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false,
                description = "Horizontal angle tx1 of the FLOWER box second corner, sent as llrobot 2; with tx0 it sets the box width.")
        public static double PY_FLOWER_TX1_DEG = 0.0;
        @KineticTunable(units = "deg", min = -30, max = 30, whileRunning = false,
                description = "Vertical angle ty1 of the FLOWER box second corner, sent as llrobot 3; with ty0 it sets the box height.")
        public static double PY_FLOWER_TY1_DEG = 0.0;
    }
}
