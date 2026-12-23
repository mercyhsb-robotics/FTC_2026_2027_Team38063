// STUDENTS change this file: robot sizes, shooter, camera mount, driving feel, intake powers and auto timings.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticRoles;
import com.kinetic.KineticTunable;

/**
 * Robot-day settings (RED frame; BLUE = RED turned 180 degrees). Units: _IN in, _DEG deg, _SEC s, _TPS ticks/s, _FRAC 0-1.
 * Markers: FIXED (manual, field CAD or team rule: do not change), ADD (measure it), VERIFY (check once), TUNE (adjust),
 * MEASURED (done), CAD (from the robot CAD), DRAWING (from the robot drawing), Derived (made from other numbers).
 * Not final = live on Kinetic ("live on Kinetic" at the top of each group), unless its {@code @KineticTunable} says exclude (only a test
 * changes it). The ranges there are also the INIT check's rules (LiveRanges); ConstantsCheck holds the rules between two settings.
 * Buttons: Controls. Rules: GameRules, FieldGeometry (ask a mentor). DS names: HardwareNames. Pedro drive tuning: pedro/Constants.java.
 * Advanced (ask a mentor): AutoAimSettings, AutoPlanning, DiagnosticsSettings.
 */
public final class BioBuzzConstants {
    private BioBuzzConstants() {
    }

    /** "Group.NAME" of each constant still marked ADD; INIT lists them. Remove a name when its marker changes. */
    @KineticTunable(exclude = true)
    public static final String[] PLACEHOLDERS = {
            "Auto.CRUISE_SPEED_IN_PER_SEC",
            "Auto.ACCEL_IN_PER_SEC2",
            "Auto.TURN_RATE_DEG_PER_SEC",
            "Auto.INTAKE_DWELL_FLOOR_SEC",
            "Auto.INTAKE_DWELL_GARDEN_SEC",
            "Auto.TIME_PER_SHOT_SEC",
            "Auto.TIP_STOP_LATENCY_SEC",
            "Shovel.EXTEND_SEC",
            "Shovel.COLLECT_STANDOFF_IN",
            "Shovel.COLLECT_DRIVE_IN_MAX_IN",
            "Shovel.CLEAR_BEFORE_STOW_IN"};

    /** ROBOT SIZE (the goBILDA StarterBot converted to mecanum). */
    @KineticTunable(label = "Robot size", description = "Robot height and the ball launch point, measured from the center of rotation.")
    public static final class Robot {
        private Robot() {
        }

        // ---- live on Kinetic ----
        /** CAD: tallest part, the Limelight's top screw heads (in). Start cube 18 in (R102). */
        @KineticTunable(label = "Robot height", units = "in", min = 1, max = 24,
                description = "Height of the tallest part, the Limelight's top screws; used for HIVE clearance.")
        public static double HEIGHT_IN = 15.10;
        /** MEASURED: ball exit ahead of the center of rotation (in), 2.85 in from the back bumper; negative = behind. */
        @KineticTunable(label = "Ball exit forward", units = "in", min = -9, max = 9,
                description = "Ball exit ahead of the center of rotation; negative = behind. It sets the shot range.")
        public static double LAUNCH_POINT_FORWARD_IN = -5.381;
        /** MEASURED: ball path left of the center line (in); negative = right. */
        @KineticTunable(label = "Ball exit left", units = "in", min = -9, max = 9,
                description = "Ball path left of the center line; negative = right. It shifts the aim.")
        public static double LAUNCH_POINT_LEFT_IN = -0.197;

        // ---- fixed ----
        /** MEASURED: wedge tips to the back bumper (in); FRONT + REAR add up to it. Start cube 18 in (R102). */
        public static final double LENGTH_IN = 16.867;
        /** DRAWING: width over the side bumpers and hubcaps (in); LEFT + RIGHT add up to it. Start cube 18 in. */
        public static final double WIDTH_IN = 17.992;
        /** MEASURED: center of rotation to the FRONT edge, the wedge tips (in). */
        public static final double FRONT_EXTENT_IN = 8.639;
        /** DRAWING: center of rotation to the back bumper (in). */
        public static final double REAR_EXTENT_IN = 8.228;
        /** DRAWING: center of rotation to the LEFT side bumper and hubcaps (in). */
        public static final double LEFT_EXTENT_IN = 8.996;
        /** DRAWING: the same to the RIGHT (in). */
        public static final double RIGHT_EXTENT_IN = 8.996;
        /** CAD: front of the chassis U-channel ahead of the center of rotation (in); the shovel's back edge. */
        public static final double FRAME_FRONT_IN = 7.087;
        /** CAD: wedge corner on the frame, from the center line (in, to the side); its slanted face funnels POLLEN in. */
        public static final double WEDGE_INNER_SIDE_IN = 5.197;
        /** CAD: wedge outer edge and tip, from the center line (in, to the side). */
        public static final double WEDGE_OUTER_SIDE_IN = 8.583;
        /** CAD: CURRENT shovel: tip ahead of the center of rotation when extended (in). Code uses Shovel.extendedReachIn(). */
        public static final double SHOVEL_EXTENDED_REACH_IN = 12.425;
        /** CAD: CURRENT shovel: farthest reach while it swings, 30 deg above the extended pose (in). */
        public static final double SHOVEL_SWING_REACH_IN = 13.06;
        /** CAD: CURRENT shovel: half its width over the arms (in). */
        public static final double SHOVEL_HALF_WIDTH_IN = 6.60;
    }

    /** SHOOTER (one fixed-angle flywheel and a feeder servo that pushes POLLEN into it). */
    @KineticTunable(label = "Shooter", description = "Flywheel speeds, the shot table, at-speed window, feeder powers and volley timing.")
    public static final class Shooter {
        private Shooter() {
        }

        /** How the number of POLLEN fired is decided (SHOT_COUNT_MODE). */
        public enum ShotCountMode {
            TIMED,  // feed a fixed time per ball, at most GameRules.POLLEN_CAPACITY balls; never faults
            DIP,    // count the speed dip of each ball; faults if no dip is ever seen
            HYBRID  // count dips, but also stop at a timeout; never faults
        }

        /** How the feeder follows the flywheel (FEED_MODE). */
        public enum FeedMode {
            CONTINUOUS,     // after the first ball, keep feeding until the volley ends
            GATED_PER_BALL  // feed only while the flywheel is at speed, so every ball leaves at full speed
        }

        // ---- live on Kinetic ----
        /** TUNE: hand shot speed (ticks/s), set separately from SHOT_TABLE. Keep it above MANUAL_MIN_TPS. */
        @KineticTunable(label = "Hand shot speed", units = "ticks/s", min = 2, max = Shooter.FLYWHEEL_MAX_TPS,
                description = "Flywheel speed of the hand shot in both TeleOps and Robot Check. SHOT_TABLE is separate.")
        public static int MANUAL_TARGET_TPS = 1125;
        /** TUNE: the hand shot feeds only above this flywheel speed (ticks/s), scaled with the speed trim. */
        @KineticTunable(label = "Hand shot feeds above", units = "ticks/s", min = 1, max = Shooter.FLYWHEEL_MAX_TPS,
                description = "The hand shot feeds only above this flywheel speed; keep it below the hand shot speed.")
        public static int MANUAL_MIN_TPS = 822;
        /**
         * TUNE: {ball exit to aim point (in), flywheel speed (ticks/s)}, sorted. New flywheel = measure it again (1125 = squishy wheel + weight).
         * The anchor range is computed: re-measure the distance from the ball exit to the cell opening center with a tape.
         */
        @KineticTunable(label = "Shot table", units = "in, ticks/s", min = 0.01, max = Shooter.FLYWHEEL_MAX_TPS,
                description = "Rows of {range, flywheel speed}, sorted by range; the robot interpolates between rows.")
        public static double[][] SHOT_TABLE = {
                {33.0, 1125.0},
                {37.0, 1125.0},
                {43.0, 1125.0}};
        /** VERIFY: send the flywheel PIDF to the motor at INIT and when a gain changes. */
        @KineticTunable(label = "Send flywheel gains", whileRunning = false,
                description = "On: the four gains below go to the motor. Off: the motor keeps its own gains.")
        public static boolean FLYWHEEL_APPLY_PIDF = true;
        /** TUNE: flywheel P gain (goBILDA StarterBot value). */
        @KineticTunable(label = "Flywheel P", role = KineticRoles.GAIN, min = 0,
                description = "Corrects speed errors harder; too much oscillates.")
        public static double FLYWHEEL_PIDF_P = 40.0;
        /** TUNE: flywheel I gain. */
        @KineticTunable(label = "Flywheel I", role = KineticRoles.GAIN, min = 0,
                description = "Removes a steady speed error; too much overshoots.")
        public static double FLYWHEEL_PIDF_I = 0.0;
        /** TUNE: flywheel D gain. */
        @KineticTunable(label = "Flywheel D", role = KineticRoles.GAIN, min = 0,
                description = "Damps speed swings; too much amplifies encoder noise.")
        public static double FLYWHEEL_PIDF_D = 0.0;
        /** TUNE: flywheel feedforward gain. */
        @KineticTunable(label = "Flywheel F", role = KineticRoles.GAIN, min = 0,
                description = "Base power for the target speed, before P corrects.")
        public static double FLYWHEEL_PIDF_F = 12.5;
        /** TUNE: "at speed" window below the target (fraction). Read at INIT. */
        @KineticTunable(label = "At speed, below", min = 0.01, max = Shooter.AT_SPEED_FRAC_MAX, whileRunning = false,
                description = "How far below the target (fraction) still counts as at speed; more feeds sooner but slower.")
        public static double AT_SPEED_BELOW_FRAC = 0.06;
        /** TUNE: "at speed" window above the target (fraction). Read at INIT. */
        @KineticTunable(label = "At speed, above", min = 0.01, max = Shooter.AT_SPEED_FRAC_MAX, whileRunning = false,
                description = "How far above the target (fraction) still counts as at speed.")
        public static double AT_SPEED_ABOVE_FRAC = 0.06;
        /** VERIFY: feeder servo power while feeding (0-1). */
        @KineticTunable(label = "Feeder power", min = 0.01, max = 1,
                description = "Feeder power while shooting; more feeds faster and shortens the planned time per shot.")
        public static double FEEDER_FORWARD_POWER = 0.3;
        /** TUNE: feeder power while the shovel collects, gate closed (0-1); without it the next volley jammed. */
        @KineticTunable(label = "Feeder creep at a FLOWER", min = 0, max = 0.2,
                description = "Slow feeder push while the shovel collects, so POLLEN do not stick; 0 = off.")
        public static double FEEDER_FLOWER_CREEP_POWER = 0.05;
        /** VERIFY: feeder power while clearing a jam backward (0 to Controls.UNJAM_MAX_POWER). */
        @KineticTunable(label = "Feeder unjam power", min = 0.01, max = Controls.UNJAM_MAX_POWER,
                description = "Feeder power while clearing a jam backward; keep it slow.")
        public static double FEEDER_REVERSE_POWER = 0.15;
        /** TUNE: speed dip that counts as one ball (fraction of target). Measure it with the Shooter Tuner. */
        @KineticTunable(label = "Shot dip", min = 0.01, max = 0.49,
                description = "A ball counts as fired when the speed dips this fraction below target; raise it if noise counts shots.")
        public static double SHOT_DIP_FRAC = 0.05;
        /** TUNE: AUTO only: longest volley (s). TeleOp feeds until RT is let go. */
        @KineticTunable(label = "Longest AUTO volley", units = "s", min = 0.01, max = 30,
                description = "Longest one AUTO volley may last; more gives stuck balls time but costs route time.")
        public static double VOLLEY_MAX_SEC = 7.0;
        /** TUNE: AUTO only: no new ball this long = hopper empty (s). Keep it above the time between balls (about 0.7 s). */
        @KineticTunable(label = "Hopper empty after", units = "s", min = 0.7, max = 3,
                description = "AUTO ends a volley after feeding this long with no new ball; more wastes time when empty.")
        public static double EMPTY_AFTER_LAST_SHOT_SEC = 1.2;

        // ---- fixed ----
        /** VERIFY (ask a mentor): fastest flywheel speed Kinetic accepts (ticks/s); the motor tops out near 2800. */
        public static final double FLYWHEEL_MAX_TPS = 2800.0;
        /** FIXED (ask a mentor): fastest speed the Manual TeleOp D-pad may reach (ticks/s). */
        public static final double MANUAL_SPEED_TOP_TPS = 2400.0;
        /** TUNE: Manual TeleOp shoot speed change per D-pad press (ticks/s). */
        @KineticTunable(exclude = true, units = "ticks/s", min = 0.01)
        public static double MANUAL_SPEED_STEP_TPS = 25.0;
        /** TUNE: slowest hand shot speed the D-pad can set (ticks/s); below MANUAL_TARGET_TPS and MANUAL_SPEED_MAX_TPS. */
        @KineticTunable(exclude = true, units = "ticks/s", min = 0.01)
        public static double MANUAL_SPEED_MIN_TPS = 800.0;
        /** TUNE: fastest hand shot speed the D-pad can set (ticks/s), up to MANUAL_SPEED_TOP_TPS. */
        @KineticTunable(exclude = true, units = "ticks/s", min = 0.01, max = Shooter.MANUAL_SPEED_TOP_TPS)
        public static double MANUAL_SPEED_MAX_TPS = 1600.0;
        /** TUNE: Shooter Tuner speed step (ticks/s). */
        public static final double TUNER_SPEED_STEP_TPS = 10.0;
        /** TUNE: Shooter Tuner speed step with the left bumper held (ticks/s). */
        public static final double TUNER_SPEED_BIG_STEP_TPS = 50.0;
        /** TUNE: Shooter Tuner range step (in). */
        public static final double TUNER_RANGE_STEP_IN = 0.5;
        /** TUNE: Shooter Tuner range step with the left bumper held (in). */
        public static final double TUNER_RANGE_BIG_STEP_IN = 2.0;
        /** TUNE: range the Shooter Tuner starts at (in), near the anchor shot spot. */
        public static final double TUNER_START_RANGE_IN = 39.0;
        /** TUNE: the planner aims this far inside each end of the shot table (in). */
        public static final double RANGE_MARGIN_IN = 1.5;
        /** FIXED (team rule): true = the flywheel BRAKES when stopped; coasting can throw a loose POLLEN out. */
        public static final boolean FLYWHEEL_BRAKE_ON_STOP = true;
        /** TUNE: flywheel speed between volleys (ticks/s); 0 = stopped. */
        public static final double FLYWHEEL_IDLE_TPS = 0.0;
        /** FIXED: widest "at speed" window allowed (fraction); ConstantsCheck and Kinetic both use it. */
        public static final double AT_SPEED_FRAC_MAX = 0.5;
        /** TUNE: slack added to both ends of the "at speed" window for encoder noise (ticks/s). Read at INIT. */
        public static final double AT_SPEED_FLOOR_TPS = 20.0;
        /** TUNE: time inside the window before the flywheel counts as ready (s). */
        public static final double AT_SPEED_RISE_SEC = 0.10;
        /** TUNE: time outside the window before it counts as not ready (s); short, so a dip stops feeding quickly. */
        public static final double AT_SPEED_FALL_SEC = 0.03;
        /** VERIFY: flywheel power while clearing a jam backward (0 to Controls.UNJAM_MAX_POWER). */
        public static final double FLYWHEEL_UNJAM_POWER = 0.15;
        /** VERIFY: true if "forward" feeds the ball the wrong way. */
        public static final boolean FEEDER_INVERTED = false;
        /** TUNE: how shots are counted. */
        public static final ShotCountMode SHOT_COUNT_MODE = ShotCountMode.HYBRID;
        /** TUNE: how the feeder follows the flywheel. */
        public static final FeedMode FEED_MODE = FeedMode.GATED_PER_BALL;
        /** TUNE: no second shot is counted this soon after a dip (s); keep below the time between balls. */
        public static final double SHOT_REFRACTORY_SEC = 0.15;
        /** TUNE: feeder time per ball in TIMED and HYBRID mode (s). */
        public static final double FEED_SECONDS_PER_SHOT = 0.9;
        /** TUNE: AUTO: a volley of collected POLLEN waits this much longer for its first ball (s) and runs the intake to push them up; 0 = off. */
        public static final double AFTER_FLOWER_FIRST_BALL_EXTRA_SEC = 1.5;
        /** TUNE: AUTO: that volley ends "empty" only after this long with no new ball (s), instead of EMPTY_AFTER_LAST_SHOT_SEC. */
        public static final double AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC = 2.0;
        /** TUNE: AUTO: after a FLOWER collect the intake runs on through the drive to the next volley, so its first ball comes sooner. */
        public static final boolean AUTO_INTAKE_CARRY_TO_VOLLEY = true;
    }

    /** goBILDA RGB INDICATOR LIGHT (3118-0808-0002) on a servo port: the servo position picks the color. */
    @KineticTunable(label = "Indicator light", description = "The goBILDA RGB light: on or off, flash rates and the end-game warning timing.")
    public static final class Light {
        private Light() {
        }

        // ---- live on Kinetic ----
        /** TUNE: seconds after PLAY when the light starts the end-game flash (TELEOP is 120 s). */
        @KineticTunable(label = "End game from", units = "s", min = 0, max = 120,
                description = "TeleOp time when the end-game flash starts; 100 = the last 20 s.")
        public static double END_GAME_FROM_SEC = 100.0;

        // ---- fixed ----
        /** FIXED (goBILDA): servo positions of each color; 0 = off. */
        public static final double OFF = 0.0;
        /** FIXED (goBILDA): red. */
        public static final double RED = 0.277;
        /** FIXED (goBILDA): orange. */
        public static final double ORANGE = 0.333;
        /** FIXED (goBILDA): yellow. */
        public static final double YELLOW = 0.388;
        /** FIXED (goBILDA): sage. */
        public static final double SAGE = 0.444;
        /** FIXED (goBILDA): green. */
        public static final double GREEN = 0.5;
        /** FIXED (goBILDA): azure. */
        public static final double AZURE = 0.555;
        /** FIXED (goBILDA): blue. */
        public static final double BLUE = 0.611;
        /** FIXED (goBILDA): indigo. */
        public static final double INDIGO = 0.666;
        /** FIXED (goBILDA): violet. */
        public static final double VIOLET = 0.722;
        /** FIXED (goBILDA): white. */
        public static final double WHITE = 1.0;
        /** TUNE: false = light always off (the code still runs). */
        @KineticTunable(exclude = true)
        public static boolean ENABLED = true;
        /** TUNE: fast flash: faults, shooting (flashes per second). */
        public static final double FAST_FLASH_HZ = 5.0;
        /** TUNE: slow flash: busy, end game (flashes per second). */
        public static final double SLOW_FLASH_HZ = 2.0;
        /** TUNE: for this long at the start of the end game the white flash shows over everything but a fault (s). */
        public static final double END_GAME_ALERT_SEC = 5.0;
    }

    /**
     * GATE: a servo arm between the feeder and the flywheel (goBILDA 2000-0025-0003 in SERVO mode, programmer "S"). MIDDLE (1500 us) =
     * straight up, seen from above; closed and open lean LEFT. The feeder waits until it is fully open; it closes when shooting ends.
     */
    @KineticTunable(label = "Gate", description = "The servo arm between feeder and flywheel: open and closed angles and when it may open early.")
    public static final class Gate {
        private Gate() {
        }

        // ---- live on Kinetic ----
        /** MEASURED: closed arm, from the middle toward the LEFT (deg); 70 = 20 deg up from straight left. */
        @KineticTunable(label = "Gate closed angle", units = "deg", min = 0, max = 150,
                description = "Closed arm angle from the servo middle toward the left; 70 = 20 deg up from straight left.")
        public static double CLOSED_FROM_MIDDLE_DEG = 70.0;
        /** MEASURED: open arm, from the middle toward the LEFT (deg); 30 = 60 deg up from straight left. */
        @KineticTunable(label = "Gate open angle", units = "deg", min = 0, max = 150,
                description = "Open arm angle from the servo middle toward the left; less = closer to straight up.")
        public static double OPEN_FROM_MIDDLE_DEG = 30.0;
        /** MEASURED: time from the open command until the arm is fully open (s); 240 fps video. */
        @KineticTunable(label = "Gate opening time", units = "s", min = 0, max = 2,
                description = "The feeder waits this long after the open command.")
        public static double OPEN_SEC = 0.25;
        /** TUNE: the robot must be still this long before the gate may open early (s). */
        @KineticTunable(label = "Gate still time", units = "s", min = 0.05, max = 1,
                description = "The robot must be still this long before the gate opens early; more guards against one false zero speed.")
        public static double STILL_SEC = 0.05;

        // ---- fixed ----
        /** VERIFY: servo pulse at position 0 (us); goBILDA dual mode servo. */
        public static final double PWM_MIN_US = 500.0;
        /** VERIFY: servo pulse at position 1 (us). */
        public static final double PWM_MAX_US = 2500.0;
        /** VERIFY: degrees the servo turns over that whole pulse range (goBILDA dual mode servo: 300). */
        public static final double SERVO_RANGE_DEG = 300.0;
        /** VERIFY: true = a LOWER servo position turns the arm toward the robot's LEFT ("Gate Servo Setup" shows it). */
        public static final boolean LEFT_IS_LOWER_POSITION = true;
        /** TUNE: the gate opens early only at or below this speed (in/s), so no POLLEN rolls into the flywheel; at most AutoShoot.SHOT_MAX_SPEED_IN_S. */
        @KineticTunable(exclude = true, units = "in/s", min = 0.01, max = 3)
        public static double STILL_SPEED_IN_PER_SEC = 3.0;
        /** TUNE: the same for the turn rate (deg/s); at most AutoShoot.SHOT_MAX_OMEGA_DEG_S. */
        @KineticTunable(exclude = true, units = "deg/s", min = 0.01, max = 15)
        public static double STILL_TURN_DEG_PER_SEC = 15.0;

        /** Servo position (0-1) for an arm turned {@code degTowardLeft} (deg) from the middle toward the left, kept inside 0-1. */
        public static double positionFromMiddle(double degTowardLeft) {
            double step = degTowardLeft / SERVO_RANGE_DEG;
            double p = 0.5 + (LEFT_IS_LOWER_POSITION ? -step : step);
            return Math.max(0.0, Math.min(1.0, p));
        }

        /** How far (deg) the closed arm is up from straight left: 90 minus CLOSED_FROM_MIDDLE_DEG (20 shipped). */
        public static double closedAboveLeftDeg() {
            return 90.0 - CLOSED_FROM_MIDDLE_DEG;
        }

        /** How far (deg) the open arm is up from straight left: 90 minus OPEN_FROM_MIDDLE_DEG (60 shipped). */
        public static double openAboveLeftDeg() {
            return 90.0 - OPEN_FROM_MIDDLE_DEG;
        }

        /** Servo position (0-1) for CLOSED: arm 20 deg up from straight left. */
        public static double closedPosition() {
            return positionFromMiddle(CLOSED_FROM_MIDDLE_DEG);
        }

        /** Servo position (0-1) for OPEN: arm 60 deg up from straight left. */
        public static double openPosition() {
            return positionFromMiddle(OPEN_FROM_MIDDLE_DEG);
        }
    }

    /**
     * SHOVEL: a goBILDA 2000-0025-0002 servo in SERVO mode (programmer "S"), Control Hub servo port 3. It rests against a hard stop and
     * swings forward and down over the front to scoop a FLOWER's POLLEN into the intake. Angles count from the hard stop.
     */
    @KineticTunable(label = "Shovel", description = "Shovel servo angles and every step of the FLOWER collect: drive in, wiggles, jogs and stowing.")
    public static final class Shovel {
        private Shovel() {
        }

        /** Which shovel is on the robot: CURRENT or V2 (the new CAD, shovel-v2/shovel-v2.md). */
        public enum Version {
            CURRENT,
            V2
        }

        // ---- live on Kinetic ----
        /** TUNE: the shovel on the robot. V2 swaps every V2_* number at once; read them through the methods below. */
        @KineticTunable(label = "Shovel version", whileRunning = false,
                description = "The shovel on the robot; V2 swaps the reach, drive in, jog, wiggles and extend time.")
        public static Version VERSION = Version.CURRENT;
        /** MEASURED: hard stop from the servo's end of travel on that side (deg), with "Shovel Servo Setup". */
        @KineticTunable(label = "Hard stop", units = "deg", min = 0, max = 255,
                description = "Hard stop, counted from the servo's end of travel; every shovel angle starts here.")
        public static double STOP_SERVO_DEG = 140.0;
        /** TUNE: stowed angle off the hard stop (deg), so the servo never pushes against it. */
        @KineticTunable(label = "Stowed angle", units = "deg", min = 0, max = 15,
                description = "Stowed angle off the hard stop, so the servo never stalls against it.")
        public static double STOWED_DEG = 3.0;
        /** MEASURED: extended angle from the hard stop, forward and down (deg), with "Shovel Servo Setup". */
        @KineticTunable(label = "Extended angle", units = "deg", min = 45, max = 180,
                description = "Extended angle from the hard stop; more swings the shovel lower.")
        public static double EXTENDED_DEG = 130.0;
        /** MEASURED: true = a higher servo position swings the shovel OUT. */
        @KineticTunable(label = "Out = higher position",
                description = "On if a higher servo position swings the shovel out over the front.")
        public static boolean FORWARD_IS_HIGHER_POSITION = false;
        /** ADD: time from the extend command until the shovel is fully out (s). */
        @KineticTunable(label = "Extend time", units = "s", min = 0.05, max = 2,
                description = "Time until the shovel is fully out; the collect and Robot Check wait for it.")
        public static double EXTEND_SEC = 0.55;
        /** ADD: gap from the front to the FLOWER plate when the shovel goes out (in). It swings 4.42 in past the front. */
        @KineticTunable(label = "Collect standoff", units = "in", min = 4.5, max = 24,
                description = "Gap from the robot front to the FLOWER plate where the shovel goes out; at least the 4.5 in swing.")
        public static double COLLECT_STANDOFF_IN = 8.0;
        /** ADD: longest drive in (in), at most COLLECT_STANDOFF_IN; ConstantsCheck keeps the tip in front of the FLOWER's bar. */
        @KineticTunable(label = "Longest drive in", units = "in", min = 0.5, max = 24,
                description = "Hard limit on the drive in; at most the standoff. Too far puts the tip into the FLOWER's bar.")
        public static double COLLECT_DRIVE_IN_MAX_IN = 6.25;
        /** ADD: the shovel stows only this far from the FLOWER plate (in), so it never swings back inside the FLOWER. */
        @KineticTunable(label = "Clear before stow", units = "in", min = 4.5, max = 24,
                description = "The shovel stows only once the front is this far from the FLOWER plate.")
        public static double CLEAR_BEFORE_STOW_IN = 8.0;
        /** TUNE: power of the wiggles and the drive out (0-1). */
        @KineticTunable(label = "Wiggle and back-out power", min = 0.05, max = 0.6,
                description = "Drive power of the wiggles and the drive out; more can knock POLLEN away.")
        public static double COLLECT_DRIVE_POWER = 0.2;
        /** TUNE: power of the first slow drive in (0-1). */
        @KineticTunable(label = "Drive-in power", min = 0.05, max = 0.6,
                description = "Power of the first slow drive into the FLOWER; more hits harder.")
        public static double COLLECT_DRIVE_IN_POWER = 0.2;
        /** TUNE: sideways power per inch off the FLOWER's centerline. */
        @KineticTunable(label = "Centering gain", units = "1/in", min = 0, max = 0.5,
                description = "Sideways power per inch off the FLOWER's centerline; more centers harder.")
        public static double COLLECT_CENTER_KP_PER_IN = 0.1;
        /** TUNE: turn power per degree off facing the FLOWER; at 0.02 the FLOWER base twisted the robot 4 deg. */
        @KineticTunable(label = "Heading gain", units = "1/deg", min = 0, max = 0.2,
                description = "Turn power per degree off facing the FLOWER; more holds straighter.")
        public static double COLLECT_HEADING_KP_PER_DEG = 0.04;
        /** TUNE: AUTO only: line up this far to the ROBOT's right of FLOWER 1's center (in), for odometry drift. */
        @KineticTunable(label = "FLOWER 1 trim right", units = "in", min = -3, max = 3,
                description = "AUTO lines up this far to the robot's right of FLOWER 1's center; negative = left.")
        public static double COLLECT_FLOWER1_RIGHT_TRIM_IN = 0.0;
        /** TUNE: the same for FLOWER 2 (in). */
        @KineticTunable(label = "FLOWER 2 trim right", units = "in", min = -3, max = 3,
                description = "AUTO lines up this far to the robot's right of FLOWER 2's center; negative = left.")
        public static double COLLECT_FLOWER2_RIGHT_TRIM_IN = 0.0;
        /** TUNE: wait at the back wall with the intake on (s). */
        @KineticTunable(label = "Wait at the back wall", units = "s", min = 0, max = 10,
                description = "Wait at the back wall, intake on, while POLLEN roll in; more collects more but costs time.")
        public static double COLLECT_SEC = 1.5;
        /** TUNE: wiggle: back up this far and push in again, shovel out (in); 0 = none. */
        @KineticTunable(label = "Wiggle distance", units = "in", min = 0, max = 4,
                description = "How far each wiggle backs up before pushing in again; 0 = no wiggle.")
        public static double COLLECT_WIGGLE_IN = 4.0;
        /** TUNE: number of wiggles after the wait. */
        @KineticTunable(label = "Wiggles", min = 1, max = 4,
                description = "Wiggles after the wait; each adds about 1.4 s.")
        public static int COLLECT_WIGGLE_COUNT = 1;
        /** TUNE: after backing clear, shovel out: strafe this far left, right and back to center (in); 0 = none. */
        @KineticTunable(label = "Side wiggle", units = "in", min = 0, max = 3,
                description = "After backing clear, shovel out: strafe this far left, right and back; 0 = none.")
        public static double COLLECT_SIDE_WIGGLE_IN = 2.0;
        /** TUNE: at the back wall, lift the shovel this far and back down (deg); 0 = none. */
        @KineticTunable(label = "Jog angle", units = "deg", min = 0, max = 90,
                description = "At the back wall the shovel lifts this far and back down to shake POLLEN loose; 0 = no jog.")
        public static double COLLECT_JOG_DEG = 45.0;
        /** TUNE: number of jogs during COLLECT_SEC. */
        @KineticTunable(label = "Jogs", min = 0, max = 4,
                description = "Shovel jogs during the wait at the back wall; 0 = none.")
        public static int COLLECT_JOG_COUNT = 2;
        /** TUNE: time up, then the same time down, for one jog (s); the servo needs about 0.25 s for 60 deg. */
        @KineticTunable(label = "Jog half time", units = "s", min = 0.05, max = 1,
                description = "Time up, then the same time down, for one jog; raise it if the shovel does not get there.")
        public static double COLLECT_JOG_HALF_SEC = 0.5;
        /** TUNE: AUTO only: the shovel stays down this long after backing clear, intake on (s); 0 = stow at once. */
        @KineticTunable(label = "AUTO stow delay", units = "s", min = 0, max = 2,
                description = "AUTO keeps the shovel down this long after backing clear, intake on; 0 = stow at once.")
        public static double AUTO_STOW_DELAY_SEC = 0.0;

        // ---- fixed ----
        /** VERIFY: servo pulse at position 0 (us); goBILDA dual mode servo. */
        public static final double PWM_MIN_US = 500.0;
        /** VERIFY: servo pulse at position 1 (us). */
        public static final double PWM_MAX_US = 2500.0;
        /** VERIFY: degrees the servo turns over that whole pulse range (goBILDA dual mode servo: 300). */
        public static final double SERVO_RANGE_DEG = 300.0;
        /** TUNE: the drive in and each push in cut the power this much short (in): the robot rolls on. Less than COLLECT_DRIVE_IN_MAX_IN. */
        @KineticTunable(exclude = true, units = "in", min = 0, max = 2)
        public static double COLLECT_ROLL_ALLOWANCE_IN = 0.5;
        /** TUNE: least sideways power while more than 0.2 in off the centerline (0-1); less does not move a mecanum robot. */
        public static final double COLLECT_CENTER_MIN_POWER = 0.08;
        /** TUNE: less forward progress than this for COLLECT_STALL_SEC = the shovel hit the back wall (in). */
        public static final double COLLECT_PROGRESS_IN = 0.05;
        /** TUNE: time with too little progress before the drive in counts as stopped (s). */
        public static final double COLLECT_STALL_SEC = 0.3;
        /** TUNE: the same for each wiggle's back-up (s); longer, because it starts from a stop against the FLOWER. */
        public static final double COLLECT_WIGGLE_STALL_SEC = 0.8;
        /** MEASURED: plan time for seating on the FLOWER before the shovel goes out (s). */
        public static final double COLLECT_SEAT_PLAN_SEC = 0.35;
        /** MEASURED: plan time of the first drive in on top of its slow travel (s). */
        public static final double COLLECT_DRIVE_IN_PLAN_EXTRA_SEC = 0.4;
        /** TUNE: plan time of one wiggle (s), measured with a 4 in wiggle. */
        public static final double COLLECT_WIGGLE_PLAN_SEC = 1.4;
        /** TUNE: plan time of the side wiggle (s), a guess for 1 in moves: measure it. AUTO skips the wiggle if it does not fit. */
        public static final double COLLECT_SIDE_WIGGLE_PLAN_SEC = 1.2;
        /** TUNE: least gap from the extended shovel to a wall, the HIVE or a FLOWER after a collect (in); closer = the shovel stows at once. */
        @KineticTunable(exclude = true, units = "in", min = 0.5, max = 6)
        public static double WALL_GUARD_MARGIN_IN = 2.0;
        /** TUNE: after LT is let go mid-collect the shovel stows after this long even if never seen clear (s). */
        public static final double STOW_TIMEOUT_SEC = 3.0;

        // ==== SHOVEL V2: every number that differs from the CURRENT shovel, all in this one block. Used only when VERSION = V2. ====
        /** CAD: V2 lip tip ahead of the center of rotation when extended (in). */
        public static final double V2_EXTENDED_REACH_IN = 12.60;
        /** CAD: V2 farthest reach while it swings (in). */
        public static final double V2_SWING_REACH_IN = 13.83;
        /** CAD: V2 half width over its arms (in). */
        public static final double V2_HALF_WIDTH_IN = 6.60;
        /** Derived: V2 least standoff and clear gap (in): it swings 5.19 in past the wedge tips. */
        public static final double V2_COLLECT_SWING_GAP_MIN_IN = 5.7;
        /** Derived: V2 longest drive in (in): 0.175 in less than the 7.0 in CURRENT used on 2026-12-18, because V2 reaches farther. */
        @KineticTunable(exclude = true, units = "in", min = 0.5, max = 24)
        public static double V2_COLLECT_DRIVE_IN_MAX_IN = 6.825;
        /** VERIFY: V2 extend time (s). */
        public static final double V2_EXTEND_SEC = 0.55;
        /** TUNE: V2 jog (deg): the lip clears the bar and the rear edge stays at the roller. */
        public static final double V2_COLLECT_JOG_DEG = 8.0;
        /** TUNE: V2 jogs at the back wall, one ball per jog. */
        public static final int V2_COLLECT_JOG_COUNT = 4;
        /** TUNE: V2 time up, then down, per jog (s). */
        public static final double V2_COLLECT_JOG_HALF_SEC = 0.15;
        /** TUNE: V2 wiggle back-up (in); 0 = none. */
        public static final double V2_COLLECT_WIGGLE_IN = 2.0;
        /** TUNE: V2 wiggles; each puts the lip under the new bottom ball. */
        public static final int V2_COLLECT_WIGGLE_COUNT = 2;
        /** TUNE: V2 side wiggle (in); 0: its walls hold the balls. */
        public static final double V2_COLLECT_SIDE_WIGGLE_IN = 0.0;

        /** True when the robot has the v2 shovel ({@link #VERSION} V2). */
        public static boolean isV2() {
            return VERSION == Version.V2;
        }

        /** Shovel tip ahead of the center of rotation when extended (in): Robot.SHOVEL_EXTENDED_REACH_IN, or V2_EXTENDED_REACH_IN. */
        public static double extendedReachIn() {
            return isV2() ? V2_EXTENDED_REACH_IN : Robot.SHOVEL_EXTENDED_REACH_IN;
        }

        /** Farthest reach while the shovel swings (in): Robot.SHOVEL_SWING_REACH_IN, or V2_SWING_REACH_IN. */
        public static double swingReachIn() {
            return isV2() ? V2_SWING_REACH_IN : Robot.SHOVEL_SWING_REACH_IN;
        }

        /** Half the shovel's width from the center line (in): Robot.SHOVEL_HALF_WIDTH_IN, or V2_HALF_WIDTH_IN. */
        public static double halfWidthIn() {
            return isV2() ? V2_HALF_WIDTH_IN : Robot.SHOVEL_HALF_WIDTH_IN;
        }

        /** Time for the swing out (s): EXTEND_SEC, or V2_EXTEND_SEC. */
        public static double extendSec() {
            return isV2() ? V2_EXTEND_SEC : EXTEND_SEC;
        }

        /** Longest FLOWER drive in (in): COLLECT_DRIVE_IN_MAX_IN, or V2_COLLECT_DRIVE_IN_MAX_IN. */
        public static double driveInMaxIn() {
            return isV2() ? V2_COLLECT_DRIVE_IN_MAX_IN : COLLECT_DRIVE_IN_MAX_IN;
        }

        /** Jog at the back wall (deg up from EXTENDED): COLLECT_JOG_DEG, or V2_COLLECT_JOG_DEG. */
        public static double jogDeg() {
            return isV2() ? V2_COLLECT_JOG_DEG : COLLECT_JOG_DEG;
        }

        /** Jogs at the back wall: COLLECT_JOG_COUNT, or V2_COLLECT_JOG_COUNT. */
        public static int jogCount() {
            return isV2() ? V2_COLLECT_JOG_COUNT : COLLECT_JOG_COUNT;
        }

        /** Time up, then down, per jog (s): COLLECT_JOG_HALF_SEC, or V2_COLLECT_JOG_HALF_SEC. */
        public static double jogHalfSec() {
            return isV2() ? V2_COLLECT_JOG_HALF_SEC : COLLECT_JOG_HALF_SEC;
        }

        /** Wiggle back-up (in): COLLECT_WIGGLE_IN, or V2_COLLECT_WIGGLE_IN. */
        public static double wiggleIn() {
            return isV2() ? V2_COLLECT_WIGGLE_IN : COLLECT_WIGGLE_IN;
        }

        /** Wiggles after the wait: COLLECT_WIGGLE_COUNT, or V2_COLLECT_WIGGLE_COUNT. */
        public static int wiggleCount() {
            return isV2() ? V2_COLLECT_WIGGLE_COUNT : COLLECT_WIGGLE_COUNT;
        }

        /** Side-to-side wiggle after the back-out (in): COLLECT_SIDE_WIGGLE_IN, or V2_COLLECT_SIDE_WIGGLE_IN. */
        public static double sideWiggleIn() {
            return isV2() ? V2_COLLECT_SIDE_WIGGLE_IN : COLLECT_SIDE_WIGGLE_IN;
        }

        /** The setting's name in messages: "Shovel.NAME", or "Shovel.V2_NAME" when the v2 shovel is on (NAME = a swapped setting). */
        public static String settingName(String name) {
            return "Shovel." + (isV2() ? "V2_" : "") + name;
        }

        /** One INIT screen line (at most 42 characters): "Shovel: CURRENT" or "Shovel: V2 (new CAD)". */
        public static String screenLine() {
            return isV2() ? "Shovel: V2 (new CAD)" : "Shovel: CURRENT";
        }

        /** The numbers in use, for the match log, e.g. "CURRENT: reach 12.43 in (swing 13.06), drive in 7.00 in, jog 60 deg x 2 ...". */
        public static String describe() {
            return String.format(java.util.Locale.ROOT, "%s: reach %.2f in (swing %.2f), drive in %.3f in, jog %.0f deg x %d (%.2f s),"
                            + " wiggle %.1f in x %d, side wiggle %.1f in, extend %.2f s", VERSION, extendedReachIn(), swingReachIn(),
                    driveInMaxIn(), jogDeg(), jogCount(), jogHalfSec(), wiggleIn(), wiggleCount(), sideWiggleIn(), extendSec());
        }

        /** Servo position (0-1) for a shovel {@code degFromStop} (deg) from the hard stop toward OUT (forward over the front), kept inside 0-1. */
        public static double positionFromStop(double degFromStop) {
            double step = (STOP_SERVO_DEG + degFromStop) / SERVO_RANGE_DEG;
            double p = FORWARD_IS_HIGHER_POSITION ? step : 1.0 - step;
            return Math.max(0.0, Math.min(1.0, p));
        }

        /** Servo position (0-1) for STOWED: STOWED_DEG off the hard stop. */
        public static double stowedPosition() {
            return positionFromStop(STOWED_DEG);
        }

        /** Servo position (0-1) for EXTENDED: EXTENDED_DEG from the hard stop, forward over the front. */
        public static double extendedPosition() {
            return positionFromStop(EXTENDED_DEG);
        }

        /** Servo position (0-1) for a jog at the back wall: jogDeg() (COLLECT_JOG_DEG, or the V2 one) up from EXTENDED (toward stowed). */
        public static double jogPosition() {
            return positionFromStop(Math.max(STOWED_DEG, EXTENDED_DEG - jogDeg()));
        }
    }

    /** LIMELIGHT CAMERA MOUNT (on top, facing the REAR with the shooter). Tag filters: AutoAimSettings.Tags. */
    @KineticTunable(label = "Limelight mount", description = "Where the Limelight sits and how its axes and distances are read.")
    public static final class Vision {
        private Vision() {
        }

        /** Axes of the Limelight's camera-space poses (the docs disagree; Limelight Diagnostic shows which). */
        public enum CameraSpaceConvention {
            OPENCV_RIGHT_DOWN_FORWARD,  // x right, y DOWN, z forward out of the lens (OpenCV)
            NWU_FORWARD_LEFT_UP         // x forward, y LEFT, z up (LimelightLib)
        }

        // ---- live on Kinetic ----
        /** CAD: lens ahead of the center of rotation (in); negative = behind. */
        @KineticTunable(label = "Camera forward", units = "in", min = -9, max = 9,
                description = "Lens ahead of the center of rotation; negative = behind. It shifts every camera position.")
        public static double CAMERA_FORWARD_IN = -3.605;
        /** CAD: lens left of the center line (in); negative = right. */
        @KineticTunable(label = "Camera left", units = "in", min = -9, max = 9,
                description = "Lens left of the center line; negative = right.")
        public static double CAMERA_LEFT_IN = 0.0;
        /** CAD: lens height above the floor (in). */
        @KineticTunable(label = "Camera height", units = "in", min = 0.01, max = 18,
                description = "Lens height above the floor; a wrong value skews every camera range.")
        public static double CAMERA_HEIGHT_IN = 14.15;
        /** MEASURED: tilt up from level (deg), fit at both start spots. The CAD's 40 left dy 3.5 in. */
        @KineticTunable(label = "Camera tilt up", units = "deg", min = -20, max = 80,
                description = "Tilt up from level; it changes every tag distance. Fit it with Limelight Diagnostic.")
        public static double CAMERA_PITCH_UP_DEG = 42.4;
        /** MEASURED: multiplier on the Limelight's 3D distances (it reads 4 % long); 0.01 moves dy about 0.4 in. */
        @KineticTunable(label = "Camera distance scale", min = 0.8, max = 1.2,
                description = "The Limelight's distances are multiplied by this; less shortens every range.")
        public static double CAMERA_DISTANCE_SCALE = 0.96;

        // ---- fixed ----
        /** VERIFY: axes of the Limelight's poses; flip if Limelight Diagnostic shows left/right or up/down swapped. */
        public static final CameraSpaceConvention CAMERA_SPACE_CONVENTION = CameraSpaceConvention.OPENCV_RIGHT_DOWN_FORWARD;
        /** VERIFY: true if a positive tx means the tag is RIGHT of the crosshair. */
        public static final boolean TX_POSITIVE_IS_RIGHT = true;
        /** VERIFY: true if a positive ty means the tag is ABOVE the crosshair. */
        public static final boolean TY_POSITIVE_IS_UP = true;
        /** VERIFY: true if the camera is mounted UPSIDE DOWN (tx, ty and 3D all flip). Do NOT flip the two above for this. */
        public static final boolean CAMERA_RESULTS_ROLLED_180 = true;
        /** MEASURED: the camera looks out the back (deg; 0 = front, counter-clockwise +). */
        public static final double CAMERA_YAW_DEG = 180.0;
    }

    /** CAMERA-FIRST AIM, MOVE AND TURN (the Limelight steers; the Pinpoint fills the gaps). */
    @KineticTunable(label = "Camera aim",
            description = "Camera-first final alignment: powers, dead bands, slew limits and how long odometry may fill gaps.")
    public static final class CameraServo {
        private CameraServo() {
        }

        // ---- live on Kinetic ----
        /** TUNE: drive power per inch of range error. */
        @KineticTunable(label = "Move gain", units = "1/in", min = 0, max = 0.5,
                description = "Drive power per inch of range error; more closes faster but can overshoot.")
        public static double MOVE_KP = 0.04;
        /** TUNE: largest drive power (0-1). */
        @KineticTunable(label = "Most move power", min = 0, max = 1,
                description = "Largest drive power while aligning with the camera.")
        public static double MOVE_MAX_POWER = 0.65;
        /** TUNE: turn power per degree of aim error. */
        @KineticTunable(label = "Turn gain", units = "1/deg", min = 0, max = 0.5,
                description = "Turn power per degree of aim error; more turns faster but can swing past.")
        public static double TURN_KP = 0.02;
        /** TUNE: largest turn power (0-1). */
        @KineticTunable(label = "Most turn power", min = 0, max = 1,
                description = "Largest turn power while aligning with the camera.")
        public static double TURN_MAX_POWER = 0.55;
        /** TUNE: aim error that counts as on target (deg); below AutoShoot.SHOT_HEADING_TOL_DEG. */
        @KineticTunable(label = "Aim dead band", units = "deg", min = 0, max = 10,
                description = "Aim error that counts as on target; keep it below AutoShoot.SHOT_HEADING_TOL_DEG.")
        public static double AIM_DEADBAND_DEG = 1.0;
        /** TUNE: most the drive power may change (power per s). */
        @KineticTunable(label = "Move power ramp", units = "1/s", min = 0.01, max = 50,
                description = "Most the drive power may change per second; more reacts faster but jerks.")
        public static double MOVE_SLEW_PER_SEC = 3.0;
        /** TUNE: most the turn power may change (power per s). */
        @KineticTunable(label = "Turn power ramp", units = "1/s", min = 0.01, max = 50,
                description = "Most the turn power may change per second; more reacts faster but jerks.")
        public static double TURN_SLEW_PER_SEC = 4.5;

        // ---- fixed ----
        /** TUNE: the camera aims, moves and turns the robot in the final alignment (false = odometry pose hold). */
        @KineticTunable(exclude = true)
        public static boolean ENABLED = true;
        /** TUNE: default config aims by camera only (needs ENABLED). BioBuzzRobot and the autos set their own mode. */
        public static final boolean CAMERA_ONLY = true;
        /** TUNE: how long the Pinpoint may carry the aim point after the last camera frame (s). */
        public static final double GAP_MAX_SEC = 3.0;
        /** TUNE: AUTO: most the camera may turn the robot away from the planned pose (deg). */
        public static final double LEASH_TURN_DEG = 15.0;
        /** TUNE: AUTO: most the camera may move the robot away from the planned pose (in). */
        public static final double LEASH_MOVE_IN = 6.0;
        /** TUNE: smallest drive power outside the dead band (0-1). */
        public static final double MOVE_MIN_POWER = 0.12;
        /** TUNE: smallest turn power outside the dead band (0-1). */
        public static final double TURN_MIN_POWER = 0.10;
        /** TUNE: range error that counts as in place (in). */
        public static final double RANGE_DEADBAND_IN = 1.0;
        /** TUNE: once stopped, move again only past dead band x this (stops twitching at the edge). */
        public static final double DEADBAND_EXIT_RATIO = 1.6;
        /** TUNE: seconds the robot keeps turning after the power is cut. It swings past the aim: raise it. */
        public static final double TURN_COAST_SEC = 0.10;
        /** TUNE: the camera steers only while its newest frame is this new (s); then the Pinpoint holds. */
        public static final double MAX_FRAME_AGE_SEC = 0.25;
    }

    /** DRIVING FEEL (both TeleOps, unless it says BioBuzzRobot only). Buttons are in Controls. */
    @KineticTunable(label = "Driving feel", description = "Stick scaling, dead bands, field-centric start and IMU loss handling for both TeleOps.")
    public static final class Driving {
        private Driving() {
        }

        // ---- live on Kinetic ----
        /** TUNE: true = both TeleOps start field-centric; the Menu button switches. */
        @KineticTunable(label = "Start field-centric",
                description = "On: both TeleOps start with stick up = away from the driver. Off: robot-centric.")
        public static boolean FIELD_CENTRIC_START = false;
        /** TUNE: slow mode multiplies every stick by this (0.1-1). */
        @KineticTunable(label = "Slow mode", min = 0.1, max = 1,
                description = "Slow mode multiplies every stick by this.")
        public static double SLOW_MODE_SCALE = 0.40;

        // ---- fixed ----
        /** FIXED (field): direction of stick UP (deg, RED frame): 0 = away from the red wall; BLUE adds 180. Not 90: the HIVE tags would turn the drive. */
        public static final double FIELD_CENTRIC_FORWARD_DEG = 0.0;
        /** TUNE: how long Controls.HEADING_RESET_BUTTON must be held (s), so a brush cannot fire it. */
        public static final double HEADING_RESET_HOLD_SEC = 0.5;
        /** TUNE: Manual TeleOp: failed IMU reads in a row = IMU LOST, robot-centric drive (50 = about 1 s). */
        public static final int IMU_LOST_AFTER_FAILED_READS = 50;
        /** TUNE: Manual TeleOp: good IMU reads in a row that end IMU LOST (25 = about 0.5 s). */
        public static final int IMU_BACK_AFTER_GOOD_READS = 25;
        /** TUNE: Manual TeleOp: a bigger heading change while IMU LOST (deg) keeps field-centric off until the heading is zeroed. */
        public static final double IMU_BACK_MAX_JUMP_DEG = 20.0;
        /** TUNE: a trigger counts as pressed above this (0-1). */
        public static final double TRIGGER_THRESHOLD = 0.3;
        /** TUNE: BioBuzzRobot only: stick values below this count as zero (0 to 0.99). */
        public static final double BIOBUZZROBOT_STICK_DEADBAND = 0.05;
        /** VERIFY: BioBuzzRobot: true = the forward stick moves the robot the wrong way. */
        public static final boolean BIOBUZZROBOT_FORWARD_REVERSED = false;
        /** VERIFY: BioBuzzRobot: the same for strafe. */
        public static final boolean BIOBUZZROBOT_STRAFE_REVERSED = false;
        /** VERIFY: BioBuzzRobot: the same for the turn. */
        public static final boolean BIOBUZZROBOT_TURN_REVERSED = false;
        /** TUNE: BioBuzzRobot: drive stick multiplier (0-1). */
        public static final double BIOBUZZROBOT_DRIVE_SCALE = 1.0;
        /** TUNE: BioBuzzRobot: turn stick multiplier (0-1). */
        public static final double BIOBUZZROBOT_TURN_SCALE = 1.0;
        /** TUNE: BioBuzzRobot: least share of the turn stick kept at full drive (0-1): 0.3 = drive 0.7, turn 0.3; 1 = an even split. */
        public static final double BIOBUZZROBOT_TURN_WHILE_DRIVING = 0.3;
    }

    /** INTAKE POWER (both TeleOps). Buttons are in Controls. */
    @KineticTunable(label = "Intake power", description = "Intake roller power settings for both TeleOps.")
    public static final class IntakePower {
        private IntakePower() {
        }

        /** TUNE: roller power while REVERSE_INTAKE is held (0-1). */
        public static final double ROLLER_REVERSE_POWER = 0.5;
    }

    /** AUTO TIMINGS (route time estimate) AND THE FLOWER SEATING. Route checker limits: AutoPlanning. */
    @KineticTunable(label = "Auto timings",
            description = "Route time estimates, odometry resets from tags, gentle starts and stops, GARDEN and FLOWER seating.")
    public static final class Auto {
        private Auto() {
        }

        // ---- live on Kinetic ----
        /** ADD: cruise speed on a path (in/s); 0.96 x Pedro's measured 60.6 top speed. Watch for POLLEN jumping at stops. */
        @KineticTunable(label = "Cruise speed", units = "in/s", min = 1, max = 100,
                description = "Cruise speed on an AUTO path, for the drive and the time estimate.")
        public static double CRUISE_SPEED_IN_PER_SEC = 58.0;
        /** ADD: acceleration and braking on a path (in/s^2). */
        @KineticTunable(label = "Acceleration", units = "in/s^2", min = 1, max = 400,
                description = "Acceleration and braking on an AUTO path, for the drive and the time estimate.")
        public static double ACCEL_IN_PER_SEC2 = 130.0;
        /** MEASURED: plan time after every stop (s). */
        @KineticTunable(label = "Settle time", units = "s", min = 0, max = 5,
                description = "Plan time after every stop; more makes the time estimate more careful.")
        public static double SETTLE_SEC = 0.2;
        /** TUNE: most braking when backing with POLLEN, and in M^2's creep (in/s^2). The robot itself brakes at most about 38.75. */
        @KineticTunable(label = "Gentle stop", units = "in/s^2", min = 15.0, max = 37.0,
                description = "Braking at the end of a backing move with POLLEN; more can throw POLLEN into the flywheel.")
        public static double GENTLE_STOP_IN_PER_SEC2 = 30.0;
        /** TUNE: most acceleration of a front-first start with POLLEN (in/s^2). Below 40 routes get too long. */
        @KineticTunable(label = "Gentle start", units = "in/s^2", min = 40.0,
                description = "Acceleration of a front-first start with POLLEN; more rolls POLLEN toward the flywheel.")
        public static double GENTLE_START_IN_PER_SEC2 = 75.0;
        /** TUNE: how far one GARDEN wiggle backs up (in); 0 = none, at most the 7 in line-up standoff. */
        @KineticTunable(label = "GARDEN wiggle", units = "in", min = 0, max = 7,
                description = "How far a GARDEN wiggle backs up; 0 = none, at most the 7 in line-up standoff.")
        public static double GARDEN_WIGGLE_BACK_IN = 6.0;
        /** MEASURED: plan time to aim and spin up before a volley (s). */
        @KineticTunable(label = "Aim and spin-up time", units = "s", min = 0, max = 10,
                description = "Plan time to aim and spin up before a volley from a stop.")
        public static double AIM_SPINUP_SEC = 1.1;
        /** MEASURED: plan time to aim when the flywheel already spins (s); the plan never uses more than AIM_SPINUP_SEC. */
        @KineticTunable(label = "Aim time, wheel spinning", units = "s", min = 0,
                description = "Plan time to aim when the flywheel already spins; at most the aim and spin-up time.")
        public static double AIM_AFTER_PRESPIN_SEC = 0.8;
        /** MEASURED: feeder time for one POLLEN at full power (s): 0.69 s at power 0.3. */
        @KineticTunable(label = "Feed time per POLLEN", units = "s", min = 0.01, max = 5,
                description = "Feeder time for one POLLEN at full power; the time per shot is this / the feeder power.")
        public static double FEED_SEC_PER_POLLEN_AT_FULL_POWER = 0.21;
        /** MEASURED: chance one POLLEN scores (0-1), only for the expected-points estimate. */
        @KineticTunable(label = "Shot success", min = 0.01, max = 1,
                description = "Chance one POLLEN scores; only for the expected-points estimate.")
        public static double PLAN_SHOT_SUCCESS = 1.0;

        // ---- fixed ----
        /** ADD: turn rate (deg/s); a turn overlaps the drive. Time a 90 deg turn. */
        public static final double TURN_RATE_DEG_PER_SEC = 150.0;
        /** MEASURED: extra plan time of a leg that turns 60 deg or more while driving (s); less for a smaller turn. */
        public static final double TURN_WHILE_DRIVING_PLAN_SEC = 0.5;
        /** TUNE: at a shooting stop the HIVE tags reset the odometry x, y, unless they are farther off than this (in); 0 = never. */
        public static final double ODOMETRY_FIX_MAX_IN = 4.0;
        /** TUNE: camera images in a row that must agree before that reset. */
        @KineticTunable(exclude = true, units = "images", min = 1, max = 10)
        public static int ODOMETRY_FIX_FRAMES = 3;
        /** TUNE: they agree within this distance (in). */
        @KineticTunable(exclude = true, units = "in", min = 0.1, max = 4)
        public static double ODOMETRY_FIX_AGREE_IN = 1.0;
        /** TUNE: the tags' heading must agree with the Pinpoint's within this (deg), else no reset. */
        @KineticTunable(exclude = true, units = "deg", min = 0.5, max = 10)
        public static double ODOMETRY_FIX_HEADING_DEG = 3.0;
        /** TUNE: the reset needs the robot below this speed (in/s). */
        public static final double ODOMETRY_FIX_STILL_IN_S = 2.0;
        /** TUNE: the reset needs the robot below this turn rate (deg/s). */
        public static final double ODOMETRY_FIX_STILL_DEG_S = 10.0;
        /** ADD: time to scoop POLLEN off the floor (s); a step may override it. */
        public static final double INTAKE_DWELL_FLOOR_SEC = 2.0;
        /** ADD: GARDEN dwell (s). It changes nothing on the robot now: the GARDEN always wiggles. */
        @KineticTunable(exclude = true)
        public static double INTAKE_DWELL_GARDEN_SEC = 3.0;
        /** TUNE: the line-up is this far straight behind the pick-up pose (in). Never sideways into the row: that knocks POLLEN away. */
        public static final double INTAKE_LINEUP_STANDOFF_IN = 7.0;
        /** TUNE: share of cruise speed for the straight drive in and back-out (0-1). */
        public static final double INTAKE_APPROACH_SPEED_FRACTION = 0.3;
        /** TUNE: GARDEN SWEEP: the line-up is this far behind the pick-up pose, along the row (in); 2.7 in clear of the row's end. */
        public static final double GARDEN_SIDE_LINEUP_STANDOFF_IN = 14.0;
        /** TUNE: GARDEN SWEEP: plan time on top of its legs and stops (s). From the simulation: measure it on the field. */
        public static final double GARDEN_SIDE_PLAN_EXTRA_SEC = 1.0;
        /** TUNE: GARDEN SWEEP: share of cruise speed along the row and back out (0-1); 0.2 for a first test. */
        public static final double GARDEN_SIDE_SPEED_FRACTION = 0.3;
        /** TUNE: gap from the wedge tips to the audience wall at the GARDEN pick-up (in); 0 lets a small overshoot touch the wall. */
        public static final double GARDEN_FRONT_GAP_IN = 0.2;
        /** TUNE: GARDEN wiggles: wall, wait, back up, wall, wait. At most 1, so a GARDEN route fits the 30 s AUTO. */
        @KineticTunable(exclude = true, min = 0, max = 1)
        public static int GARDEN_WIGGLE_COUNT = 1;
        /** VERIFY: GARDEN POLLEN the robot can take in AUTO; the wedges funnel the corner one in too. */
        public static final int GARDEN_REACHABLE_POLLEN = 4;
        /** TUNE: wait at the GARDEN wall, intake on, each time before it backs up (s). */
        public static final double GARDEN_WALL_PAUSE_SEC = 1.0;
        /** TUNE: slower than GARDEN_WALL_STALL_SPEED_IN_S for this long near the wall = at the wall (s). */
        public static final double GARDEN_WALL_STALL_SEC = 0.2;
        /** TUNE: the speed for that (in/s). */
        public static final double GARDEN_WALL_STALL_SPEED_IN_S = 2.0;
        /** TUNE: a GARDEN pick-up first slides onto the side wall, at most this long (s); 0 = no seat. Without it a wedge hit the corner POLLEN. */
        @KineticTunable(exclude = true, units = "s", min = 0, max = 2)
        public static double GARDEN_SEAT_TIMEOUT_SEC = 1.0;
        /** TUNE: plan time of that seat (s), at most GARDEN_SEAT_TIMEOUT_SEC. */
        @KineticTunable(exclude = true, units = "s", min = 0, max = 2)
        public static double GARDEN_SEAT_PLAN_SEC = 0.5;
        /** TUNE: a stop this soon after the seat starts does not count as the wall (s): the robot starts from rest. */
        public static final double GARDEN_SEAT_SPINUP_SEC = 0.3;
        /** TUNE: sideways power of the seat (0-1); slow, so the bumper does not bounce. */
        public static final double GARDEN_SEAT_STRAFE_POWER = 0.25;
        /** TUNE: against the side wall the odometry x is reset, unless that moves it more than this (in); 0 = never. */
        public static final double GARDEN_SEAT_MAX_CORRECTION_IN = 4.0;
        /** TUNE: after the seat the robot aims this far into the side wall (in), so the bumper stays on it. */
        public static final double GARDEN_SIDE_PRESS_IN = 0.25;
        /** TUNE: least time between two POLLEN of a volley (s): the flywheel must recover. */
        public static final double TIME_PER_SHOT_MIN_SEC = 0.35;
        /** ADD: time per POLLEN of a volley (s), from the feeder power. Time 10 volleys of 4. */
        @KineticTunable(exclude = true, units = "s", min = 0.01)
        public static double TIME_PER_SHOT_SEC = timePerShotAt(Shooter.FEEDER_FORWARD_POWER);
        /** TUNE: time from the tipping POLLEN leaving the shooter until the tip is done (s). */
        public static final double TIP_SETTLE_PLAN_SEC = 5.5;
        /** VERIFY: POLLEN flight time from the shooter into the cell (s). */
        public static final double BALL_FLIGHT_SEC = 0.5;
        /** ADD: tipping POLLEN landing to the feeder stopped (s): the camera must see the cell swing first. */
        public static final double TIP_STOP_LATENCY_SEC = 0.85;
        /** VERIFY: when the partner's first tip is done (s from AUTO start). A guess: agree it with the partner. */
        public static final double PARTNER_FIRST_TIP_DONE_SEC = 12.0;
        /** TUNE: seating on the FLOWER collect spot: power per inch still to go. */
        public static final double FLOWER_SEAT_KP_PER_IN = 0.12;
        /** TUNE: seating: least push (0-0.5) when stopped short; it grows to 0.25 if the robot stays stuck. */
        public static final double FLOWER_SEAT_MIN_POWER = 0.1;
        /** TUNE: seated = stopped within this distance of the collect spot (in). */
        @KineticTunable(exclude = true, units = "in", min = 0.01)
        public static double FLOWER_SEAT_POSITION_TOLERANCE_IN = 0.4;
        /** TUNE: seated = turned to the collect heading within this (deg). */
        @KineticTunable(exclude = true, units = "deg", min = 0.01)
        public static double FLOWER_SEAT_HEADING_TOLERANCE_DEG = 2.0;
        /** TUNE: M^2 (route 9): share of cruise speed of the last slide into the LOADING ZONE (0-1); below 0.3 the route is too long. */
        @KineticTunable(exclude = true, min = 0.3, max = 1)
        public static double M2_SLIDE_SPEED_FRACTION = 0.4;
        /** TUNE: M^2: share of cruise speed of the creep to its hold (0-1); slower is not clear of Team M's spot by 13.5 s. */
        @KineticTunable(exclude = true, min = 0.35, max = 1)
        public static double M2_CREEP_SPEED_FRACTION = 0.35;

        /** Time between two POLLEN (s) at feeder power 0-1: full-power time / power, at least TIME_PER_SHOT_MIN_SEC. */
        public static double timePerShotAt(double feederPower) {
            return feederPower > 0.0 ? Math.max(FEED_SEC_PER_POLLEN_AT_FULL_POWER / feederPower, TIME_PER_SHOT_MIN_SEC)
                    : Double.POSITIVE_INFINITY;
        }
    }
}
