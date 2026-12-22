// STUDENTS change this file: robot sizes, shooter, camera mount, driving feel, intake powers and auto timings.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticRoles;
import com.kinetic.KineticTunable;

/**
 * Robot-day settings (RED frame; BLUE = RED turned 180 degrees). Units: _IN in, _DEG deg, _SEC s, _TPS ticks/s, _FRAC 0-1.
 * Markers: FIXED (manual, field CAD or team rule: do not change), ADD (measure it), VERIFY (check once), TUNE (adjust),
 * MEASURED (done), CAD (from the robot CAD), DRAWING (from the robot drawing), Derived (made from other numbers).
 * Non-final = live on Kinetic.
 * A {@code @KineticTunable} line gives Kinetic the units and the allowed range; Kinetic refuses an edit outside that range.
 * Each range is the same as the INIT check's rule for that one setting (min 0.01 = "above 0"), so Kinetic cannot save a value
 * that rule refuses. A rule between two settings (edges vs LENGTH_IN, tag min vs max range) can still refuse an auto at INIT.
 * Buttons: Controls. Rules: GameRules, FieldGeometry (ask a mentor). DS names: HardwareNames. Pedro drive tuning: pedro/Constants.java.
 * Advanced (ask a mentor): AutoAimSettings, AutoPlanning, DiagnosticsSettings.
 */
public final class BioBuzzConstants {
    private BioBuzzConstants() {
    }

    /** "Group.NAME" of each constant still marked ADD; INIT lists them. Remove a name when its marker changes. */
    @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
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

        /** MEASURED (2026-12-16, user tape): wedge tips to the back bumper (in), 428.42 mm; FRONT + REAR add up to it. Start cube 18 in (R102). */
        public static final double LENGTH_IN = 16.867;
        /** DRAWING (2026-12-09): width over the side bumpers and hubcaps (in), 457.0 mm; LEFT + RIGHT add up to it. Start cube 18 in. */
        public static final double WIDTH_IN = 17.992;

        // Distances from the center of rotation (the robot's POSITION) to each edge; it is NOT the middle of the robot.
        // Final (code only): DashboardSetup sends them to Kinetic once when the robot app starts.
        /** MEASURED (2026-12-16): center of rotation (middle of the 4 mecanum wheels) to the FRONT edge, the wedge tips (in): 16.867 - 8.228 rear. */
        public static final double FRONT_EXTENT_IN = 8.639;
        /** DRAWING (2026-12-09): center of rotation to the REAR, the back bumper (in), 209.0 mm. */
        public static final double REAR_EXTENT_IN = 8.228;
        /** DRAWING (2026-12-09): center of rotation to the LEFT and RIGHT edges, the side bumpers and hubcaps (in), 228.5 mm. */
        public static final double LEFT_EXTENT_IN = 8.996;
        public static final double RIGHT_EXTENT_IN = 8.996;
        /** CAD (2026-12-07): height of the tallest part, the Limelight's top screw heads (in). */
        @KineticTunable(units = "in",
                description = "Height of the robot's tallest part, the Limelight's top screws; the INIT check refuses more than 18 in and uses it for HIVE clearance.")
        public static double HEIGHT_IN = 15.10;
        /** MEASURED: ball exit forward of the center of rotation (in), 2.65 in from the frame back (2.85 in from the bumper); negative = behind. */
        @KineticTunable(units = "in",
                description = "Where the ball leaves the shooter, forward of the center of rotation; negative is behind it, and it sets the shot range.")
        public static double LAUNCH_POINT_FORWARD_IN = -5.381;
        /** MEASURED (2026-12-02): ball path left of the center line (in); negative = right. The flywheel middle is 5 mm right. */
        @KineticTunable(units = "in",
                description = "Sideways offset of the ball path left of the robot center line; negative is right, and it shifts where the robot aims.")
        public static double LAUNCH_POINT_LEFT_IN = -0.197;
        /** CAD (2026-12-16): front of the chassis U-channel, ahead of the center of rotation (in); the shovel's back edge. */
        public static final double FRAME_FRONT_IN = 7.087;
        // Two corner WEDGES (goBILDA triangles, left and right the same) stick out past the frame up to FRONT_EXTENT_IN.
        // Seen from above each is a triangle: (FRAME_FRONT_IN, inner side), (FRONT_EXTENT_IN, outer side), (FRAME_FRONT_IN, outer side).
        /** CAD (2026-12-16): wedge corner on the frame, nearest the center line (in, to the side); its slanted face funnels POLLEN in. */
        public static final double WEDGE_INNER_SIDE_IN = 5.197;
        /** CAD (2026-12-16): wedge outer edge and tip, from the center line (in, to the side). */
        public static final double WEDGE_OUTER_SIDE_IN = 8.583;
        // The three SHOVEL_* numbers below are the CURRENT shovel's. Code reads them through Shovel.extendedReachIn(), swingReachIn()
        // and halfWidthIn(), which give the V2 numbers (Shovel.V2_*) instead when Shovel.VERSION is V2.
        /** CAD (2026-12-16): shovel tip ahead of the center of rotation when extended, plates level (in). */
        public static final double SHOVEL_EXTENDED_REACH_IN = 12.425;
        /** CAD (2026-12-16): farthest the shovel reaches ahead while it swings out or in, 30 deg above the extended pose (in). */
        public static final double SHOVEL_SWING_REACH_IN = 13.06;
        /** CAD (2026-12-16): half the shovel's width, its arms, from the center line (in). */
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

        /** VERIFY (ask a mentor): fastest flywheel speed Kinetic accepts (ticks/s); the motor tops out near 2800. */
        public static final double FLYWHEEL_MAX_TPS = 2800.0;
        /**
         * TUNE: right-trigger shot speed (both TeleOps) and Robot Check (ticks/s); set separately from SHOT_TABLE.
         * Kinetic min 2: always above the lowest MANUAL_MIN_TPS (1). Keep it above MANUAL_MIN_TPS (the INIT check warns).
         */
        @KineticTunable(units = "ticks/s", min = 2, max = FLYWHEEL_MAX_TPS,
                description = "Flywheel speed of the right-trigger shot in both TeleOps and Robot Check; raise it to shoot farther without SHOT_TABLE.")
        public static int MANUAL_TARGET_TPS = 1125;   // squishy flywheel + weight (see SHOT_TABLE for the history)
        /** TUNE: the right-trigger shot feeds only above this flywheel speed (ticks/s), scaled with the speed trim. At least 1. */
        @KineticTunable(units = "ticks/s", min = 1, max = FLYWHEEL_MAX_TPS,
                description = "The right-trigger shot feeds only once the flywheel is above this speed; raise it so balls leave closer to full speed.")
        public static int MANUAL_MIN_TPS = 822;       // same share of the target as 950 of 1300
        /** FIXED (ask a mentor): fastest speed the Manual TeleOp D-pad may reach (ticks/s); ConstantsCheck and Kinetic both use it. */
        public static final double MANUAL_SPEED_TOP_TPS = 2400.0;
        /** TUNE: Manual TeleOp shoot speed change per D-pad press (ticks/s). */
        @KineticTunable(units = "ticks/s", min = 0.01,
                description = "How much one Manual TeleOp D-pad press changes the shoot speed; raise it for coarser, faster speed changes.")
        public static double MANUAL_SPEED_STEP_TPS = 25.0;
        /**
         * TUNE: slowest and fastest shoot speed the Manual TeleOp D-pad can set (ticks/s). Keep MIN below MAX and MANUAL_TARGET_TPS
         * between them: if not, the INIT screen warns and Manual TeleOp uses the nearest end (or ignores the D-pad if MIN is not below MAX).
         */
        @KineticTunable(units = "ticks/s", min = 0.01,
                description = "Slowest shoot speed the Manual TeleOp D-pad can set; keep it below MANUAL_SPEED_MAX_TPS and MANUAL_TARGET_TPS.")
        public static double MANUAL_SPEED_MIN_TPS = 800.0;
        @KineticTunable(units = "ticks/s", min = 0.01, max = MANUAL_SPEED_TOP_TPS,
                description = "Fastest shoot speed the Manual TeleOp D-pad can set, up to MANUAL_SPEED_TOP_TPS; keep it above MANUAL_TARGET_TPS.")
        public static double MANUAL_SPEED_MAX_TPS = 1600.0;
        /**
         * TUNE: flywheel speed by range {range_in, velocity_tps}, sorted; range = ball exit to aim point. Used 33-43 in (user, 2026-12-16; it also scored at 30)
         * Speed that scored, same ranges, by flywheel (ticks/s): goBILDA flywheel 1300; goBILDA flywheel + weight 1175;
         * squishy flywheel + weight 1125 (now, 2026-12-04). Change the flywheel = re-check this table and MANUAL_TARGET_TPS.
         * The anchor start range (40.1 in with the wedges, 2026-12-16) is computed: re-measure the distance from the ball exit to the cell opening center with a tape.
         */
        @KineticTunable(units = "in, ticks/s", min = 0.01, max = FLYWHEEL_MAX_TPS,  // checks every number in the table
                description = "Rows of range from ball exit to aim point and the flywheel speed that scores there; the robot interpolates between rows.")
        public static double[][] SHOT_TABLE = {
                {33.0, 1125.0},
                {37.0, 1125.0},
                {43.0, 1125.0}};
        /** TUNE: Shooter Tuner steps: speed (ticks/s) and range (in), normal and big (left bumper held). */
        @KineticTunable(units = "ticks/s",
                description = "Shooter Tuner flywheel speed change per normal press; raise it for bigger steps while finding a row's speed.")
        public static double TUNER_SPEED_STEP_TPS = 10.0;
        @KineticTunable(units = "ticks/s",
                description = "Shooter Tuner flywheel speed change per press with the left bumper held, for big jumps toward a new speed.")
        public static double TUNER_SPEED_BIG_STEP_TPS = 50.0;
        @KineticTunable(units = "in",
                description = "Shooter Tuner range change per normal press; raise it for coarser range steps when recording SHOT_TABLE rows.")
        public static double TUNER_RANGE_STEP_IN = 0.5;
        @KineticTunable(units = "in",
                description = "Shooter Tuner range change per press with the left bumper held, for moving quickly to a far test range.")
        public static double TUNER_RANGE_BIG_STEP_IN = 2.0;
        /** TUNE: range the Shooter Tuner starts at (in), near the anchor shot spot (40.1 in with the wedges, 2026-12-16). */
        @KineticTunable(units = "in",
                description = "Range the Shooter Tuner starts at, near the anchor shot spot; set it to where most test shots are taken.")
        public static double TUNER_START_RANGE_IN = 39.0;
        /** TUNE: the planner aims this far inside each end of the shot table (in). */
        @KineticTunable(units = "in",
                description = "The planner aims this far inside each end of SHOT_TABLE; raising it avoids the edge rows but narrows the usable range.")
        public static double RANGE_MARGIN_IN = 1.5;
        /** VERIFY: send this flywheel PIDF to the motor at INIT and when a gain changes (goBILDA StarterBot values; max ~2800 ticks/s). */
        @KineticTunable(whileRunning = false,  // locked while RUNNING; gains are sent live only while this is on
                description = "When on, the flywheel PIDF gains go to the motor at INIT and whenever a gain changes; off keeps the motor's own gains.")
        public static boolean FLYWHEEL_APPLY_PIDF = true;
        @KineticTunable(role = KineticRoles.GAIN, min = 0,  // GAIN in class Shooter: the Kinetic PID tuner finds all 4
                description = "Proportional gain of the flywheel velocity loop; raising it corrects speed errors harder but can cause oscillation.")
        public static double FLYWHEEL_PIDF_P = 40.0;
        @KineticTunable(role = KineticRoles.GAIN, min = 0,
                description = "Integral gain of the flywheel velocity loop; raising it removes steady speed error faster but can overshoot after a shot.")
        public static double FLYWHEEL_PIDF_I = 0.0;
        @KineticTunable(role = KineticRoles.GAIN, min = 0,
                description = "Derivative gain of the flywheel velocity loop; raising it damps speed swings but amplifies encoder noise.")
        public static double FLYWHEEL_PIDF_D = 0.0;
        @KineticTunable(role = KineticRoles.GAIN, min = 0,
                description = "Feedforward gain of the flywheel velocity loop; raising it gives more base power for the target speed before P corrects.")
        public static double FLYWHEEL_PIDF_F = 12.5;
        /** FIXED (team rule): true = the flywheel BRAKES when stopped; coasting can throw a loose POLLEN out. Final, so Kinetic cannot change it. */
        public static final boolean FLYWHEEL_BRAKE_ON_STOP = true;
        /** TUNE: flywheel speed between volleys (ticks/s); 0 = stopped. */
        @KineticTunable(units = "ticks/s", min = 0, max = FLYWHEEL_MAX_TPS,
                description = "Flywheel speed held between volleys, 0 to stop it; raising it shortens spin-up but uses more battery.")
        public static double FLYWHEEL_IDLE_TPS = 0.0;
        /** Largest "at speed" window fraction allowed (0.5 = 50 %); ConstantsCheck and Kinetic both use it. */
        public static final double AT_SPEED_FRAC_MAX = 0.5;
        /** TUNE: "at speed" window below and above the target (fraction of target). Read at INIT: Kinetic locks them while RUNNING. */
        @KineticTunable(min = 0.01, max = AT_SPEED_FRAC_MAX, whileRunning = false,
                description = "How far below the target, as a fraction of it, still counts as at speed; raising it feeds sooner but at a lower speed.")
        public static double AT_SPEED_BELOW_FRAC = 0.06;
        @KineticTunable(min = 0.01, max = AT_SPEED_FRAC_MAX, whileRunning = false,
                description = "How far above the target, as a fraction of it, still counts as at speed; raising it tolerates more overshoot.")
        public static double AT_SPEED_ABOVE_FRAC = 0.06;
        /** TUNE: slack added to both ends of the window for encoder noise (ticks/s). Read at INIT. */
        @KineticTunable(units = "ticks/s", min = 0, whileRunning = false,
                description = "Slack added to both ends of the at-speed window for encoder noise; raise it if ready flickers on a steady flywheel.")
        public static double AT_SPEED_FLOOR_TPS = 20.0;
        /** TUNE: time inside the window before ready, then outside it before not ready (s; keep the second short). */
        @KineticTunable(units = "s", min = 0,
                description = "Time the flywheel must stay inside the at-speed window before it counts as ready; raising it waits for a steadier speed.")
        public static double AT_SPEED_RISE_SEC = 0.10;
        @KineticTunable(units = "s", min = 0,
                description = "Time outside the at-speed window before ready is dropped; keep it short so a speed dip stops feeding quickly.")
        public static double AT_SPEED_FALL_SEC = 0.03;
        /**
         * VERIFY on the robot (shop test): feeder servo power while feeding (0-1; the stock StarterBot uses 1.0). 0.3 (starter code);
         * 0.4 was tried 2026-12-16 and set back to 0.3 the same day.
         */
        @KineticTunable(min = 0.01, max = 1,
                description = "Feeder servo power while feeding balls into the flywheel; raising it feeds faster and shortens the planned time per shot.")
        public static double FEEDER_FORWARD_POWER = 0.3;
        /**
         * TUNE: feeder power (0-1) while the shovel collects a FLOWER (AUTO and LT), gate closed: a very slow push forward so the
         * POLLEN do not stick on the feeder (field 2026-12-16: the next volley jammed). 0 = off.
         */
        @KineticTunable(min = 0, max = 0.2,
                description = "Very slow forward feeder push while the shovel collects a FLOWER, so POLLEN do not stick; 0 turns it off.")
        public static double FEEDER_FLOWER_CREEP_POWER = 0.05;
        /** VERIFY: feeder and flywheel power while clearing a jam backward (0 to Controls.UNJAM_MAX_POWER). Slow: free the ball. */
        @KineticTunable(min = 0.01, max = Controls.UNJAM_MAX_POWER,
                description = "Feeder power while clearing a jam backward; keep it slow so the ball is freed instead of thrown.")
        public static double FEEDER_REVERSE_POWER = 0.15;
        @KineticTunable(min = 0.01, max = Controls.UNJAM_MAX_POWER,
                description = "Flywheel power while clearing a jam backward; raising it pulls a stuck ball out harder.")
        public static double FLYWHEEL_UNJAM_POWER = 0.15;
        /** VERIFY: true if "forward" feeds the ball the wrong way. */
        @KineticTunable(description = "Turn on if feeder forward pushes the ball the wrong way.")
        public static boolean FEEDER_INVERTED = false;
        /** TUNE: how shots are counted, and how the feeder follows the flywheel. */
        @KineticTunable(description = "How fired POLLEN are counted: TIMED by feed time, DIP by flywheel speed dips, or HYBRID by dips with a timeout.")
        public static ShotCountMode SHOT_COUNT_MODE = ShotCountMode.HYBRID;
        @KineticTunable(description = "CONTINUOUS keeps feeding after the first ball; GATED_PER_BALL feeds only while the flywheel is at speed.")
        public static FeedMode FEED_MODE = FeedMode.GATED_PER_BALL;
        /** TUNE: a ball counts as fired when the speed dips this far below target (fraction). Measure with the Shooter Tuner. */
        @KineticTunable(min = 0.01, max = 0.49,
                description = "A ball counts as fired when flywheel speed dips this fraction below target; raise it if noise counts false shots.")
        public static double SHOT_DIP_FRAC = 0.05;
        /** TUNE: no second shot is counted this soon after a dip (s); keep below the time between balls. */
        @KineticTunable(units = "s", min = 0,
                description = "No second shot is counted this soon after a dip; raise it if one ball counts twice, but keep it under the ball gap.")
        public static double SHOT_REFRACTORY_SEC = 0.15;
        /** TUNE: feeder time per ball in TIMED and HYBRID mode (s). */
        @KineticTunable(units = "s", min = 0.01,
                description = "Feeder run time per ball in TIMED and HYBRID mode; raise it if balls are left behind at the end of a volley.")
        public static double FEED_SECONDS_PER_SHOT = 0.9;
        /** TUNE: AUTO only: longest one volley may last, whatever the count says (s). TeleOp feeds until RT is let go. */
        @KineticTunable(units = "s", min = 0.01,
                description = "Longest one AUTO volley may last whatever the count says; raising it gives stuck balls more time but costs route time.")
        public static double VOLLEY_MAX_SEC = 7.0;
        /**
         * TUNE: AUTO only: no new ball for this long while feeding = hopper empty (s); keep above the time between balls (about 0.55 s of
         * feeder time per ball, 2026-12-16). 1.2 (was 1.8: an empty hopper wasted 1.8 s). No ball at all: this + 0.5 s. TeleOp feeds until RT is let go.
         */
        @KineticTunable(units = "s", min = 0.7, max = 3,
                description = "AUTO ends a volley as hopper empty after this long feeding with no new ball; raising it wastes time on an empty hopper.")
        public static double EMPTY_AFTER_LAST_SHOT_SEC = 1.2;
        /**
         * TUNE (field 2026-12-18: after a FLOWER collect the second volley fed 1.7 s with no dip and ended "empty" with all 4 POLLEN still
         * inside): AUTO only, a volley holding POLLEN from a collect (a FLOWER or the GARDEN) since the last volley waits this much longer
         * (s) for its first ball (the no-ball rule: EMPTY_AFTER_LAST_SHOT_SEC + 0.5 s + this), waits AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC
         * between balls, and runs the intake IN while it feeds for the whole volley, until the counted shots reach the POLLEN it held at
         * the start (field audit 2026-12-18: the POLLEN left after a collect do not reach the feeder without the intake). Small G407 risk:
         * the intake could pull in a loose POLLEN at the shooting spot (none lie there on plan); never in a pre-load volley. 0 = off (no
         * push, no longer windows). 0 to 3.
         */
        @KineticTunable(units = "s", min = 0, max = 3,
                description = "Extra AUTO wait for the first ball of a volley holding collected POLLEN, with the intake pushing; 0 turns this help off.")
        public static double AFTER_FLOWER_FIRST_BALL_EXTRA_SEC = 1.5;
        /**
         * TUNE (field audit 2026-12-18: 2 volleys after a FLOWER collect ended "empty" 1.18-1.19 s of feeding after a counted shot with
         * POLLEN still inside): AUTO only, a volley holding POLLEN from a collect (AFTER_FLOWER_FIRST_BALL_EXTRA_SEC above 0) ends "empty"
         * only after this long (s) of feeding with no new ball, instead of EMPTY_AFTER_LAST_SHOT_SEC, while it has counted fewer shots
         * than it held; the intake pushes meanwhile (small G407 risk, see AFTER_FLOWER_FIRST_BALL_EXTRA_SEC). Those volleys skip the
         * "dips missed" stop (1 ball more than held x FEED_SECONDS_PER_SHOT of feeding): slow balls add up past it. Pre-load volleys keep
         * EMPTY_AFTER_LAST_SHOT_SEC and that stop. 0.7 to 3.
         */
        @KineticTunable(units = "s", min = 0.7, max = 3,
                description = "Feeding time with no new ball before an AUTO volley holding collected POLLEN counts as empty; raise it if POLLEN are left.")
        public static double AFTER_COLLECT_EMPTY_AFTER_SHOT_SEC = 2.0;
        /**
         * User 2026-12-18: AUTO only. After a FLOWER collect that took POLLEN, the intake keeps running on the drive to the next
         * volley (through the aim and spin-up) and through that volley until its counted shots reach what it held, so the first ball
         * comes sooner. Only while the next step that runs is that volley: a LATE branch, a give-up or a park-guard cut (no volley next)
         * turns it off at once, and so does a stop. Not after the GARDEN; the shovel still stows at once and the feeder creep stays
         * shovel-out only. Small G407 risk, now over the drive too: a loose POLLEN met on the way could come in (none lie there on plan).
         * false = off once clear of the FLOWER (before 2026-12-18).
         */
        @KineticTunable(description = "AUTO keeps the intake on from a FLOWER collect through the drive to the next volley and that volley; false turns it off once clear of the FLOWER.")
        public static boolean AUTO_INTAKE_CARRY_TO_VOLLEY = true;
    }

    /** goBILDA RGB INDICATOR LIGHT (3118-0808-0002) on a servo port: the servo position picks the color. */
    @KineticTunable(label = "Indicator light", description = "The goBILDA RGB light: on or off, flash rates and the end-game warning timing.")
    public static final class Light {
        private Light() {
        }

        /** FIXED (goBILDA): servo positions of each color (hub default pulse range; 0 = off). */
        public static final double OFF = 0.0;
        public static final double RED = 0.277;
        public static final double ORANGE = 0.333;
        public static final double YELLOW = 0.388;
        public static final double SAGE = 0.444;
        public static final double GREEN = 0.5;
        public static final double AZURE = 0.555;
        public static final double BLUE = 0.611;
        public static final double INDIGO = 0.666;
        public static final double VIOLET = 0.722;
        public static final double WHITE = 1.0;
        /** TUNE: false = light always off (the code still runs). */
        @KineticTunable(description = "Turn off to keep the indicator light dark; the light code still runs.")
        public static boolean ENABLED = true;
        /** TUNE: fast flash (faults, shooting) and slow flash (busy, end game), flashes per second. */
        @KineticTunable(units = "Hz", min = 0.5, max = 10,
                description = "Flash rate for faults and shooting; raise it for a faster, more urgent flash.")
        public static double FAST_FLASH_HZ = 5.0;
        @KineticTunable(units = "Hz", min = 0.5, max = 10,
                description = "Flash rate for busy and end-game states; raise it for a quicker slow flash.")
        public static double SLOW_FLASH_HZ = 2.0;
        /** TUNE: TELEOP time (s after PLAY) from which the light flashes the end-game warning: 100 = the END GAME, the last 20 s of the 2:00. */
        @KineticTunable(units = "s", min = 0, max = 120,
                description = "TeleOp time after PLAY when the end-game warning flash starts; 100 marks the last 20 s of the match.")
        public static double END_GAME_FROM_SEC = 100.0;
        /** TUNE: the first this many seconds of the end game, the white flash shows over everything but a fault (s). */
        @KineticTunable(units = "s", min = 0, max = 30,
                description = "For this long at the start of the end game, the white flash shows over everything but a fault.")
        public static double END_GAME_ALERT_SEC = 5.0;
    }

    /**
     * GATE: a servo arm between the feeder and the flywheel (goBILDA 2000-0025-0003 dual mode servo, in SERVO mode: programmer "S").
     * Seen from above: MIDDLE (1500 us, the programmer's "P" key) = arm straight up, toward the robot's FRONT.
     * CLOSED = arm 20 deg up from straight left (70 deg from middle, also at INIT). OPEN = arm 60 deg up from straight left (30 deg from middle).
     * It may open while the robot aims and spins up, but only while the robot stands still (STILL_*); with no speed reading
     * (no odometry) only once the flywheel is at speed. The feeder waits until it is fully open; it closes when shooting ends.
     */
    @KineticTunable(label = "Gate", description = "The servo arm between feeder and flywheel: open and closed angles and when it may open early.")
    public static final class Gate {
        private Gate() {
        }

        /** VERIFY: the servo's pulse range (us). goBILDA dual mode servo: 500-2500 us = its full 300 deg; middle 1500 us = position 0.5. */
        public static final double PWM_MIN_US = 500.0;
        public static final double PWM_MAX_US = 2500.0;
        /** VERIFY: degrees the servo turns over that whole pulse range (goBILDA dual mode servo: 300). */
        public static final double SERVO_RANGE_DEG = 300.0;
        /** MEASURED (2026-12-09, set on the robot): closed = arm this far (deg) from the middle toward the LEFT: 70 = 20 deg up from straight left. */
        @KineticTunable(units = "deg", min = 0, max = 150,
                description = "Closed gate arm angle from the servo middle toward the left; raising it moves the closed arm closer to straight left.")
        public static double CLOSED_FROM_MIDDLE_DEG = 70.0;
        /** MEASURED (2026-12-09, set on the robot): open = arm this far (deg) from the middle toward the LEFT: 30 = 60 deg up from straight left. */
        @KineticTunable(units = "deg", min = 0, max = 150,
                description = "Open gate arm angle from the servo middle toward the left; lowering it opens the arm closer to straight up.")
        public static double OPEN_FROM_MIDDLE_DEG = 30.0;
        /** VERIFY: true = a LOWER servo position (shorter pulse) turns the arm toward the robot's LEFT. "Gate Servo Setup" shows it. */
        @KineticTunable(description = "Turn on if a lower servo position turns the gate arm toward the robot's left; Gate Servo Setup shows which.")
        public static boolean LEFT_IS_LOWER_POSITION = true;
        /** MEASURED (2026-12-09, slow-motion video 240 fps: about 0.25 s): time from the open command until the arm is fully open (s); the feeder waits this long. */
        @KineticTunable(units = "s", min = 0, max = 2,
                description = "Time from the open command until the gate arm is fully open; the feeder waits this long before it runs.")
        public static double OPEN_SEC = 0.25;
        /**
         * TUNE: the robot counts as NOT MOVING at or below this speed (in/s) and turn rate (deg/s), with no drive command. Only then may
         * the gate open early (while aiming and spinning up), so a POLLEN cannot roll into the flywheel. Never above
         * AutoShoot.SHOT_MAX_SPEED_IN_S and SHOT_MAX_OMEGA_DEG_S (3 in/s, 15 deg/s), the feeder's own limits: the gate uses the
         * lower one. Lower than the ALIGN limits (1.5 in/s, 8 deg/s) makes every pre-spun auto volley wait the whole OPEN_SEC
         * (a volley from a stop still hides it in the spin-up).
         */
        @KineticTunable(units = "in/s", min = 0.01, max = 3,
                description = "The gate may open early only at or below this robot speed; raising it opens sooner but can let a POLLEN roll in.")
        public static double STILL_SPEED_IN_PER_SEC = 3.0;
        @KineticTunable(units = "deg/s", min = 0.01, max = 15,
                description = "The gate may open early only at or below this turn rate; raising it opens sooner during small aim turns.")
        public static double STILL_TURN_DEG_PER_SEC = 15.0;
        /**
         * TUNE: the robot must be still this long (s) before the gate starts to open early (one speed reading near 0 is not enough);
         * moving again before the first POLLEN closes it.
         */
        @KineticTunable(units = "s", min = 0.05, max = 1,
                description = "The robot must be still this long before the gate opens early; raising it guards against one false zero speed reading.")
        public static double STILL_SEC = 0.05;     // 0.05 (was 0.1, 2026-12-16): the feeder still checks speed and aim per ball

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
     * THE SHOVEL: a goBILDA 2000-0025-0002 (25-2, torque) dual mode servo in SERVO mode (programmer "S"), Driver Station name "shovel",
     * Control Hub servo port 3. It rests against a hard stop and swings FORWARD and down over the front (servo straight on the pivot, no gears) to scoop a FLOWER's POLLEN into the
     * intake. Angles are measured from the hard stop. "Shovel Servo Setup" shows them; the FLOWER collect (BioBuzzRobot and AUTO) uses the rest.
     */
    @KineticTunable(label = "Shovel", description = "Shovel servo angles and every step of the FLOWER collect: drive in, wiggles, jogs and stowing.")
    public static final class Shovel {
        private Shovel() {
        }

        /** Which shovel is on the robot: CURRENT (the one on it since 2026-12-16) or V2 (the new CAD, shovel-v2/shovel-v2.md). */
        public enum Version {
            CURRENT,
            V2
        }

        /**
         * TUNE: the shovel on the robot. CURRENT until v2 is printed and installed. V2 swaps every shovel-dependent number at once:
         * the reach and swing (Robot.SHOVEL_* to V2_*), the drive in, the jog, the wiggles and the extend time (the V2 block below).
         * The code reads them through the accessors at the end of this class (extendedReachIn(), driveInMaxIn(), jogDeg(), ...).
         * The INIT screens show it ("Shovel: V2") and the match log lists the numbers in use. Locked while RUNNING.
         */
        @KineticTunable(label = "Shovel version", whileRunning = false,
                description = "Which shovel is on the robot: CURRENT, or V2 (the new CAD); V2 swaps the reach, drive in, jog, wiggles and extend time.")
        public static Version VERSION = Version.CURRENT;

        /** VERIFY: the servo's pulse range (us). goBILDA dual mode servo: 500-2500 us = its full 300 deg. */
        public static final double PWM_MIN_US = 500.0;
        public static final double PWM_MAX_US = 2500.0;
        /** VERIFY: degrees the servo turns over that whole pulse range (goBILDA dual mode servo: 300). */
        public static final double SERVO_RANGE_DEG = 300.0;
        /**
         * MEASURED (2026-12-16, "Shovel Servo Setup"): where the hard stop is (deg), counted from the servo's end of travel on the
         * hard-stop side (servo position 0 when FORWARD_IS_HIGHER_POSITION is true, 1 when false).
         */
        @KineticTunable(units = "deg", min = 0, max = 255,
                description = "Where the shovel hard stop sits, counted from the servo end of travel; every other shovel angle is measured from here.")
        public static double STOP_SERVO_DEG = 140.0;
        /** TUNE: stowed = this far (deg) off the hard stop, so the servo never pushes (stalls) against it but still holds the shovel in. */
        @KineticTunable(units = "deg", min = 0, max = 15,
                description = "Stowed shovel angle off the hard stop, so the servo never stalls against it; raising it holds the shovel looser.")
        public static double STOWED_DEG = 3.0;
        /** MEASURED (2026-12-16, "Shovel Servo Setup"): extended = this far (deg) from the hard stop, forward and down over the front. */
        @KineticTunable(units = "deg", min = 45, max = 180,
                description = "Extended shovel angle from the hard stop, forward and down over the front; raising it swings the shovel lower.")
        public static double EXTENDED_DEG = 130.0;
        /** MEASURED (2026-12-16): true = a HIGHER servo position (longer pulse) swings the shovel OUT (forward and down over the front). */
        @KineticTunable(description = "Turn on if a higher servo position swings the shovel out over the front.")
        public static boolean FORWARD_IS_HIGHER_POSITION = false;
        /** ADD: time from the extend command until the shovel is fully out (s); 25-2: 0.20-0.25 s per 60 deg, so about 0.55 s for 135 deg. */
        @KineticTunable(units = "s", min = 0.05, max = 2,
                description = "Time from the extend command until the shovel is fully out; the collect and Robot Check wait this long for it.")
        public static double EXTEND_SEC = 0.55;

        // ---- the FLOWER collect (BioBuzzRobot: hold LT at a FLOWER; AUTO: a FLOWER INTAKE step)
        /**
         * ADD: the gap (in) between the robot's FRONT edge and the FLOWER plate's outer edge where the robot stops, centered and facing
         * the FLOWER, before it puts the shovel out. Big enough that the extended shovel clears the FLOWER: check it on the field.
         * At least 4.5 in: while it swings the shovel reaches 13.06 - 8.639 = 4.42 in past the wedge tips. 8 = 2 in more room (2026-12-16).
         */
        @KineticTunable(units = "in", min = 4.5, max = 24,
                description = "Gap from the robot front to the FLOWER plate edge where the robot stops before the shovel goes out; at least the 4.5 in swing.")
        public static double COLLECT_STANDOFF_IN = 8.0;
        /**
         * ADD: the drive in stops after this far (in) even if the shovel never hits the FLOWER's back wall (the hard limit). At most
         * COLLECT_STANDOFF_IN. 7.0 (user field test 2026-12-18; steps 8 -> 7.5 -> 7.25 -> 6.25 -> 6.75 -> 7.0): the power is cut
         * COLLECT_ROLL_ALLOWANCE_IN (0.5) short, so the extended shovel tip stops about 2.75 in from the wall, 1.25 in in front of the
         * FLOWER's vertical bar (its face 1.5 in from the wall, measured); the robot then rolls on toward the planned end (tip 2.25 in
         * from the wall, 0.75 in in front of the bar), so the COLLECT_JOG_DEG jog swings up without grinding on the bar. 8 put the
         * tip 0.25 in into the bar; at 7.25 with no roll allowance the jog still touched it. ConstantsCheck keeps the planned end clear.
         */
        @KineticTunable(units = "in", min = 0.5, max = 24,
                description = "Hard limit on the collect drive in if the shovel never hits the FLOWER back wall; keep it at most COLLECT_STANDOFF_IN.")
        public static double COLLECT_DRIVE_IN_MAX_IN = 6.25;
        /**
         * TUNE: roll allowance (in): the FLOWER drive in and each wiggle's push in cut the power this much short of the planned end,
         * because the robot rolls on after the power is cut. 0.5 (user field test 2026-12-18: at 7.25 in with no allowance the jog
         * still touched the FLOWER bar). AUTO and TeleOp LT. Less than COLLECT_DRIVE_IN_MAX_IN (ConstantsCheck).
         */
        @KineticTunable(units = "in", min = 0, max = 2,
                description = "The FLOWER drive in and wiggle push-ins stop this much short of the planned end, for the roll after the power is cut.")
        public static double COLLECT_ROLL_ALLOWANCE_IN = 0.5;
        /**
         * ADD: the shovel stows only once the robot's FRONT edge is this far (in) from the FLOWER plate's outer edge again (backed out,
         * or driven away after LT was let go), so it never swings back while it may be inside the FLOWER. At least 4.5 in (the swing).
         */
        @KineticTunable(units = "in", min = 4.5, max = 24,
                description = "The shovel stows only once the front edge is this far from the FLOWER plate again; raising it stows later but safer.")
        public static double CLEAR_BEFORE_STOW_IN = 8.0;
        /** TUNE: power (0-1) of the wiggles and the drive out (backward). 0.2 (field 2026-12-16, was 0.25). */
        @KineticTunable(min = 0.05, max = 0.6,
                description = "Drive power of the collect wiggles and the drive out backward; raising it moves faster but can knock POLLEN away.")
        public static double COLLECT_DRIVE_POWER = 0.2;
        /** TUNE: forward power (0-1) of the first slow drive in. 0.2 (field 2026-12-16, was 0.25). */
        @KineticTunable(min = 0.05, max = 0.6,
                description = "Forward power of the first slow drive into the FLOWER; raising it reaches the back wall sooner but hits harder.")
        public static double COLLECT_DRIVE_IN_POWER = 0.2;
        /** TUNE: sideways power per in off the FLOWER's centerline while driving in and out (keeps it centered). 0.1 (was 0.05, 2026-12-16). */
        @KineticTunable(units = "1/in", min = 0, max = 0.5,
                description = "Sideways power per inch off the FLOWER centerline while driving in and out; raising it centers the robot harder.")
        public static double COLLECT_CENTER_KP_PER_IN = 0.1;
        /** TUNE: turn power per deg off facing the FLOWER while driving in and out (keeps it straight). 0.04 (was 0.02: the FLOWER base twisted it 4 deg). */
        @KineticTunable(units = "1/deg", min = 0, max = 0.2,
                description = "Turn power per degree off facing the FLOWER while driving in and out; raising it holds the heading straighter.")
        public static double COLLECT_HEADING_KP_PER_DEG = 0.04;
        /** TUNE: least sideways power (0-1) while more than 0.2 in off the centerline: a smaller power does not move a mecanum robot sideways. */
        @KineticTunable(min = 0, max = 0.2,
                description = "Least sideways power while more than 0.2 in off the centerline, since less does not move a mecanum robot sideways.")
        public static double COLLECT_CENTER_MIN_POWER = 0.08;
        /**
         * TUNE: AUTO only: line up this far (in) to the ROBOT's right of FLOWER 1's center (negative = left), for odometry drift.
         * Live on Kinetic. The match log shows each collect stage's offset ("in to the robot's left of center").
         */
        @KineticTunable(units = "in", min = -3, max = 3,
                description = "AUTO lines up this far to the robot's right of FLOWER 1's center to correct odometry drift; negative is left.")
        public static double COLLECT_FLOWER1_RIGHT_TRIM_IN = 0.0;
        /** TUNE: as COLLECT_FLOWER1_RIGHT_TRIM_IN for FLOWER 2. 0: the camera now resets the odometry at each shot (2026-12-16). */
        @KineticTunable(units = "in", min = -3, max = 3,
                description = "AUTO lines up this far to the robot's right of FLOWER 2's center; negative is left, and 0 since the camera resets odometry.")
        public static double COLLECT_FLOWER2_RIGHT_TRIM_IN = 0.0;
        /** TUNE: forward progress (in) that counts as still moving; less than this for COLLECT_STALL_SEC = the shovel hit the back wall. */
        @KineticTunable(units = "in", min = 0.01, max = 1,
                description = "Forward progress that still counts as moving; less than this for COLLECT_STALL_SEC means the shovel hit the back wall.")
        public static double COLLECT_PROGRESS_IN = 0.05;
        @KineticTunable(units = "s", min = 0.05, max = 2,
                description = "Time with too little progress before the drive in counts as stopped at the back wall; raising it pushes longer.")
        public static double COLLECT_STALL_SEC = 0.3;
        /**
         * TUNE: as COLLECT_STALL_SEC, for each wiggle's back-up (s): from a stop against the FLOWER at the slow power it may take a
         * moment to start moving (field 2026-12-16: FLOWER 1's wiggle ended at once, as "stuck").
         */
        @KineticTunable(units = "s", min = 0.05, max = 2,
                description = "Stall time of each wiggle back-up, longer since it starts from rest against the FLOWER; raise it if a wiggle ends at once.")
        public static double COLLECT_WIGGLE_STALL_SEC = 0.8;
        /** TUNE: time (s) the robot waits against the back wall with the intake on while the POLLEN roll down into it. */
        @KineticTunable(units = "s", min = 0, max = 10,
                description = "Time the robot waits at the back wall with the intake on while POLLEN roll in; raising it collects more but costs time.")
        public static double COLLECT_SEC = 1.5;
        /**
         * TUNE: after the wait, back up this far (in) and push in again, COLLECT_WIGGLE_COUNT times, shovel out, to knock POLLEN into the
         * intake. 0 = no wiggle. 2 (user 2026-12-18, was 4).
         */
        @KineticTunable(units = "in", min = 0, max = 4,
                description = "How far each wiggle backs up before pushing in again to knock POLLEN into the intake; 0 turns the wiggle off.")
        public static double COLLECT_WIGGLE_IN = 4.0;
        /** TUNE: how many wiggles (back and in again) after the wait. 1 (user 2026-12-18, was 2). */
        @KineticTunable(min = 1, max = 4,
                description = "How many back-and-in wiggles follow the wait at the back wall; each one adds about 1.4 s to the collect.")
        public static int COLLECT_WIGGLE_COUNT = 1;
        /**
         * TUNE: after backing clear of the FLOWER (CLEAR_BEFORE_STOW_IN), shovel still out and intake on, strafe this far (in) to the
         * left, then the same to the right of the line, then back to center; then the shovel stows. 0 = none. AUTO and TeleOp LT.
         * 1.0 (user 2026-12-18: one 2 in front-and-back wiggle, then this side-to-side one after the back-out).
         */
        @KineticTunable(units = "in", min = 0, max = 3,
                description = "After backing clear of the FLOWER, shovel out: strafe this far left, then right, then back to center before it stows; 0 = none.")
        public static double COLLECT_SIDE_WIGGLE_IN = 2.0;
        /**
         * TUNE: at the back wall, lift the shovel this far (deg, toward stowed) and back down, COLLECT_JOG_COUNT times. 0 = no jog.
         * 60 (user field test 2026-12-18). History: 60, then 90 (2026-12-16: aimed past the FLOWER's middle plate so the plate stops
         * the shovel; the servo can't sense a stall), back to 60 on the field.
         */
        @KineticTunable(units = "deg", min = 0, max = 90,
                description = "At the back wall the shovel lifts this far toward stowed and back down to shake POLLEN loose; 0 turns the jog off.")
        public static double COLLECT_JOG_DEG = 45.0;
        @KineticTunable(min = 0, max = 4, description = "How many shovel jogs run at the back wall during the COLLECT_SEC wait; 0 turns the jog off.")
        public static int COLLECT_JOG_COUNT = 2;
        /**
         * TUNE: time (s) up, then the same time back down, for one jog. Runs inside the COLLECT_SEC wait. 0.3 (was 0.15, too short).
         * The servo needs about 0.2-0.25 s for the 60 deg jog (0.3-0.4 s for 90 deg), so 0.3 s reaches the top.
         */
        @KineticTunable(units = "s", min = 0.05, max = 1,
                description = "Time up, then the same time back down, for one shovel jog; raise it if the shovel does not reach the plate.")
        public static double COLLECT_JOG_HALF_SEC = 0.5;
        /** MEASURED: time (s) the plan gives the seating on the FLOWER before the shovel goes out. Field 0.29-0.33 (2026-12-16 logs). */
        @KineticTunable(units = "s",
                description = "Time the route plan allows for seating on the FLOWER before the shovel goes out; it changes only the time estimate.")
        public static double COLLECT_SEAT_PLAN_SEC = 0.35;
        /** MEASURED: extra time (s) of the first drive in over its slow travel: the stall timer at the back wall and the slow end. Field 1.0-1.3 s in all (2026-12-16). */
        @KineticTunable(units = "s",
                description = "Extra plan time for the first drive in beyond its slow travel, covering the stall timer at the back wall and the slow end.")
        public static double COLLECT_DRIVE_IN_PLAN_EXTRA_SEC = 0.4;
        /**
         * TUNE (MEASURE again from the field logs): time (s) of one wiggle (back COLLECT_WIGGLE_IN and in again to the back wall). 1.4
         * was measured for the 4 in wiggle (field 1.33-1.48 s, 2026-12-16 logs). The 2 in wiggle (2026-12-18) is shorter (about 0.9 s
         * in the simulation), but 1.4 is kept until it is measured: the latest-partner-tip routes need that slack on the realistic drive.
         */
        @KineticTunable(units = "s",
                description = "Plan time for one wiggle back and in to the back wall; raise it if routes with FLOWER collects run late.")
        public static double COLLECT_WIGGLE_PLAN_SEC = 1.4;
        /**
         * TUNE (MEASURE on the field): time (s) the plan gives the side-to-side wiggle after the back-out (COLLECT_SIDE_WIGGLE_IN left,
         * right, back to center). 1.2 as a start for 1 in moves: 4 in sideways at COLLECT_DRIVE_POWER (about 10 in/s) and three stops;
         * each move gives up after 1 s, so it takes 3 s at most. AUTO also skips the wiggle unless this and the rest still fit.
         */
        @KineticTunable(units = "s",
                description = "Plan time for the side-to-side wiggle after the FLOWER back-out; raise it if routes with FLOWER collects run late.")
        public static double COLLECT_SIDE_WIGGLE_PLAN_SEC = 1.2;
        /**
         * TUNE: AUTO only: after backing clear of the FLOWER (and the side-to-side wiggle) the shovel stays down this long (s), intake on,
         * while the next drive starts: it pulls the last POLLEN in. 0 = stow at once. 0 (user 2026-12-18: no stay-down; was 0.75, 1.0,
         * 0.5). TeleOp is unchanged.
         */
        @KineticTunable(units = "s", min = 0, max = 2,
                description = "In AUTO the shovel stays down this long with the intake on after backing clear, pulling the last POLLEN in; 0 stows at once.")
        public static double AUTO_STOW_DELAY_SEC = 0.0;
        /**
         * TUNE (user 2026-12-19, the wall guard): least gap (in) the shovel keeps from a field wall, the HIVE or a FLOWER plate while it
         * stays out after backing clear of a FLOWER (AUTO: the side-to-side wiggle and AUTO_STOW_DELAY_SEC; TeleOp: the LT collect's
         * side-to-side wiggle). Every loop the guard (ShovelWallGuard) takes the shovel's swing envelope (swingReachIn() ahead,
         * halfWidthIn() each side; the extended shovel is inside it) at the Pinpoint pose and where the robot's velocity takes it in the
         * stow time (extendSec()); inside this margin it stows the shovel at once and logs it. Never during the FLOWER drive in, wait,
         * wiggles or back-out. The route checker plans the stay-down with the same margin. 0.5 to 6.
         */
        @KineticTunable(units = "in", min = 0.5, max = 6,
                description = "Least gap the out shovel keeps from a wall, the HIVE or a FLOWER after backing clear; closer and it stows at once.")
        public static double WALL_GUARD_MARGIN_IN = 2.0;
        /** TUNE: after LT is let go mid-collect, the shovel stows anyway after this long (s) even if odometry never shows it clear. */
        @KineticTunable(units = "s", min = 0.5, max = 10,
                description = "After LT is let go mid-collect, the shovel stows after this long even if odometry never shows it clear.")
        public static double STOW_TIMEOUT_SEC = 3.0;

        // ==== SHOVEL V2: every number that differs from the CURRENT shovel, all in this one block. Used only when VERSION = V2. ====
        // Source: the CAD (shovel-v2/shovel-v2.md, section 7 "Code settings to change with v2"). Each one is a one-line edit.
        // Checked 2026-12-19 in the full robot CAD with the v2 shovel installed ("Shovel V2 <1>" in 38063-2026-A Bertrand): the same
        // pose (146.26 deg from stowed) and every number below measured the same, so no value changed; the frame, the wedges
        // (FRONT_EXTENT_IN 8.639, WEDGE_* 5.197 / 8.583), the rear 8.228 and the height 15.10 did not move either.
        // Not here = the same for both shovels: the servo angles (the skids touch the floor at the same arm angle), the standoff and
        // clear gaps, the roll allowance, the powers, gains, stall and wait times, and the plan times.
        /**
         * CAD (shovel-v2.md; robot CAD 2026-12-19: 12.600, the TPU lip tip; the rigid PETG tray edge 11.55): V2 lip tip ahead of the
         * center of rotation, floor pose (in). CURRENT: Robot.SHOVEL_EXTENDED_REACH_IN 12.425.
         */
        public static final double V2_EXTENDED_REACH_IN = 12.60;
        /**
         * CAD (shovel-v2.md; robot CAD 2026-12-19: 13.8267 in at 34.25 deg above the floor pose, pivot radius 7.067): V2 farthest reach
         * while it swings (in). CURRENT: 13.06.
         */
        public static final double V2_SWING_REACH_IN = 13.83;
        /**
         * CAD (shovel-v2.md; robot CAD 2026-12-19: leg outer faces 6.6024 left / 6.5945 right; the tray is L 4.803, the skids 6.584):
         * V2 half width over its arms (in).
         */
        public static final double V2_HALF_WIDTH_IN = 6.60;
        /**
         * Derived: V2 least standoff and clear gap (in): it swings 13.83 - 8.639 = 5.19 in past the wedge tips, so at least 5.7 in
         * (shovel-v2.md). CURRENT: ConstantsCheck.COLLECT_SWING_GAP_MIN_IN 4.5 (4.42 in swing).
         */
        public static final double V2_COLLECT_SWING_GAP_MIN_IN = 5.7;
        /**
         * Derived: V2 longest drive in (in), so the V2 tip stops where the CURRENT one does on the field (7.0 in, 2026-12-18): about
         * 2.75 in from the wall at the power cut. Tip from the wall = plate edge 5.033 + standoff 8.0 - (drive in - roll 0.5) - (reach - 8.639).
         * CURRENT: 5.033 + 8.0 - 6.5 - (12.425 - 8.639 = 3.786) = 2.747. V2 reaches 12.60 - 12.425 = 0.175 in farther, so it drives in
         * 0.175 in less: 7.0 - 0.175 = 6.825 (5.033 + 8.0 - 6.325 - 3.961 = 2.747). The planned end is 2.247 in from the wall, 0.747 in
         * in front of the FLOWER bar face (1.5 in; the INIT check wants 0.25 in). Robot CAD 2026-12-19: the reach measured 12.600, so
         * 6.825 stays (the rigid PETG edge ends 3.297 in from the wall). shovel-v2.md keeps 7.0 (TPU tip 2.07 in from the wall
         * at the planned end, 0.57 in from the bar, past the bottom POLLEN's center): raise this toward 7.0 on the field if POLLEN stay.
         */
        @KineticTunable(units = "in", min = 0.5, max = 24,
                description = "V2 shovel only: hard limit on the collect drive in; 6.825 stops the longer V2 tip where 7.0 stops the current one.")
        public static double V2_COLLECT_DRIVE_IN_MAX_IN = 6.825;
        /** VERIFY (bench, shovel-v2.md "check"): V2 extend time (s); 392 g against 214 g, but the servo is far from its torque limit. */
        @KineticTunable(units = "s", min = 0.05, max = 2,
                description = "V2 shovel only: time from the extend command until the shovel is fully out; the collect waits this long for it.")
        public static double V2_EXTEND_SEC = 0.55;
        /** TUNE (shovel-v2.md: 8 to start): V2 jog (deg): the TPU lip clears the bar, lifts 0.8 in, and the rear edge stays at the roller. */
        @KineticTunable(units = "deg", min = 0, max = 90,
                description = "V2 shovel only: at the back wall the shovel lifts this far toward stowed and back down; 0 turns the jog off.")
        public static double V2_COLLECT_JOG_DEG = 8.0;
        /** TUNE (shovel-v2.md: 4, one ball per jog): V2 jogs at the back wall. */
        @KineticTunable(min = 0, max = 4, description = "V2 shovel only: how many shovel jogs run at the back wall; 0 turns the jog off.")
        public static int V2_COLLECT_JOG_COUNT = 4;
        /**
         * TUNE (shovel-v2.md: 0.15 to 0.2): V2 time up, then down, per jog (s). An 8 deg move takes about 0.05 s; 0.15 leaves time
         * for a ball to roll, and 4 x 0.3 s = 1.2 s is the same wait at the back wall as the CURRENT 2 x 0.6 s.
         */
        @KineticTunable(units = "s", min = 0.05, max = 1,
                description = "V2 shovel only: time up, then the same time back down, for one shovel jog.")
        public static double V2_COLLECT_JOG_HALF_SEC = 0.15;
        /** TUNE (shovel-v2.md keeps it): V2 wiggle back-up (in). 0 = no wiggle. */
        @KineticTunable(units = "in", min = 0, max = 4,
                description = "V2 shovel only: how far each wiggle backs up before pushing in again; 0 turns the wiggle off.")
        public static double V2_COLLECT_WIGGLE_IN = 2.0;
        /** TUNE (shovel-v2.md: 2, test 1 to 3): V2 wiggles; each re-seat puts the lip under the new bottom ball. */
        @KineticTunable(min = 1, max = 4,
                description = "V2 shovel only: how many back-and-in wiggles follow the wait at the back wall; each adds about 1.4 s.")
        public static int V2_COLLECT_WIGGLE_COUNT = 2;
        /** TUNE (shovel-v2.md: test 0): V2 side-to-side wiggle after the back-out (in); the walls hold the balls, so 0 saves about 1.2 s. */
        @KineticTunable(units = "in", min = 0, max = 3,
                description = "V2 shovel only: after backing clear, strafe this far left, then right, then back before it stows; 0 = none.")
        public static double V2_COLLECT_SIDE_WIGGLE_IN = 0.0;
        // ==== end of SHOVEL V2 ====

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

        /** VERIFY: the axes the Limelight uses; flip if Limelight Diagnostic shows left/right or up/down swapped. */
        @KineticTunable(description = "Axis order of the Limelight camera-space poses; switch it if Limelight Diagnostic shows axes swapped.")
        public static CameraSpaceConvention CAMERA_SPACE_CONVENTION = CameraSpaceConvention.OPENCV_RIGHT_DOWN_FORWARD;
        /** VERIFY: true if a positive tx means the tag is RIGHT of the crosshair, and a positive ty means ABOVE it. */
        @KineticTunable(description = "Turn on if a positive tx means the tag is right of the crosshair.")
        public static boolean TX_POSITIVE_IS_RIGHT = true;
        @KineticTunable(description = "Turn on if a positive ty means the tag is above the crosshair.")
        public static boolean TY_POSITIVE_IS_UP = true;
        /** VERIFY: true if the camera is mounted UPSIDE DOWN (tx, ty and 3D all flip). Do NOT flip the two above for this. */
        @KineticTunable(description = "Turn on when the camera is mounted upside down, which flips tx, ty and the 3D results together.")
        public static boolean CAMERA_RESULTS_ROLLED_180 = true;
        /** CAD (2026-12-07): lens forward of the center of rotation (4.426 in from the back of the frame), left of the center line, height (in). */
        @KineticTunable(units = "in",
                description = "Lens position forward of the center of rotation; negative is behind, and it shifts every camera-measured robot pose.")
        public static double CAMERA_FORWARD_IN = -3.605;
        @KineticTunable(units = "in",
                description = "Lens position left of the robot center line; negative is right, and it shifts camera-measured poses sideways.")
        public static double CAMERA_LEFT_IN = 0.0;
        @KineticTunable(units = "in", min = 0.01,
                description = "Lens height above the floor, used to turn tag angles into distances; a wrong value skews every camera range.")
        public static double CAMERA_HEIGHT_IN = 14.15;
        /** MEASURED (2026-12-02): the camera looks out the back (deg; 0 = front, counter-clockwise +). */
        public static final double CAMERA_YAW_DEG = 180.0;
        /**
         * MEASURED (2026-12-09, new mount): camera tilt UP from level (deg). Fit from Limelight Diagnostic at both start spots
         * (8 tags); the CAD says 40, but 40 left dy 3.5 in. Old mount: 35.
         */
        @KineticTunable(units = "deg", min = -20, max = 80,
                description = "Camera tilt up from level, fit with Limelight Diagnostic at both start spots; it changes every tag-based distance.")
        public static double CAMERA_PITCH_UP_DEG = 42.4;
        /**
         * MEASURED (2026-12-09): the Limelight's 3D distances are multiplied by this (1.0 = as the Limelight reports).
         * The camera reads about 4% long on both mounts, so this belongs to the camera, not the mount.
         * Check: Limelight Diagnostic on the start spot shows dy near 0 and the tag "up" near 49.8 in (each 0.01 moves dy about 0.4 in).
         */
        @KineticTunable(min = 0.8, max = 1.2,
                description = "Multiplier on the Limelight's 3D distances; the camera reads about 4 percent long, and lowering it shortens every range.")
        public static double CAMERA_DISTANCE_SCALE = 0.96;
    }

    /** CAMERA-FIRST AIM, MOVE AND TURN (the Limelight steers; the Pinpoint fills the gaps). */
    @KineticTunable(label = "Camera aim",
            description = "Camera-first final alignment: powers, dead bands, slew limits and how long odometry may fill gaps.")
    public static final class CameraServo {
        private CameraServo() {
        }

        /** TUNE: the camera aims, moves and turns the robot in the final alignment (false = odometry pose hold). */
        @KineticTunable(description = "When on, the camera aims, moves and turns the robot in the final alignment; off holds the odometry pose instead.")
        public static boolean ENABLED = true;
        /** TUNE: default config aims by camera only (needs ENABLED). BioBuzzRobot and the autos set their own mode. */
        @KineticTunable(description = "Default setting to aim by camera alone when ENABLED is on; BioBuzzRobot and the autos choose their own mode.")
        public static boolean CAMERA_ONLY = true;
        /** TUNE: how long the Pinpoint may carry the aim point after the last camera frame (s). */
        @KineticTunable(units = "s", min = 0.01,
                description = "How long the Pinpoint may carry the aim point after the last camera frame; raising it trusts odometry longer.")
        public static double GAP_MAX_SEC = 3.0;
        /** TUNE (AUTO only): most the camera may turn (deg) and move (in) the robot away from the planned pose. */
        @KineticTunable(units = "deg",
                description = "In AUTO, the most the camera may turn the robot away from the planned heading; raising it allows bigger aim corrections.")
        public static double LEASH_TURN_DEG = 15.0;
        @KineticTunable(units = "in",
                description = "In AUTO, the most the camera may move the robot away from the planned pose; raising it allows bigger range corrections.")
        public static double LEASH_MOVE_IN = 6.0;
        /** TUNE: drive power per inch of range error (0.04: 10 in off = 0.4). */
        @KineticTunable(units = "1/in",
                description = "Drive power per inch of range error during camera alignment; raising it closes the range faster but can overshoot.")
        public static double MOVE_KP = 0.04;
        /** TUNE: smallest drive power outside the dead band, and largest drive power (0-1). Max 0.45 -> 0.65 (2026-12-16): faster auto-score. */
        @KineticTunable(min = 0, max = 1,
                description = "Smallest drive power outside the dead band during camera alignment, enough to actually move the robot.")
        public static double MOVE_MIN_POWER = 0.12;
        @KineticTunable(min = 0, max = 1, description = "Largest drive power during camera alignment; raising it reaches the shot range faster.")
        public static double MOVE_MAX_POWER = 0.65;
        /** TUNE: turn power per degree of aim error (0.02: 10 deg off = 0.2). */
        @KineticTunable(units = "1/deg",
                description = "Turn power per degree of aim error during camera alignment; raising it turns onto the target faster but can swing past.")
        public static double TURN_KP = 0.02;
        /** TUNE: smallest turn power outside the dead band, and largest turn power (0-1). Max 0.40 -> 0.55 (2026-12-16): faster auto-score. */
        @KineticTunable(min = 0, max = 1,
                description = "Smallest turn power outside the dead band during camera alignment, enough to actually turn the robot.")
        public static double TURN_MIN_POWER = 0.10;
        @KineticTunable(min = 0, max = 1, description = "Largest turn power during camera alignment; raising it turns onto the target faster.")
        public static double TURN_MAX_POWER = 0.55;
        /** TUNE: aim error (deg) and range error (in) that count as in place; aim below AutoShoot.SHOT_HEADING_TOL_DEG. */
        @KineticTunable(units = "deg",
                description = "Aim error that counts as on target during camera alignment; keep it below AutoShoot.SHOT_HEADING_TOL_DEG.")
        public static double AIM_DEADBAND_DEG = 1.0;
        @KineticTunable(units = "in",
                description = "Range error that counts as in place during camera alignment; raising it stops sooner but less exactly.")
        public static double RANGE_DEADBAND_IN = 1.0;
        /** TUNE: once stopped, move again only past dead band x this (stops twitching at the edge). */
        @KineticTunable(description = "Once stopped, the robot moves again only past the dead band times this; raising it stops twitching at the edge.")
        public static double DEADBAND_EXIT_RATIO = 1.6;
        /** TUNE: most the drive and the turn power may change per second (power/s). 2.0/3.0 -> 3.0/4.5 (2026-12-16). */
        @KineticTunable(units = "1/s",
                description = "Most the camera drive power may change per second; raising it responds faster but jerks the robot more.")
        public static double MOVE_SLEW_PER_SEC = 3.0;
        @KineticTunable(units = "1/s",
                description = "Most the camera turn power may change per second; raising it turns more sharply but can jerk the robot.")
        public static double TURN_SLEW_PER_SEC = 4.5;
        /** TUNE: seconds the robot keeps turning after the turn power is cut (motor and robot lag). It swings past the aim: raise it. */
        @KineticTunable(units = "s", min = 0, max = 0.5,
                description = "Time the robot keeps turning after the turn power is cut; raise it if the robot swings past the aim.")
        public static double TURN_COAST_SEC = 0.10;
        /** TUNE: the camera steers only while its newest frame is this new (s); then the Pinpoint holds. */
        @KineticTunable(units = "s", min = 0.01,
                description = "The camera steers only while its newest frame is this new, then the Pinpoint holds; raising it accepts staler frames.")
        public static double MAX_FRAME_AGE_SEC = 0.25;
    }

    /** DRIVING FEEL (both TeleOps, unless it says BioBuzzRobot only). Buttons are in Controls. */
    @KineticTunable(label = "Driving feel", description = "Stick scaling, dead bands, field-centric start and IMU loss handling for both TeleOps.")
    public static final class Driving {
        private Driving() {
        }

        /** TUNE: true = both TeleOps start field-centric (stick up = away from the driver); false = robot-centric (Menu switches). */
        @KineticTunable(description = "When on, both TeleOps start field-centric with stick up away from the driver; off starts robot-centric.")
        public static boolean FIELD_CENTRIC_START = false;
        /**
         * FIXED (field): field direction of stick UP (deg, RED frame). The drive teams stand at the red and blue walls, so 0 = away
         * from the red wall (toward blue); BLUE adds 180 (away from the blue wall). 90 would be away from the AUDIENCE: wrong, the
         * camera then turns field-centric drive 90 deg the first time it sees the HIVE tags.
         */
        public static final double FIELD_CENTRIC_FORWARD_DEG = 0.0;
        /** TUNE: how long Controls.HEADING_RESET_BUTTON must be held (s), so a brush cannot fire it. */
        @KineticTunable(units = "s", min = 0.01, max = 5,
                description = "How long the heading reset button must be held before it fires; raising it guards better against a brush.")
        public static double HEADING_RESET_HOLD_SEC = 0.5;
        /** TUNE: Manual TeleOp: this many failed IMU reads in a row = IMU LOST, drive switches to robot-centric (1-200 reads; 50 = about 1 s at 20 ms a loop). */
        @KineticTunable(units = "reads", min = 1, max = 200,
                description = "Manual TeleOp: failed IMU reads in a row before IMU LOST switches to robot-centric drive; raising it waits longer.")
        public static int IMU_LOST_AFTER_FAILED_READS = 50;
        /** TUNE: Manual TeleOp: this many good IMU reads in a row end IMU LOST (1-200 reads; 25 = about 0.5 s). */
        @KineticTunable(units = "reads", min = 1, max = 200,
                description = "Manual TeleOp: good IMU reads in a row before IMU LOST ends; raising it needs a longer healthy stretch.")
        public static int IMU_BACK_AFTER_GOOD_READS = 25;
        /** TUNE: Manual TeleOp: heading change while IMU LOST (deg) above this = a jump: field-centric stays off until the heading is zeroed. */
        @KineticTunable(units = "deg", min = 0.01, max = 180,
                description = "Manual TeleOp: a heading change during IMU LOST above this keeps field-centric off until the heading is zeroed.")
        public static double IMU_BACK_MAX_JUMP_DEG = 20.0;
        /** TUNE: a trigger counts as pressed above this (0-1). */
        @KineticTunable(min = 0.01, max = 0.99, description = "A trigger counts as pressed above this pull; raising it needs a firmer pull.")
        public static double TRIGGER_THRESHOLD = 0.3;
        /** TUNE: slow mode multiplies every stick by this (0.1-1). */
        @KineticTunable(min = 0.1, max = 1, description = "Slow mode multiplies every stick by this; raising it makes slow mode faster.")
        public static double SLOW_MODE_SCALE = 0.40;
        /** TUNE: BioBuzzRobot only: stick values below this count as zero (0 to 0.99). */
        @KineticTunable(min = 0, max = 0.99,
                description = "BioBuzzRobot only: stick values below this count as zero; raise it if the robot creeps with the sticks released.")
        public static double BIOBUZZROBOT_STICK_DEADBAND = 0.05;
        /** VERIFY: BioBuzzRobot only: true = this stick moves the robot the wrong way (forward, strafe or turn). */
        @KineticTunable(description = "BioBuzzRobot only: turn on if pushing the drive stick forward moves the robot backward.")
        public static boolean BIOBUZZROBOT_FORWARD_REVERSED = false;
        @KineticTunable(description = "BioBuzzRobot only: turn on if the strafe stick moves the robot the wrong way sideways.")
        public static boolean BIOBUZZROBOT_STRAFE_REVERSED = false;
        @KineticTunable(description = "BioBuzzRobot only: turn on if the turn stick turns the robot the wrong way.")
        public static boolean BIOBUZZROBOT_TURN_REVERSED = false;
        /** TUNE: BioBuzzRobot only: stick multipliers for drive and turn (0-1). */
        @KineticTunable(min = 0, max = 1, description = "BioBuzzRobot only: multiplier on the drive stick; lowering it makes driving gentler.")
        public static double BIOBUZZROBOT_DRIVE_SCALE = 1.0;
        @KineticTunable(min = 0, max = 1, description = "BioBuzzRobot only: multiplier on the turn stick; lowering it makes turning gentler.")
        public static double BIOBUZZROBOT_TURN_SCALE = 1.0;
        /**
         * TUNE: BioBuzzRobot only: driving and turning at once. Full drive + full turn asks for 2x the power a wheel has; the DRIVE keeps
         * its power and the turn gets what is left, but at least this share of the turn stick (0.3: full drive + full turn = drive 0.7,
         * turn 0.3; the old even split was 0.5 each). 1 = the old even split. Team ask 2026-12-16: get there fast, then turn.
         */
        @KineticTunable(min = 0, max = 1,
                description = "BioBuzzRobot only: least share of the turn stick kept at full drive; raising it turns more while driving fast.")
        public static double BIOBUZZROBOT_TURN_WHILE_DRIVING = 0.3;
    }

    /** INTAKE POWER (both TeleOps). Buttons are in Controls. */
    @KineticTunable(label = "Intake power", description = "Intake roller power settings for both TeleOps.")
    public static final class IntakePower {
        private IntakePower() {
        }

        /** TUNE: roller power while REVERSE_INTAKE is held (0-1). */
        @KineticTunable(min = 0.01, max = 1, description = "Intake roller power while REVERSE_INTAKE is held; raising it spits POLLEN out harder.")
        public static double ROLLER_REVERSE_POWER = 0.5;
    }

    /** AUTO TIMINGS (route time estimate) AND THE FLOWER SEATING. Route checker limits: AutoPlanning. */
    @KineticTunable(label = "Auto timings",
            description = "Route time estimates, odometry resets from tags, gentle starts and stops, GARDEN and FLOWER seating.")
    public static final class Auto {
        private Auto() {
        }

        /**
         * ADD: cruise speed on a path (in/s). 58 = 0.96 x Pedro's measured 60.6 forward top speed (strafe top is 50.6); was 56
         * (0.92 x 60.6, field 2026-12-16), before that 48. User 2026-12-18, watch for POLLEN jumping at stops.
         */
        @KineticTunable(units = "in/s",
                description = "Cruise speed on an AUTO path, used by the drive and the route time estimate; raising it drives routes faster.")
        public static double CRUISE_SPEED_IN_PER_SEC = 58.0;
        /** ADD: acceleration and braking on a path (in/s^2). 130 (was 110, raised with the cruise 2026-12-16). */
        @KineticTunable(units = "in/s^2",
                description = "Acceleration and braking on an AUTO path, for the drive and the time estimate; raising it gets up to speed sooner.")
        public static double ACCEL_IN_PER_SEC2 = 130.0;
        /** ADD: turn rate (deg/s); a turn overlaps the drive. Start 150 (100-200); later time a 90 deg turn. */
        @KineticTunable(units = "deg/s",
                description = "Turn rate the route time estimate uses; a turn overlaps the drive, and raising it shortens planned turns.")
        public static double TURN_RATE_DEG_PER_SEC = 150.0;
        /** MEASURED: extra time (s) a leg that turns 60 deg or more while driving takes (less for a smaller turn). Field 0.5, simulation 0.5-0.7 (2026-12-16). */
        @KineticTunable(units = "s",
                description = "Extra plan time for a leg that turns 60 deg or more while driving; less is added for a smaller turn.")
        public static double TURN_WHILE_DRIVING_PLAN_SEC = 0.5;
        /**
         * TUNE: AUTO and BioBuzzRobot (auto-score) reset the odometry x, y from the HIVE AprilTags once per shooting stop, while it stands still to shoot (heading
         * stays the Pinpoint's). A camera position farther than this (in) from the odometry is not used. 0 = never reset.
         */
        @KineticTunable(units = "in", min = 0, max = 24,
                description = "A HIVE tag position farther than this from odometry is not used to reset x and y at a shooting stop; 0 never resets.")
        public static double ODOMETRY_FIX_MAX_IN = 4.0;
        /** TUNE: camera images in a row (2+ tags of one cell each) that must agree within ODOMETRY_FIX_AGREE_IN before the reset. */
        @KineticTunable(units = "frames", min = 1, max = 10,
                description = "Camera frames in a row with 2 or more tags that must agree before the odometry reset; raising it is safer but slower.")
        public static int ODOMETRY_FIX_FRAMES = 3;
        @KineticTunable(units = "in", min = 0.1, max = 4,
                description = "Those camera frames must agree within this distance before the odometry reset; raising it accepts noisier fixes.")
        public static double ODOMETRY_FIX_AGREE_IN = 1.0;
        /** TUNE: the tags' own heading must agree with the Pinpoint's within this (deg), else no reset (a wrong heading moves the position). */
        @KineticTunable(units = "deg", min = 0.5, max = 10,
                description = "The tags' heading must agree with the Pinpoint within this, or no reset happens; raising it accepts worse headings.")
        public static double ODOMETRY_FIX_HEADING_DEG = 3.0;
        /** TUNE: the robot counts as standing still for the reset below this speed (in/s) and turn rate (deg/s). */
        @KineticTunable(units = "in/s", min = 0.1, max = 10,
                description = "The robot counts as still for the odometry reset below this speed; raising it allows resets while creeping.")
        public static double ODOMETRY_FIX_STILL_IN_S = 2.0;
        @KineticTunable(units = "deg/s", min = 1, max = 60,
                description = "The robot counts as still for the odometry reset below this turn rate; raising it allows resets while turning slowly.")
        public static double ODOMETRY_FIX_STILL_DEG_S = 10.0;
        /** MEASURED: plan time (s) after every stop. 0.2 (was 0.4): field legs ended 0.1-0.5 s sooner than planned with 0.4 (2026-12-16 logs). */
        @KineticTunable(units = "s", description = "Plan time added after every stop; raising it makes the route time estimate more cautious.")
        public static double SETTLE_SEC = 0.2;
        /**
         * TUNE: gentle stop (in/s^2): most braking at the end of a move that BACKS while the robot holds POLLEN, or M^2's creep to its
         * hold. More throws the POLLEN into the flywheel. 30 (15-37; user 2026-12-18, was 35, before that 25 with at most 30). At most
         * 37: the robot cannot brake harder than about 38.75 in/s^2 by itself (Pedro's naturalForwardDeceleration, Foresight tuner
         * 2026-12-16; the old 30 cap came from about 31), so more would only make it late. The gate arm now keeps POLLEN out of the
         * flywheel while driving (the 25 dates from the 2026-12-05 POLLEN-thrown incident, before the gate). Watch for POLLEN jumping
         * at stops. Less than 15 makes routes too long.
         */
        @KineticTunable(units = "in/s^2", min = 15.0, max = 37.0,
                description = "Most braking at the end of a backing move while holding POLLEN; raising it stops sooner but can throw POLLEN into the flywheel.")
        public static double GENTLE_STOP_IN_PER_SEC2 = 30.0;
        /**
         * TUNE: gentle start (in/s^2): most speeding up when a move starts FRONT first while the robot holds POLLEN. More rolls the
         * POLLEN back toward the flywheel. Start 75 (40-110). Used if lower than ACCEL_IN_PER_SEC2. Less than 40 makes routes too long.
         */
        @KineticTunable(units = "in/s^2", min = 40.0,
                description = "Most acceleration when a front-first move starts while holding POLLEN; raising it rolls POLLEN back toward the flywheel.")
        public static double GENTLE_START_IN_PER_SEC2 = 75.0;
        /** ADD: time to scoop POLLEN off the floor (s); a step may override it. Start 2.0 (1.5-3.0). */
        @KineticTunable(units = "s",
                description = "Default time to scoop POLLEN off the floor unless a step overrides it; raising it collects more but lengthens routes.")
        public static double INTAKE_DWELL_FLOOR_SEC = 2.0;
        /**
         * ADD: the GARDEN INTAKE step's dwell (s). The GARDEN always wiggles (it never stands), so this changes nothing on the robot now:
         * with room for fewer than GARDEN_REACHABLE_POLLEN the G407 clock uses half the planned drive in time x taken / reachable,
         * counted from when the wedge tips reach the POLLEN. Start 3.0 (2.0-5.0).
         */
        @KineticTunable(units = "s",
                description = "Dwell time of the GARDEN intake step; the GARDEN always wiggles, so this changes nothing on the robot today.")
        public static double INTAKE_DWELL_GARDEN_SEC = 3.0;
        // GARDEN and floor pick-up: line up IN FRONT of the POLLEN, drive straight in slowly with the intake on, back straight out.
        // Never sideways into the row: that knocks the POLLEN away.
        /** TUNE: the line-up pose is this far behind the pick-up pose, along the heading (in). 7 = front edge 4.4 in from the 2.8 in POLLEN at the GARDEN (7.0 + 0.2 gap - 2.8). */
        public static final double INTAKE_LINEUP_STANDOFF_IN = 7.0;
        /** TUNE: share of cruise speed for the straight drive in (intake on) and the straight back-out (0-1). */
        public static final double INTAKE_APPROACH_SPEED_FRACTION = 0.3;
        /**
         * GARDEN SWEEP (side-entry GARDEN, routes 10 and 11, 2026-12-18): the line-up is this far (in) behind the pick-up pose, along the
         * row. 14 = wedge tips 2.7 in clear of the row's far end while the robot seats on the end wall (13 leaves 1.7 in against odometry
         * error). Unproven on the field: the 4 POLLEN must be funneled in by one wedge face.
         */
        public static final double GARDEN_SIDE_LINEUP_STANDOFF_IN = 14.0;
        /**
         * TUNE (2026-12-18): the GARDEN SWEEP's plan time (s) on top of its legs and stops. Its 14 in drive in and back-out at 0.3 of
         * cruise run slower than the TimingModel's speed profile says (the simulation's realistic drive: 7.2 s for the pick-up, 6.2 s
         * planned; the 7 in straight-on legs match it), so the plan, the partner's tip-by and the park guard count this much more.
         * Re-measure on the field with the sweep (from the log: the pick-up step's start to its end) and set it to the real lag.
         */
        public static final double GARDEN_SIDE_PLAN_EXTRA_SEC = 1.0;
        /**
         * TUNE: GARDEN SWEEP: share of cruise speed (0-1) for the sweep along the row (intake on) and the back-out. 0.3 = the straight-on
         * pick-up's speed (about 6 POLLEN a second pass the wedge); 0.2 for a first field test.
         */
        @KineticTunable(min = 0.1, max = 1.0,
                description = "GARDEN SWEEP (routes 10, 11): share of cruise speed for the sweep along the GARDEN row and the back-out.")
        public static double GARDEN_SIDE_SPEED_FRACTION = 0.3;
        /** TUNE: gap (in) from the wedge tips (front edge) to the audience wall at the GARDEN pick-up. 0.2 = almost on the wall, so the POLLEN reach the intake; 0 lets the robot's small overshoot touch the wall (2026-12-04). */
        public static final double GARDEN_FRONT_GAP_IN = 0.2;
        /**
         * TUNE: every GARDEN pick-up, intake on: drive in until the wall, wait GARDEN_WALL_PAUSE_SEC, back up GARDEN_WIGGLE_BACK_IN,
         * drive in again until the wall, wait again; this many times. Then back out. Knocks POLLEN off the wall. 0 = in, wait, out.
         * 1 wiggle of 6 in is about 1.9 s plus the waits. It always wiggles (2026-12-09). At most 1, so a GARDEN route fits the 30 s AUTO (none is in the menu since 2026-12-16).
         */
        @KineticTunable(min = 0, max = 1,
                description = "How many wall-back-wall wiggles each GARDEN pick-up does to knock POLLEN off the wall; at most 1 to fit the 30 s AUTO.")
        public static int GARDEN_WIGGLE_COUNT = 1;
        /**
         * VERIFY (CAD plan 2026-12-16): GARDEN POLLEN the robot takes in AUTO. All 4: the wedges funnel the corner one in too
         * (was 3 with the corner wheels, measured 2026-12-09). Check on the field.
         */
        public static final int GARDEN_REACHABLE_POLLEN = 4;
        /** TUNE: the GARDEN pick-up stops this long (s) at the wall, intake on, each time before it backs up (robot test 2026-12-09). */
        @KineticTunable(units = "s", min = 0, max = 3,
                description = "Time the GARDEN pick-up waits at the wall with the intake on before each back-up; raising it collects more.")
        public static double GARDEN_WALL_PAUSE_SEC = 1.0;
        /** TUNE: how far (in) one GARDEN wiggle backs up before it drives in again. 0 = no wiggle. At most 7 (the line-up standoff). */
        @KineticTunable(units = "in", min = 0, max = 7,
                description = "How far one GARDEN wiggle backs up before driving in again; 0 means no wiggle, at most the 7 in line-up standoff.")
        public static double GARDEN_WIGGLE_BACK_IN = 6.0;
        /**
         * TUNE: a GARDEN drive in counts as "at the wall" once the robot is this long (s) slower than GARDEN_WALL_STALL_SPEED_IN_S
         * near the wall: it is pushing on the wall or the POLLEN, so it backs up at once. 0.05-0.5.
         */
        @KineticTunable(units = "s", min = 0.05, max = 0.5,
                description = "A GARDEN drive in counts as at the wall after this long below the stall speed; raising it pushes longer before backing.")
        public static double GARDEN_WALL_STALL_SEC = 0.2;
        /** TUNE: slower than this (in/s) near the wall counts as stopped for GARDEN_WALL_STALL_SEC. */
        public static final double GARDEN_WALL_STALL_SPEED_IN_S = 2.0;
        /**
         * TUNE (field 2026-12-18: the robot stopped 1-2 in off the side wall and the wall-side wedge hit the corner POLLEN): every GARDEN
         * pick-up first slides sideways onto the side wall from the line-up (the wedge tips are 4.4 in short of the POLLEN there), at
         * GARDEN_SEAT_STRAFE_POWER, heading held, until it is stopped against the wall (GARDEN_WALL_STALL_SEC below
         * GARDEN_WALL_STALL_SPEED_IN_S), or this long (s) at most. The plan counts GARDEN_SEAT_PLAN_SEC. 0 = no seat. 0 to 2.
         */
        @KineticTunable(units = "s", min = 0, max = 2,
                description = "Longest the GARDEN seat may slide sideways onto the side wall before moving on; 0 turns the seat off.")
        public static double GARDEN_SEAT_TIMEOUT_SEC = 1.0;
        /**
         * TUNE (user 2026-12-18: "plan 0.5 s, allow up to 1.0 s"): the time (s) the plan gives the GARDEN seat; the robot may still take
         * up to GARDEN_SEAT_TIMEOUT_SEC (then it is up to 0.5 s late there). Keep it at most GARDEN_SEAT_TIMEOUT_SEC. 0 to 2.
         */
        @KineticTunable(units = "s", min = 0, max = 2,
                description = "Time the route plan gives the GARDEN seat; keep it at most GARDEN_SEAT_TIMEOUT_SEC.")
        public static double GARDEN_SEAT_PLAN_SEC = 0.5;
        /**
         * TUNE: for this long (s) from the start of the GARDEN seat a stop does not count as "against the wall": the robot starts the
         * slide from rest, so it is slow at first (else a slow start would end the seat off the wall and reset the odometry x there). 0 to 1.
         */
        @KineticTunable(units = "s", min = 0, max = 1,
                description = "From the start of the GARDEN seat, a stop this early does not count as against the wall, since the slide starts from rest.")
        public static double GARDEN_SEAT_SPINUP_SEC = 0.3;
        /** TUNE: sideways robot power (0-1) of the GARDEN seat. Slow, so the bumper does not bounce off the wall. 0.1 to 0.5. */
        @KineticTunable(min = 0.1, max = 0.5,
                description = "Sideways power of the GARDEN seat slide; raising it seats faster but can bounce the bumper off the wall.")
        public static double GARDEN_SEAT_STRAFE_POWER = 0.25;
        /**
         * TUNE: stopped against the side wall, the odometry x is reset to the bumper on the wall (y and heading kept), but only if that
         * moves it this far (in) or less, like ODOMETRY_FIX_MAX_IN; farther, the odometry is kept. 0 = never reset. 0 to 8.
         */
        @KineticTunable(units = "in", min = 0, max = 8,
                description = "Seated on the side wall, odometry x resets to the wall only if that moves it this far or less; 0 never resets.")
        public static double GARDEN_SEAT_MAX_CORRECTION_IN = 4.0;
        /**
         * TUNE: after the seat, the drive in, the wiggle and the wait at the wall aim this far (in) into the side wall, so the bumper
         * keeps pushing lightly on it and stays on it (the back-out does not). 0 to 1.
         */
        @KineticTunable(units = "in", min = 0, max = 1,
                description = "After the seat, GARDEN moves aim this far into the side wall so the bumper keeps light contact; raising it presses harder.")
        public static double GARDEN_SIDE_PRESS_IN = 0.25;
        /** MEASURED: time to aim and spin up before a volley (s). 1.1 (was 2.0): the field reached feeding in 0.82-0.86 s (2026-12-16 logs). */
        @KineticTunable(units = "s",
                description = "Plan time to aim and spin up before a volley from a stop; raising it makes the route time estimate longer.")
        public static double AIM_SPINUP_SEC = 1.1;
        /**
         * MEASURED: time to aim and settle when the flywheel already spun up while the robot drove or waited (s). 0.8 (was 1.0):
         * field rear volleys of 4 took about 3.4 s in all (2026-12-16 logs). The plan never uses more than AIM_SPINUP_SEC.
         */
        @KineticTunable(units = "s", min = 0,
                description = "Plan time to aim and settle when the flywheel already spun up on the way; the plan never uses more than AIM_SPINUP_SEC.")
        public static double AIM_AFTER_PRESPIN_SEC = 0.8;
        /** MEASURED: feeder time for ONE POLLEN at full power (s). 0.21: route 1 on the field 2026-12-16 fed one every 0.69 s at power 0.3 (was 0.30, vendor). */
        @KineticTunable(units = "s",
                description = "Feeder time for one POLLEN at full power; the planned time per shot is this divided by the feeder power.")
        public static double FEED_SEC_PER_POLLEN_AT_FULL_POWER = 0.21;
        /** TUNE: least time between two POLLEN of a volley (s): the flywheel must recover. */
        @KineticTunable(units = "s",
                description = "Least time between two POLLEN of a volley so the flywheel recovers; it floors the computed time per shot.")
        public static double TIME_PER_SHOT_MIN_SEC = 0.35;
        /** ADD: time per POLLEN of a volley (s), from timePerShotAt(feeder power): 0.7 at 0.3 (measured 0.69, 2026-12-16). Later: time 10 volleys of 4. */
        @KineticTunable(units = "s", min = 0.01,
                description = "Plan time per POLLEN of a volley, computed from the feeder power; raising it makes volleys take longer in the plan.")
        public static double TIME_PER_SHOT_SEC = timePerShotAt(Shooter.FEEDER_FORWARD_POWER);

        /** Time between two POLLEN (s) at feeder power 0-1: full-power time / power, at least TIME_PER_SHOT_MIN_SEC. */
        public static double timePerShotAt(double feederPower) {
            return feederPower > 0.0 ? Math.max(FEED_SEC_PER_POLLEN_AT_FULL_POWER / feederPower, TIME_PER_SHOT_MIN_SEC)
                    : Double.POSITIVE_INFINITY;
        }

        /** MEASURED (2026-12-15): chance one POLLEN scores (0-1), only for the expected-points estimate. AUTO shot accuracy is 100% (was 0.6). */
        @KineticTunable(min = 0.01, max = 1,
                description = "Chance one POLLEN scores, used only for the expected-points estimate; lowering it lowers the points shown.")
        public static double PLAN_SHOT_SUCCESS = 1.0;
        /** TUNE: time from the tipping POLLEN leaving the shooter until the tip is done (s). Start 5.5 (3.4-6.5). */
        @KineticTunable(units = "s", min = 0,
                description = "Plan time from the tipping POLLEN leaving the shooter until the tip is done; raising it delays planned tip completion.")
        public static double TIP_SETTLE_PLAN_SEC = 5.5;
        /** VERIFY: POLLEN flight time from the shooter into the cell (s). */
        @KineticTunable(units = "s", min = 0.01,
                description = "POLLEN flight time from the shooter into the cell; the tip timing counts the landing this long after launch.")
        public static double BALL_FLIGHT_SEC = 0.5;
        /** ADD: tipping POLLEN landing to the feeder stopped (s): the camera must see the cell swing first. */
        @KineticTunable(units = "s", min = 0,
                description = "Time from the tipping POLLEN landing until the feeder stops, since the camera must see the cell swing first.")
        public static double TIP_STOP_LATENCY_SEC = 0.85;
        /** VERIFY: when the partner's first tip is done (s from AUTO start). A guess: agree it with the partner. */
        @KineticTunable(units = "s",
                description = "Assumed time after AUTO start when the partner's first tip is done, unless a route sets its own; agree it with the partner.")
        public static double PARTNER_FIRST_TIP_DONE_SEC = 12.0;

        // AUTO FLOWER collect: the shovel numbers are in Shovel (the same as the TeleOp collect); these seat the robot on its spot.
        /** TUNE: seating on the FLOWER collect spot: power per inch still to go (0-0.5); it also brakes on its speed (2026-12-09). */
        @KineticTunable(units = "1/in", min = 0, max = 0.5,
                description = "Seating power per inch still to go to the FLOWER collect spot; raising it seats faster but can overshoot.")
        public static double FLOWER_SEAT_KP_PER_IN = 0.12;
        /** TUNE: seating: least push (0-0.5) when stopped short; it grows to 0.25 if the robot stays stuck. */
        @KineticTunable(min = 0, max = 0.5,
                description = "Least seating push when stopped short of the collect spot; it grows to 0.25 if the robot stays stuck.")
        public static double FLOWER_SEAT_MIN_POWER = 0.1;
        /** TUNE: seated = within this distance (in) of the collect spot, stopped and within FLOWER_SEAT_HEADING_TOLERANCE_DEG. */
        @KineticTunable(units = "in", min = 0.01,
                description = "Seated means within this distance of the FLOWER collect spot and stopped; raising it seats sooner but less exactly.")
        public static double FLOWER_SEAT_POSITION_TOLERANCE_IN = 0.4;
        /** TUNE: seated = turned to the collect heading within this (deg); farther off it turns back with at least 0.1 power. */
        @KineticTunable(units = "deg", min = 0.01,
                description = "Seated means turned to the collect heading within this; raising it accepts a more crooked seat.")
        public static double FLOWER_SEAT_HEADING_TOLERANCE_DEG = 2.0;
        /**
         * TUNE: share of cruise speed (0-1) for M^2's (route 9) last slide along the side wall into the LOADING ZONE. 0.4 (2026-12-07,
         * was full speed: it slid in too fast). At least 0.3: slower would push the route past its time budget (0.3 with the slowest gentle stop already gives a TIME WARN).
         */
        @KineticTunable(min = 0.3, max = 1,
                description = "Share of cruise speed for route 9's last slide along the side wall into the LOADING ZONE; at least 0.3 to keep its time.")
        public static double M2_SLIDE_SPEED_FRACTION = 0.4;
        /**
         * TUNE: share of cruise speed (0-1) for M^2's (route 9) creep from its shooting spot down to the hold above the HIVE; it
         * stops gently. 0.35 (2026-12-07, was full speed with a hard stop: it jerked). Only faster is allowed: slower is not 3 in
         * clear of Team M's spot by 13.5 s after the latest tip.
         */
        @KineticTunable(min = 0.35, max = 1,
                description = "Share of cruise speed for route 9's creep from its shooting spot to the hold above the HIVE; only faster is allowed.")
        public static double M2_CREEP_SPEED_FRACTION = 0.35;
    }
}
