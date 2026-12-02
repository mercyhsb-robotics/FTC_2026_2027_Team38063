package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.autoshoot.core.Button;
import org.firstinspires.ftc.teamcode.autoshoot.core.HubFacing;
import org.firstinspires.ftc.teamcode.autoshoot.core.Side;

/**
 * ONE CONSTANTS FILE: retune here, not in the logic classes (except pedro/Constants.java). RED frame; BLUE = RED turned 180 degrees.
 * Markers: FIXED (manual/CAD), ADD (measure), VERIFY (check), TUNE (adjust). Units: _IN in, _DEG deg, _SEC s, _TPS ticks/s, _FRAC 0-1.
 * LIVE TUNING: FIXED values and the Hardware names stay {@code static final}. Every other value is plain {@code public static}
 * so the Kinetic laptop dashboard can change it while the robot runs (javac copies {@code static final} numbers into the code,
 * so those could not change without a redeploy). Logic code must still only READ these values. A value read once at INIT
 * takes effect at the next INIT. The dashboard writes tuned values back into this file for you.
 */
public final class BioBuzzConstants {
    private BioBuzzConstants() {
    }

    /** "Group.NAME" of each constant still marked ADD; the TeleOp lists them at INIT. Remove a name when its marker changes. */
    public static final String[] PLACEHOLDERS = {
            "Robot.INTAKE_REACH_IN",
            "Robot.INTAKE_WHEEL_OFFSET_IN",
            "Shooter.SHOT_TABLE",
            "Auto.CRUISE_SPEED_IN_PER_SEC",
            "Auto.ACCEL_IN_PER_SEC2",
            "Auto.TURN_RATE_DEG_PER_SEC",
            "Auto.SETTLE_SEC",
            "Auto.INTAKE_DWELL_FLOOR_SEC",
            "Auto.FLOWER_WHEEL_START_OFFSET_IN",
            "Auto.FLOWER_WHEEL_PRESS_OFFSET_IN",
            "Auto.FLOWER_WHEEL_BALL_INBOARD",
            "Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC",
            "Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC",
            "Auto.FLOWER_WIGGLE_CYCLES_PER_POLLEN",
            "Auto.FLOWER_WIGGLE_TURN_SEC",
            "Auto.FLOWER_APPROACH_LENGTH_IN",
            "Auto.FLOWER_APPROACH_SPEED_FRACTION",
            "Auto.FLOWER_RETREAT_LENGTH_IN",
            "Auto.FLOWER_CHASSIS_CLEARANCE_IN",
            "Auto.INTAKE_DWELL_GARDEN_SEC",
            "Auto.AIM_SPINUP_SEC",
            "Auto.TIME_PER_SHOT_SEC",
            "Auto.TIP_STOP_LATENCY_SEC"};

    // =========================================================================================
    // HARDWARE NAMES (must match the robot configuration on the Driver Station exactly)
    // =========================================================================================
    public static final class Hardware {
        private Hardware() {
        }

        // Mecanum drive motors (pedro/Constants.java uses the same names).
        public static final String FRONT_LEFT_MOTOR = "frontLeft";
        public static final String BACK_LEFT_MOTOR = "backLeft";
        public static final String FRONT_RIGHT_MOTOR = "frontRight";
        public static final String BACK_RIGHT_MOTOR = "backRight";

        /** goBILDA Pinpoint odometry computer (an I2C device). */
        public static final String PINPOINT = "pinpoint";
        /** The Control Hub's built-in IMU (used by the legacy MecanumDrive for field-centric drive). */
        public static final String IMU = "imu";
        /** VERIFY (field-centric drive): the way the Control Hub's logo faces, seen from behind. If wrong, the heading is wrong. */
        public static final HubFacing HUB_LOGO_FACING = HubFacing.LEFT;
        /**
         * VERIFY (field-centric drive): which way the Control Hub's USB ports point; at right angles to HUB_LOGO_FACING.
         * Check: turn the robot by hand (+90, -90, 180) and tip it; the Manual TeleOp "Heading / pitch / roll" line must follow. Do ALL.
         */
        public static final HubFacing HUB_USB_FACING = HubFacing.BACKWARD;

        // Launcher: one flywheel motor and one continuous-rotation feeder ("windmill") servo.
        public static final String FLYWHEEL = "flywheel";
        public static final String FEEDER = "feeder";

        // Intake: one roller motor and two continuous-rotation servos that pull POLLEN out of corners.
        public static final String INTAKE_MOTOR = "intakeMotor";
        public static final String LEFT_INTAKE_SERVO = "servoLeft";
        public static final String RIGHT_INTAKE_SERVO = "servoRight";

        /** The Limelight 3A (a USB device named in the robot configuration). */
        public static final String LIMELIGHT = Vision.DEVICE_NAME;
    }

    // =========================================================================================
    // AUTONOMOUS ROUTE FRAMEWORK (autoshoot.routes and autoshoot.render). Field geometry is written for RED.
    // =========================================================================================
    public static final class Auto {
        private Auto() {
        }

        // ---- match rules and scoring (manual TU09 sections 10.1-10.5, G304, G402, G407) -------

        /** FIXED (manual 10.1, G401): the AUTONOMOUS period lasts 30 s. */
        public static final double AUTO_DURATION_SEC = 30.0;
        /** FIXED (G407): a robot may CONTROL at most 4 SCORING ELEMENTS at once. */
        public static final int POLLEN_CAPACITY = 4;
        /** FIXED (G304.G / 10.3.4): the robot starts in contact with exactly 4 POLLEN pre-loads. */
        public static final int PRELOAD_POLLEN = 4;
        /** FIXED (manual 10.3.1): every FLOWER starts with 4 POLLEN in it. */
        public static final int FLOWER_POLLEN = 4;
        /** FIXED (manual 10.3.1): every GARDEN starts with a line of 4 POLLEN. */
        public static final int GARDEN_POLLEN = 4;
        /** FIXED (manual 9.8): POLLEN diameter (in). */
        public static final double POLLEN_DIAMETER_IN = 2.8;
        /** FIXED (manual Fig 10-2): NECTAR in the UP cell at match start (3); the cell that comes up after a tip is empty. */
        public static final int NECTAR_STAGED_IN_UP_CELL = 3;
        /**
         * VERIFY (FIRST field guides): an EMPTY cell tips with the 8th POLLEN; with the 3 staged NECTAR it tips with the 3rd.
         * So each NECTAR counts as 5/3 POLLEN; this is the numerator (two whole numbers keep the tip arithmetic exact).
         */
        public static int NECTAR_POLLEN_EQUIVALENT_NUMERATOR = 5;
        /** VERIFY: the denominator of the NECTAR fraction (see {@link #NECTAR_POLLEN_EQUIVALENT_NUMERATOR}). */
        public static int NECTAR_POLLEN_EQUIVALENT_DENOMINATOR = 3;
        /** VERIFY: the fraction as a decimal (5/3 = 1.667 POLLEN per NECTAR), for printing only. */
        public static double NECTAR_POLLEN_EQUIVALENT =
                (double) NECTAR_POLLEN_EQUIVALENT_NUMERATOR / NECTAR_POLLEN_EQUIVALENT_DENOMINATOR;
        /** VERIFY (FIRST): a cell tips when POLLEN plus {@link #NECTAR_POLLEN_EQUIVALENT} per NECTAR reach this total (8). */
        public static int TIP_POLLEN_EQUIVALENT_THRESHOLD = 8;
        /** TUNE: spare POLLEN planned beyond the minimum to tip a cell (a real HIVE may be stiffer); do not count on a spare in TELEOP. */
        public static int TIP_PLANNING_MARGIN_POLLEN = 1;
        /** VERIFY: time (s from AUTO start) when the PARTNER's first tip (FirstTip.PARTNER) is done. A guess: agree it with the partner. */
        public static double PARTNER_FIRST_TIP_DONE_SEC = 12.0;
        /** TUNE: least slack (s) of a route that waits for the partner's tip (how late it may be and still finish). WARN below it. */
        public static double PARTNER_TIP_MIN_SLACK_SEC = 3.0;
        /**
         * VERIFY (G409): a robot may not catch or deflect what falls out of a tipped cell. For this many seconds after a tip (a guess)
         * the robot must stay out of that cell's spill zone (TIP_SPILL_REACH_IN, TIP_SPILL_MARGIN_IN).
         */
        public static double TIP_SPILL_CLEAR_SEC = 3.0;
        /**
         * VERIFY (G409): how far OUT from the HIVE pivot line (y = Field.CENTER_IN) a tipped cell's spill zone reaches (in).
         * Shooting poses stand outside it. Tip a real HIVE on day one (docs/START_HERE.md); if balls reach the robot's rear, raise this.
         */
        public static double TIP_SPILL_REACH_IN = 40.0;
        /** VERIFY (G409): spill zone margin around the cell's top-view footprint, on each side and past the pivot line (in). A guess. */
        public static double TIP_SPILL_MARGIN_IN = 6.0;
        /** FIXED (manual Table 10-2): LEAVE is worth 3 points in AUTO. */
        public static final int LEAVE_POINTS = 3;
        /** FIXED (manual Table 10-2): PARK is worth 5 points in AUTO. */
        public static final int PARK_POINTS = 5;
        /** FIXED (manual Table 10-2): a HIVE TIP is worth 20 points in AUTO. */
        public static final int TIP_POINTS = 20;

        // ---- field zones and layout used by the validator and the diagrams (RED frame) --------

        /**
         * FIXED (official field CAD, wall to the far edge of the tape): the red LOADING ZONE is 11.573 in deep, x [0, 11.573].
         * The 11 in in checklist 3.2-3.4 is the length of the tape strip itself, which starts 0.573 in off the wall because the
         * tape does not cover the tabs on the tiles (the same 0.573 in offset as the GARDEN tape).
         */
        public static final double RED_LOADING_ZONE_X_MIN_IN = 0.0;
        public static final double RED_LOADING_ZONE_X_MAX_IN = 11.573;
        /** FIXED (CAD, outer edge of the tape): the red LOADING ZONE spans y 94.584 to 117.274 in; the blue one is its half-turn image. */
        public static final double RED_LOADING_ZONE_Y_MIN_IN = 94.584;
        public static final double RED_LOADING_ZONE_Y_MAX_IN = 117.274;

        /** FIXED (CAD, outer edge of the two 1 in tape strips): the red GARDEN is 22.69 x 2 in in the corner of tile A1. */
        public static final double RED_GARDEN_X_MIN_IN = 0.574;
        public static final double RED_GARDEN_X_MAX_IN = 23.264;
        public static final double RED_GARDEN_Y_MIN_IN = 0.574;
        public static final double RED_GARDEN_Y_MAX_IN = 2.574;
        /** FIXED (CAD): centers of the 4 red GARDEN POLLEN along the audience wall, from the red wall (in); the spacing is 2.89 in. */
        public static final double[] RED_GARDEN_POLLEN_X_IN = {1.40, 4.29, 7.18, 10.07};
        /** FIXED (CAD): y of those centers: one POLLEN radius (1.4 in) off the audience wall. */
        public static final double RED_GARDEN_POLLEN_Y_IN = 1.40;

        /** FIXED (CAD, +/- 1 in): the UP cell's footprint, as distance OUT from the HIVE pivot line to its near and far ends (in). */
        public static final double UP_CELL_PLAN_OUT_NEAR_IN = 1.62;
        public static final double UP_CELL_PLAN_OUT_FAR_IN = 20.06;
        /** FIXED (CAD): the same for the DOWN cell. It overhangs the frame, but 35.5 in or more up: a robot passes under it. */
        public static final double DOWN_CELL_PLAN_OUT_NEAR_IN = 2.72;
        public static final double DOWN_CELL_PLAN_OUT_FAR_IN = 25.13;

        /** TUNE: an INTAKE step belongs to a FLOWER or GARDEN when its target is within this distance of its center or zone (in). */
        public static double INTAKE_TARGET_MATCH_RADIUS_IN = 12.0;

        // ---- drive model for the timing estimate: starting values, NOT measured (see docs/AUTOS.md, "About the numbers") ----

        /** ADD: cruise speed on a path (in/s), below top speed so it can brake. Start 48 (40 to 56); then 0.8 x Pedro velocity tuner. */
        public static double CRUISE_SPEED_IN_PER_SEC = 48.0;
        /** ADD: acceleration and braking along a path (in/s per s). Start 110 (range 70 to 160); later 0.8 x the Pedro tuner result. */
        public static double ACCEL_IN_PER_SEC2 = 110.0;
        /** ADD: how fast the robot turns (deg/s); a turn overlaps the drive. Start 150 (range 100 to 200); later time a 90 degree turn. */
        public static double TURN_RATE_DEG_PER_SEC = 150.0;
        /** ADD: time to settle inside the end tolerance after every stop (s). Start 0.4 (range 0.2 to 0.6). */
        public static double SETTLE_SEC = 0.4;
        /** ADD: default time to scoop POLLEN off the floor (s); an INTAKE step may override it. Start 2.0 (range 1.5 to 3.0). */
        public static double INTAKE_DWELL_FLOOR_SEC = 2.0;
        /** ADD: default time to sweep up the GARDEN POLLEN line (s). Start 3.0 (range 2.0 to 5.0). */
        public static double INTAKE_DWELL_GARDEN_SEC = 3.0;
        /** ADD: time to aim and spin the flywheel up before a volley (s). Start 1.5 (range 0.9 to 2.2); later time 20 spin-ups. */
        public static double AIM_SPINUP_SEC = 1.5;
        /** VERIFY (vendor figure): time for the feeder to push ONE POLLEN at FULL power (s); used only by {@link #TIME_PER_SHOT_SEC}. */
        public static double FEED_SEC_PER_POLLEN_AT_FULL_POWER = 0.30;
        /** TUNE: least time between two POLLEN of a volley (s), however fast the feeder runs: the flywheel must recover. Start 0.35. */
        public static double TIME_PER_SHOT_MIN_SEC = 0.35;
        /**
         * ADD: time to feed one POLLEN (s): {@link #FEED_SEC_PER_POLLEN_AT_FULL_POWER} / {@code Shooter.FEEDER_FORWARD_POWER}, at least
         * {@link #TIME_PER_SHOT_MIN_SEC}. Later: time ten volleys of 4 and divide by 4.
         */
        public static double TIME_PER_SHOT_SEC = timePerShotAt(Shooter.FEEDER_FORWARD_POWER);

        /**
         * The time between two POLLEN (s) at {@code feederPower} (0-1): full-power time / power, at least {@link #TIME_PER_SHOT_MIN_SEC}.
         * Infinite at 0 or less.
         */
        public static double timePerShotAt(double feederPower) {
            return feederPower > 0.0 ? Math.max(FEED_SEC_PER_POLLEN_AT_FULL_POWER / feederPower, TIME_PER_SHOT_MIN_SEC) : Double.POSITIVE_INFINITY;
        }
        /** TUNE: chance that one POLLEN scores, used ONLY for the "expected points" estimate. Start 0.6 (range 0.55 to 0.70). */
        public static double PLAN_SHOT_SUCCESS = 0.6;
        /**
         * TUNE: time from the tipping POLLEN leaving the shooter until the tip is complete (s). Start 5.5 (range 3.4 to 6.5).
         * A tip done before TELEOP counts as AUTO (manual 10.5): after the 30 s buzzer is fine if it ends within {@link #TRANSITION_SEC}.
         */
        public static double TIP_SETTLE_PLAN_SEC = 5.5;
        /** FIXED (manual Table 9-1): the pause between AUTO and TELEOP is 8 s; no robot may move under power in it (G403). */
        public static final double TRANSITION_SEC = 8.0;
        /** VERIFY: time from a POLLEN leaving the shooter to landing in the cell (s); a tip counts from the moment it LANDS. */
        public static double BALL_FLIGHT_SEC = 0.5;
        /**
         * ADD: time from the tipping POLLEN LANDING until the camera sees the tip and the feeder STOPS (s). Slow on purpose:
         * the cell must swing half way, then {@code AutoShoot.VISION_LOSS_PAUSE_SEC}. A spare POLLEN may be launched: the validator warns.
         */
        public static double TIP_STOP_LATENCY_SEC = 0.85;

        // ---- validator limits ------------------------------------------------------------------

        /** TUNE: finish this long (s) before the 30 s limit; an estimate inside the margin is a WARN. */
        public static double TIME_SAFETY_MARGIN_SEC = 2.0;
        /** FIXED: spacing of the COARSE samples the validator checks along every leg (in); see routes/Sweep.java. */
        public static final double PATH_SAMPLE_STEP_IN = 1.0;
        /** FIXED: angular spacing of the coarse samples while the robot turns, in place or along a leg (deg). */
        public static final double TURN_SAMPLE_STEP_DEG = 5.0;
        /** FIXED: how finely the validator measures a collision once close to one (in). Numeric precision, not a safety margin. */
        public static final double SWEEP_RESOLUTION_IN = 0.001;
        /** FIXED (numeric guard): most times the validator halves a gap between samples before giving up; a heading JUMP is an ERROR. */
        public static final int SWEEP_MAX_CUTS = 40;
        /**
         * TUNE (G417 / G409 design guard): extra clearance on EVERY side of the HIVE frame footprint (in); covers field error and drift.
         * Solid keep-out (G409, G417): the lane under the HIVE only with {@code allowUnderHive}; WARN if the HIVE could still tip.
         */
        public static double HIVE_KEEPOUT_MARGIN_IN = 3.0;
        /**
         * TUNE: height below which a HIVE part is an obstacle (in): robot height (Robot.HEIGHT_IN) plus 1 in.
         * Keep below {@code Field.HIVE_LOWEST_CELL_POINT_IN}.
         */
        public static double HIVE_SOLID_HEIGHT_IN = 16.0;
        /** TUNE (G409 / G417): clearance on both sides of the HIVE foot bars and leg stubs (in); same as the footprint margin. */
        public static double HIVE_LANE_MARGIN_IN = 3.0;
        /** TUNE: extra clearance around a FLOWER plate for all of the robot except the flat wheel pressing into the POLLEN (in). */
        public static double FLOWER_KEEPOUT_MARGIN_IN = 0.5;

        // ---- FLOWER pick-up: the WIGGLE (autoshoot.routes.FlowerWiggle): one flat wheel rolls the bottom POLLEN over the ring lip ----
        //   APPROACH: drive straight at the wall, off center, one wheel beside the POLLEN. PUSH: turn toward it.
        //   RELEASE: turn back so the next POLLEN drops. REPEAT once per POLLEN wanted, then back straight out.

        /** ADD: wheel-to-POLLEN distance along the wall (middle to middle) at the wiggle start (in); a small turn must reach it. */
        public static double FLOWER_WHEEL_START_OFFSET_IN = 3.8;
        /** ADD: how close the pressing wheel's middle gets to the POLLEN's middle at the end of the push (in); closer jams the ball. */
        public static double FLOWER_WHEEL_PRESS_OFFSET_IN = 1.8;
        /** ADD: true if the POLLEN starts INBOARD of the pressing wheel (toward the center line), false if OUTBOARD. Check both wheels. */
        public static boolean FLOWER_WHEEL_BALL_INBOARD = true;
        /** TUNE: biggest turn of the push (deg). If the wheel needs more to reach the ball, the validator reports a failed pick-up. */
        public static double FLOWER_WIGGLE_MAX_TURN_DEG = 20.0;
        /** ADD: how long the robot stays turned in, wheel pressed on the ball and spinning, before it turns back (s). */
        public static double FLOWER_WIGGLE_PUSH_HOLD_SEC = 0.25;
        /** ADD: how long the robot stays turned back, so the next POLLEN can drop into the ring hole before the next push (s). */
        public static double FLOWER_WIGGLE_RELEASE_HOLD_SEC = 0.4;
        /** ADD: wiggle cycles per POLLEN (guess 1); a FLOWER (4 POLLEN) needs 4 times this, at most {@link #FLOWER_WIGGLE_MAX_CYCLES}. */
        public static int FLOWER_WIGGLE_CYCLES_PER_POLLEN = 1;
        /** TUNE: most cycles planned per pick-up; keep at least FLOWER_POLLEN (4) times the cycles per POLLEN (ConstantsCheck warns). */
        public static int FLOWER_WIGGLE_MAX_CYCLES = 6;
        /** ADD: time for one half of a cycle's turn (in or out) (s); never less than {@link #TURN_RATE_DEG_PER_SEC} allows. */
        public static double FLOWER_WIGGLE_TURN_SEC = 0.35;
        /** TUNE: a wiggle turn is done when its heading is within this many degrees of the wanted one. */
        public static double FLOWER_WIGGLE_HEADING_TOLERANCE_DEG = 2.0;
        /** TUNE: longest a wiggle turn may take (s); then the robot gives up, turns back and backs out (it never keeps pushing). */
        public static double FLOWER_WIGGLE_TURN_TIMEOUT_SEC = 1.5;
        /** ADD: length of the straight final approach to the wiggle start pose (in), so the robot is straight and slow at the ball. */
        public static double FLOWER_APPROACH_LENGTH_IN = 6.0;
        /** ADD: fraction (0-1) of the cruise speed used for the final approach and for the retreat. */
        public static double FLOWER_APPROACH_SPEED_FRACTION = 0.3;
        /** ADD: how far (inches) the robot backs straight out after the last cycle. */
        public static double FLOWER_RETREAT_LENGTH_IN = 6.0;
        /**
         * ADD: gap the CHASSIS (without the two flat wheels) keeps from the FLOWER plate during the WHOLE wiggle (in).
         * The robot stands out so the swinging corner keeps it; if the flat wheels reach too little, the validator says by how much.
         */
        public static double FLOWER_CHASSIS_CLEARANCE_IN = 0.5;
        /** TUNE (G304.C): a start footprint within this distance of a perimeter wall counts as touching it (in). */
        public static double START_WALL_CONTACT_TOLERANCE_IN = 0.75;

        // ---- where to set the robot up: search over every legal start (rule G304; autoshoot.routes.StartPoseSearch) ----
        // G304: any heading, anywhere on its own half if it touches a perimeter wall and stays clear of the HIVE, FLOWERS and LOADING ZONE.
        // The search tries places along the three own walls.

        /** TUNE: the search tries a start every this many inches along each own wall. */
        public static double START_SEARCH_STEP_IN = 0.25;
        /** TUNE: heading step of the search (deg); it must divide 90 evenly so 0, 90, 180 and -90 are tried (ConstantsCheck checks). */
        public static double START_SEARCH_HEADING_STEP_DEG = 5.0;
        /** TUNE ("placement margin"): a person sets the robot by hand, so a route must still work this many inches off along the wall. */
        public static double START_PLACEMENT_MARGIN_IN = 1.0;
        /** TUNE: the same margin for heading (deg): a person setting the robot by eye is easily this far off. */
        public static double START_PLACEMENT_MARGIN_DEG = 3.0;
        /** TUNE: most full validator checks the search makes (fastest start first) before it gives up, so it cannot run for minutes. */
        public static int START_SEARCH_MAX_VALIDATIONS = 3000;
        /** TUNE: starts whose routes differ by less than this (s) count as equally fast; the search then prefers the easier to place. */
        public static double START_SEARCH_TIE_SEC = 0.001;
        /** TUNE: a heading within this many degrees of 0, 90, 180 or -90 is called "straight" by {@code StartPlacement.placementText}. */
        public static double PLACEMENT_ALIGNED_TOLERANCE_DEG = 1.0;
        /** TUNE: how far the robot may overlap a field wall before the validator reports it (in). Rounding only: never clip a wall. */
        public static double FIELD_BOUNDS_TOLERANCE_IN = 0.1;
        /**
         * TUNE (QA21, manual 10.5.4): touching ANY wall at the END of AUTO loses LEAVE (3), even in the LOADING ZONE (PARK (5) stays).
         * So the whole footprint must end this far off every wall (in). Only the robot counts, not a POLLEN squeezed on the wall (QA47).
         */
        public static double LEAVE_WALL_MARGIN_IN = 1.5;
        /** TUNE (manual Fig 10-7, field tolerance +/- 1 in): a PARK that overlaps the zone by less than this (in) is a WARN. */
        public static double PARK_MIN_OVERLAP_IN = 3.0;
        /** TUNE: an explicit INTAKE/SHOOT/PARK pose farther than this (in) from where the robot is gets a WARN (add a DRIVE). */
        public static double IMPLICIT_MOVE_WARN_IN = 3.0;
        /** VERIFY: closest launch-point distance to the cell aim point (in). */
        public static double SHOOT_STANDOFF_MIN_IN = 30.0;
        /** VERIFY: farthest launch-point distance to the aim point (in); it must reach the anchor shot (front on the wall, 39.0 in). */
        public static double SHOOT_STANDOFF_MAX_IN = 39.5;
        /** TUNE: standoff (in) used for the nominal pose drawn when a SHOOT leaves its pose to the solver. */
        public static double SHOOT_STANDOFF_NOMINAL_IN = 34.0;
        /** TUNE: largest aim error of the robot's back toward the cell before a WARN (deg). */
        public static double SHOOT_AIM_TOLERANCE_DEG = 15.0;

        // ---- route diagrams (autoshoot.render; SVG, top view, audience at the bottom) ---------------

        /** TUNE: width and height of the SVG (px); the diagrams must stay readable at this size. */
        public static double RENDER_CANVAS_PX = 900.0;
        /** TUNE: pixels per field inch (px/in); leaves room for the title above and the footer below. */
        public static double RENDER_FIELD_SCALE_PX_PER_IN = 4.6;
        /** TUNE: distance from the top of the SVG to the rear wall of the field (px). */
        public static double RENDER_FIELD_TOP_PX = 64.0;
        /** TUNE: how much of the ALLIANCE AREA (54 in deep, manual 9.5) is drawn outside the field wall, faded out (in). */
        public static double RENDER_ALLIANCE_AREA_SHOWN_IN = 20.0;
        /** FIXED (CAD, outer edges of the tape): the ALLIANCE AREA spans y 22.26 to 119.08 in along the wall. */
        public static final double RENDER_ALLIANCE_AREA_Y_MIN_IN = 22.26;
        public static final double RENDER_ALLIANCE_AREA_Y_MAX_IN = 119.08;
        /** TUNE: ink of a RED alliance route. */
        public static String RENDER_INK_RED = "#c62828";
        /** TUNE: ink of a BLUE alliance route. */
        public static String RENDER_INK_BLUE = "#1565c0";
        /** TUNE: colour of the FRONT (intake) end of a robot footprint. */
        public static String RENDER_FRONT_COLOR = "#2e7d32";
        /** TUNE: colour of the BACK (shooter) end of a robot footprint. */
        public static String RENDER_BACK_COLOR = "#ef6c00";
        /** TUNE: light and dark floor tile fills (they alternate like the real checkerboard of tiles). */
        public static String RENDER_TILE_LIGHT = "#f3f1ea";
        public static String RENDER_TILE_DARK = "#e0ddd2";
        /** TUNE: page background and text colour of the diagram. */
        public static String RENDER_BACKGROUND = "#ffffff";
        public static String RENDER_TEXT_COLOR = "#222222";
        /** TUNE: base font size of labels, in SVG pixels (smaller items scale from it). */
        public static double RENDER_FONT_PX = 11.0;
        /** TUNE: average glyph width as a fraction of the font size; only used to keep labels from overlapping. */
        public static double RENDER_LABEL_CHAR_WIDTH_EM = 0.58;
        /** TUNE: radius of the numbered circle that marks each step, in SVG pixels. */
        public static double RENDER_BADGE_RADIUS_PX = 8.5;
        /** TUNE: radius of the ringed dot at the robot's center of rotation on every outline (px); it is off-center on the robot. */
        public static double RENDER_POSE_MARK_RADIUS_PX = 3.4;
        /** TUNE: radius, in field inches, of the dashed ring drawn around an INTAKE target of each source. */
        public static double RENDER_INTAKE_RING_FLOOR_IN = 5.0;
        public static double RENDER_INTAKE_RING_FLOWER_IN = 7.5;
        public static double RENDER_INTAKE_RING_GARDEN_IN = 7.0;
        /** TUNE: validator findings that fit under a diagram; with more, the last line says how many are left out. */
        public static int RENDER_MAX_ISSUE_LINES = 5;
        /** TUNE: gap between the bottom of the field (below its labels) and the legend (px). */
        public static double RENDER_LEGEND_GAP_PX = 56.0;
        /** TUNE: thickness of the tinted strip along a wall that shows where a start may stand (rule G304) (in). */
        public static double RENDER_START_BAND_THICKNESS_IN = 2.5;
        /** TUNE: how strongly (0 to 1) the legal start stretches are tinted in the alliance's ink. */
        public static double RENDER_START_BAND_OPACITY = 0.35;
        /** TUNE: true = the gallery (docs/autos) shows the legal start stretches. After a change run tools/render-autos.sh (or .bat). */
        public static boolean RENDER_GALLERY_SHOWS_START_BANDS = true;
    }

    // =========================================================================================
    // ROBOT GEOMETRY (the goBILDA StarterBot converted to mecanum)
    // =========================================================================================
    public static final class Robot {
        private Robot() {
        }

        /**
         * FIXED (goBILDA drawing): overall length, front to back (in; 452 mm), the OUTER PERIMETER with the wheels.
         * Not centered on the rotation center (see {@link #FRONT_EXTENT_IN}). Used for the 18 in start cube (R102).
         */
        public static final double LENGTH_IN = 17.80;
        /** MEASURED (team, 2026-11-13): overall width, side to side (in); with the length it fits the 18 in start cube (R102). */
        public static double WIDTH_IN = 17.62;

        // ---- where the perimeter lies around the center of rotation ----
        // The robot's POSITION is the point it spins about (about mid-way between the axles), NOT the middle of the perimeter.
        // These four numbers are the distances from that point to the perimeter in each direction.

        /** VERIFY: distance from the center of rotation to the FRONT edge (the flat wheels' outer edge) (in). FRONT + REAR = LENGTH_IN. */
        public static double FRONT_EXTENT_IN = 9.77;
        /** MEASURED (team, 2026-11-13): distance from the center of rotation to the REAR edge, the back of the robot frame (in). */
        public static double REAR_EXTENT_IN = 8.03;
        /** MEASURED (team, 2026-11-13): distance from the center of rotation to the LEFT edge (in). LEFT + RIGHT must equal WIDTH_IN. */
        public static double LEFT_EXTENT_IN = 8.81;
        /** MEASURED (team, 2026-11-13): distance from the center of rotation to the RIGHT edge (in). See {@link #LEFT_EXTENT_IN}. */
        public static double RIGHT_EXTENT_IN = 8.81;
        /** VERIFY: height of the tallest part, the top of the Limelight (in): about 15. Measure it with a tape. */
        public static double HEIGHT_IN = 15.0;
        /** FIXED (goBILDA drawing): mecanum wheel diameter (in), 104 mm. */
        public static final double WHEEL_DIAMETER_IN = 4.09;

        /** MEASURED (team, 2026-11-13): ball exit point, forward of the rotation center (in); negative = behind (it fires out the BACK). */
        public static double LAUNCH_POINT_FORWARD_IN = -5.38;
        /** VERIFY: sideways offset of the ball's path from the center line (in); positive = robot's LEFT, negative = RIGHT. */
        public static double LAUNCH_POINT_LEFT_IN = -0.16;

        // ---- the two flat intake wheels ----
        // Two small wheels lie FLAT (discs parallel to the floor) at the two front corners; only they stick out in front of the frame.
        // ONE of them wiggles into a FLOWER's bottom POLLEN (see autoshoot.routes.FlowerPress).

        /**
         * ADD: how far the flat wheels stick out in front of the chassis frame (in), from its front edge to a wheel tip.
         * {@link #LENGTH_IN} includes them. They must still reach the ball after a corner swings; the validator says how much is missing.
         */
        public static double INTAKE_REACH_IN = 2.7;
        /**
         * Derived, not a setting (in): the chassis FRAME's reach in front of the center of rotation,
         * {@link #FRONT_EXTENT_IN} minus {@link #INTAKE_REACH_IN}.
         */
        public static double CHASSIS_FRONT_EXTENT_IN = FRONT_EXTENT_IN - INTAKE_REACH_IN;
        /**
         * ADD: how far the middle of each flat wheel is from the center line (in). Too far apart to straddle a 2.8 in POLLEN, so the robot
         * stands off center at a FLOWER and wiggles one wheel in. The wheel is {@code hypot(forward distance, this)} from the spin point.
         */
        public static double INTAKE_WHEEL_OFFSET_IN = 6.1;
        /** VERIFY: diameter of a flat intake wheel (in); sets the size of the square the validator keeps out of FLOWER plates. */
        public static double INTAKE_WHEEL_DIAMETER_IN = 2.8;

        /** MEASURED (team, 2026-11-13): height of the ball's CENTER above the floor at launch (in); for the ballistics print-out. */
        public static double LAUNCH_HEIGHT_IN = 5.975;
        /** VERIFY: the fixed launch angle above horizontal (deg), about 68.5. For the physics check on the Shooter Tuner screen. */
        public static double LAUNCH_ANGLE_DEG = 68.5;
    }

    // =========================================================================================
    // SHOOTER (single fixed-angle flywheel + a feeder servo that pushes POLLEN into it)
    // =========================================================================================
    public static final class Shooter {
        private Shooter() {
        }

        /** How the number of POLLEN fired is decided. */
        public enum ShotCountMode {
            /** Feed for a fixed time per ball, capped at {@link #MAX_SHOTS_PER_VOLLEY}. Never faults. */
            TIMED,
            /** Count the speed dip each ball causes. Stops at the cap; faults if no dip is ever seen. */
            DIP,
            /** Count dips AND keep a timeout: stops at the cap or when the timeout expires. Never faults. */
            HYBRID
        }

        /** How the feeder follows the flywheel. */
        public enum FeedMode {
            /** Once the first ball is released, keep the feeder running until the volley ends. */
            CONTINUOUS,
            /** Feeder runs only while the flywheel is inside its speed window, so each ball is fed at full speed. */
            GATED_PER_BALL
        }

        /** TUNE: flywheel speed for the manual launch button and the existing autonomous routines (ticks/s). */
        public static int MANUAL_TARGET_TPS = 1300;
        /** TUNE: the manual launch feeds only once the flywheel is faster than this (ticks/s). */
        public static int MANUAL_MIN_TPS = 950;

        /** FIXED (rule G407): a robot may control at most 4 POLLEN, so a volley is at most 4 shots. */
        public static final int MAX_SHOTS_PER_VOLLEY = 4;

        /**
         * ADD: flywheel speed (ticks/s) by distance (in), BALL EXIT to aim point: {distance_in, velocity_tps}, sorted.
         * Measured on the robot 2026-11-30: 1300 scored at 30 in and 37 in straight at the HIVE, and at 43 in from 30 degrees to
         * either side (the 43 in is the straight line to the cell). (Tried 1400 the same day; back to 1300 on the driver's word.)
         * The 39.0 in anchor (front on the wall) is computed: re-measure the distance from the ball exit to the cell opening center with a tape.
         */
        public static double[][] SHOT_TABLE = {
                {30.0, 1300.0},
                {37.0, 1300.0},
                {43.0, 1300.0}};

        /** TUNE: Shooter Tuner speed steps (ticks/s): normal, then big (left bumper held). */
        public static double TUNER_SPEED_STEP_TPS = 10.0;
        public static double TUNER_SPEED_BIG_STEP_TPS = 50.0;
        /** TUNE: Shooter Tuner range steps (in): normal, then big. */
        public static double TUNER_RANGE_STEP_IN = 0.5;
        public static double TUNER_RANGE_BIG_STEP_IN = 2.0;
        /** TUNE: range the Shooter Tuner starts at (in): the anchor spot where the team saw the shot work. */
        public static double TUNER_START_RANGE_IN = 39.0;

        /** TUNE: slack on each end of the table when choosing a shooting range, so the planner aims inside it (in). */
        public static double RANGE_MARGIN_IN = 1.5;

        /** VERIFY: apply the PIDF values below at init (goBILDA StarterBot values for a 6000 rpm motor, max about 2800 ticks/s). */
        public static boolean FLYWHEEL_APPLY_PIDF = true;
        public static double FLYWHEEL_PIDF_P = 40.0;
        public static double FLYWHEEL_PIDF_I = 0.0;
        public static double FLYWHEEL_PIDF_D = 0.0;
        public static double FLYWHEEL_PIDF_F = 12.5;
        /** TUNE: true = the flywheel BRAKES to a stop when told to stop; coasting can throw a loose POLLEN out, so keep true. */
        public static boolean FLYWHEEL_BRAKE_ON_STOP = true;
        /** TUNE: speed to hold while idle between volleys, in ticks per second. 0 = stop completely. */
        public static double FLYWHEEL_IDLE_TPS = 0.0;

        /** TUNE: the flywheel counts as "at speed" this far BELOW its target (fraction of target). */
        public static double AT_SPEED_BELOW_FRAC = 0.06;
        /** TUNE: ... and this far ABOVE its target. */
        public static double AT_SPEED_ABOVE_FRAC = 0.06;
        /** TUNE: absolute slack in ticks per second added to both ends (covers encoder quantization noise). */
        public static double AT_SPEED_FLOOR_TPS = 20.0;
        /** TUNE: the speed must stay inside the window this long (s) before the shooter is declared ready. */
        public static double AT_SPEED_RISE_SEC = 0.10;
        /** TUNE: ... and must stay outside it this long (s) before it is declared not ready (keep short). */
        public static double AT_SPEED_FALL_SEC = 0.03;

        /** VERIFY: feeder servo power while pushing a ball (the stock StarterBot uses 1.0). */
        public static double FEEDER_FORWARD_POWER = 0.3;
        /** VERIFY: feeder power when run BACKWARD by hand to clear a jam (0 to 1). Slow on purpose: it must free a ball, not throw it. */
        public static double FEEDER_REVERSE_POWER = 0.15;
        /** VERIFY: flywheel power (0 to 1) when run BACKWARD by hand to clear a jam. No speed control; raise it only a little at a time. */
        public static double FLYWHEEL_UNJAM_POWER = 0.15;
        /** VERIFY: set true if "forward" feeds the ball the wrong way. */
        public static boolean FEEDER_INVERTED = false;

        public static ShotCountMode SHOT_COUNT_MODE = ShotCountMode.HYBRID;
        public static FeedMode FEED_MODE = FeedMode.GATED_PER_BALL;

        /** TUNE: a ball counts as fired when the speed drops this far below target (fraction of target). Measure with the shooter tuner. */
        public static double SHOT_DIP_FRAC = 0.05;
        /** TUNE: after a counted dip, no second shot is counted for this long (s). Keep below the time between balls. */
        public static double SHOT_REFRACTORY_SEC = 0.15;
        /** TUNE: seconds the feeder may run per ball in TIMED/HYBRID mode. */
        public static double FEED_SECONDS_PER_SHOT = 0.9;
        /** TUNE: absolute limit for one whole volley in seconds, whatever the count says. */
        public static double VOLLEY_MAX_SEC = 5.5;
        /** TUNE: if no new ball is seen for this long (s) while feeding, the hopper is empty. Keep above the time between balls; a volley of only 1-2 shots means too small. */
        public static double EMPTY_AFTER_LAST_SHOT_SEC = 1.8;
    }

    // =========================================================================================
    // AUTO-SHOOT: choosing where to stand (the "closest feasible scoring pose")
    // =========================================================================================
    public static final class AutoShoot {
        private AutoShoot() {
        }

        /** TUNE: extra clearance (in) kept between the robot and the HIVE frame / FLOWERS, beyond the robot's own size. */
        public static double KEEPOUT_MARGIN_IN = 1.5;
        /**
         * TUNE (default false; G409 / G417): may the TeleOp planner drive UNDER the HIVE, between its foot bars? It saves about 20 in,
         * but the planner cannot know the HIVE is at rest. If on, only the foot bars and leg stubs are solid.
         */
        public static boolean ALLOW_UNDER_HIVE = false;
        /** TUNE: how close to a perimeter wall the edge of the robot may be placed (in; 0 = touching). */
        public static double WALL_CLEARANCE_IN = 0.25;

        /** VERIFY: half-angle of the cone (deg) around the direction the cell opening faces, in which the shooter may stand. */
        public static double SHOOT_CONE_HALF_ANGLE_DEG = 20.0;
        /** TUNE: resolution of the search over the cone (deg). */
        public static double SHOOT_CONE_STEP_DEG = 2.5;
        /** TUNE: resolution of the search over range (in). */
        public static double SHOOT_RANGE_STEP_IN = 1.0;
        /** TUNE: range the solver prefers when several poses are equally close (in); 39.0 is the anchor shot spot. */
        public static double PREFERRED_RANGE_IN = 39.0;

        /** TUNE: planning cost of turning the robot, in inches of travel per degree. */
        public static double PLAN_ROTATION_COST_IN_PER_DEG = 0.15;
        /** TUNE: planning cost of being away from the preferred range, in inches of travel per inch. */
        public static double PLAN_RANGE_COST_IN_PER_IN = 0.40;
        /** TUNE: planning cost of standing off the opening's centre line, in inches of travel per degree. */
        public static double PLAN_AZIMUTH_COST_IN_PER_DEG = 0.20;

        // ---- driving to the scoring pose -------------------------------------------------
        /** TUNE: the drive hands over to fine alignment when the robot is this close to the scoring pose (inches). */
        public static double APPROACH_HANDOFF_IN = 6.0;
        /** TUNE: ... and its heading is within this of the scoring heading (degrees). */
        public static double APPROACH_HANDOFF_DEG = 25.0;
        /** TUNE: ... and it is moving slower than this (inches per second). */
        public static double APPROACH_HANDOFF_SPEED_IN_S = 14.0;
        /** TUNE: the approach gives up after distance / this speed plus a fixed allowance (inches per second). */
        public static double APPROACH_TIMEOUT_SPEED_IN_S = 25.0;
        /** TUNE: fixed allowance added to the approach timeout (seconds). */
        public static double APPROACH_TIMEOUT_EXTRA_SEC = 2.0;
        /** TUNE: slower than this for the stall time while still far from the pose means the robot is stuck (inches per second). */
        public static double APPROACH_STALL_SPEED_IN_S = 1.6;
        /** TUNE: how long the robot must be stalled before the approach is abandoned (seconds). */
        public static double APPROACH_STALL_SEC = 0.7;
        /** TUNE: stall detection is ignored for this long after the approach starts, while the robot accelerates (seconds). */
        public static double APPROACH_STALL_GRACE_SEC = 0.8;
        /** TUNE: stall detection only applies while farther than this from the pose (inches). */
        public static double APPROACH_STALL_MIN_DIST_IN = 4.0;
        /** TUNE: in a Pedro path, a waypoint closer than this (in) to the previous point is dropped (a zero-length line fails). */
        public static double PATH_MIN_LEG_IN = 0.5;

        // ---- keeping the whole robot (not just its center) off the walls while it drives ----
        // The route checker (core/RouteSweep) slides the robot's real outline along the route and tests it against walls, HIVE, FLOWERS.

        /** TUNE: the route checker looks at the robot at least every this many inches of driving (smaller = slower but finer). */
        public static double PATH_SWEEP_STEP_IN = 1.0;
        /** TUNE: ... and at least every this many degrees of turning (a turning rectangle sweeps its corners through a wide arc). */
        public static double PATH_SWEEP_STEP_DEG = 3.0;
        /** VERIFY: how much closer than a clearance margin the checker forgives (in), for rounding. Keep far below WALL_CLEARANCE_IN. */
        public static double PATH_SWEEP_TOLERANCE_IN = 0.05;
        /** TUNE: the finest spacing the checker refines to when the robot is very close to something (inches). */
        public static double PATH_SWEEP_MIN_STEP_IN = 0.02;
        /** TUNE: most turning per inch driven (deg/in) when the planner squeezes a turn into a route (robot against a wall). */
        public static double PATH_MAX_TURN_DEG_PER_IN = 4.0;
        /** TUNE: a turn squeezed into the part of a route far from walls ends this many inches early, so the heading can catch up (in). */
        public static double PATH_TURN_SETTLE_IN = 3.0;
        /** TUNE: for a long turn against a wall, the planner adds a bend on open floor: tries points on a ring this many degrees apart. */
        public static double PATH_DETOUR_ANGLE_STEP_DEG = 15.0;

        // ---- fine alignment ---------------------------------------------------------------
        /** TUNE: alignment is settled when the position error is below this (inches). Mecanum drives rarely settle below about 1 in. */
        public static double ALIGN_POS_TOL_IN = 1.5;
        /** TUNE: ... the heading error is below this (degrees). */
        public static double ALIGN_HEADING_TOL_DEG = 2.0;
        /** TUNE: ... the speed is below this (inches per second). */
        public static double ALIGN_SPEED_TOL_IN_S = 1.5;
        /** TUNE: ... the turn rate is below this (degrees per second). */
        public static double ALIGN_OMEGA_TOL_DEG_S = 8.0;
        /** TUNE: ... and all of that has held for this long (seconds). */
        public static double ALIGN_SETTLE_SEC = 0.20;
        /** TUNE: alignment gives up after this long (seconds); it still shoots if the relaxed shot tolerances are met. */
        public static double ALIGN_TIMEOUT_SEC = 3.0;
        /** TUNE: if pushed this far from the scoring pose after alignment, drive back to it (inches). */
        public static double REAPPROACH_IN = 8.0;
        /**
         * TUNE: if a shove turns the robot this far (deg) from its hold heading, the controller plans a NEW route (it is wall-checked).
         * Must be MORE than {@link #APPROACH_HANDOFF_DEG}, or ALIGN would send the robot back to PLAN.
         */
        public static double REAPPROACH_HEADING_DEG = 45.0;

        /** TUNE: let the camera nudge the hold pose (heading toward the aim point, range toward the planned range). */
        public static boolean VISION_TRIM_ENABLED = true;
        /** TUNE: fraction of the camera's heading error applied per update. The aim is camera-based: the robot turns until the camera says it points at the cell. */
        public static double VISION_HEADING_GAIN = 0.8;
        /** TUNE: largest heading change per update (degrees). */
        public static double VISION_HEADING_STEP_DEG = 8.0;
        /** TUNE: largest total heading turn the camera may ask for (degrees). The shot gate uses the camera's own aim error while tags are in view. */
        public static double VISION_HEADING_TRIM_MAX_DEG = 30.0;
        /** TUNE: fraction of the camera's range error applied per update. */
        public static double VISION_RANGE_GAIN = 0.5;
        /** TUNE: largest range change per update (inches). */
        public static double VISION_RANGE_STEP_IN = 1.5;
        /** TUNE: largest total range trim (inches). */
        public static double VISION_RANGE_TRIM_MAX_IN = 4.0;
        /** TUNE: minimum seconds between two camera trims. */
        public static double VISION_TRIM_PERIOD_SEC = 0.10;
        /** TUNE: the camera only trims once the robot is within this many alignment tolerances of the hold position. */
        public static double VISION_TRIM_ENTER_POS_FACTOR = 6.0;
        /** TUNE: ... and within this heading error of the hold heading (degrees). */
        public static double VISION_TRIM_ENTER_HEADING_DEG = 30.0;
        /** TUNE: the logic clock never advances more than this per loop, so one long loop cannot trip a timer (seconds). */
        public static double MAX_LOOP_DT_SEC = 0.2;

        // ---- the shot gate -----------------------------------------------------------------
        /** TUNE: the robot must be slower than this to feed a ball (inches per second). */
        public static double SHOT_MAX_SPEED_IN_S = 3.0;
        /** TUNE: ... and turning slower than this (degrees per second). */
        public static double SHOT_MAX_OMEGA_DEG_S = 15.0;
        /** TUNE: ... and the shooter must point at the aim point within this (degrees). */
        public static double SHOT_HEADING_TOL_DEG = 4.0;
        /** TUNE: if alignment times out, shooting is still allowed when the robot is within this of the scoring pose (inches). */
        public static double SHOT_RELAXED_POS_TOL_IN = 3.0;
        /** TUNE: seconds the flywheel may take to reach speed once the robot is in place before the volley is abandoned. */
        public static double SPINUP_TIMEOUT_SEC = 3.5;

        /** TUNE: a feeder paused for this long because the up cell's tags vanished (it may be tipping) (seconds). */
        public static double VISION_LOSS_PAUSE_SEC = 0.15;
        /** VERIFY: refuse to feed until the camera (or the driver) has confirmed which cell is up, when a camera is working. */
        public static boolean REQUIRE_HIVE_CONFIRMATION = true;
        /** TUNE: if standing at the scoring pose this long without ever seeing the HIVE's tags, assume the other cell is up (seconds). */
        public static double HIVE_UNSEEN_FLIP_SEC = 1.0;
        /** TUNE: how many times one button press may flip to the other side because the tags were not seen. 0 = stop at once (safe for first tests); 1 = drive across the HIVE once. */
        public static int MAX_UNSEEN_FLIPS = 0;

        // ---- driver ------------------------------------------------------------------------
        /** TUNE: moving the translation stick beyond this (0-1) cancels the automatic drive. */
        public static double DRIVER_OVERRIDE_STICK = 0.6;
        /** TUNE: ... if held beyond it for this long (seconds). */
        public static double DRIVER_OVERRIDE_SEC = 0.15;
    }

    // =========================================================================================
    // PARK ASSIST (TeleOp: hold Controls.PARK_BUTTON to drive into your own LOADING ZONE and hold; logic in autoshoot/core/ParkAssist)
    // It reuses the AutoShoot planner, wall check, driver cancel and Pedro speed settings, so it has NO speed setting here.
    // =========================================================================================
    public static final class Park {
        private Park() {
        }

        /**
         * TUNE (as {@link Auto#PARK_MIN_OVERLAP_IN}): the assist parks with at least this much of the robot in its LOADING ZONE (in).
         * More than AUTO's 3 in: the Pinpoint drifts and the drive may stop {@link #ARRIVE_IN} short. Wall contact is fine in TeleOp.
         */
        public static double MIN_OVERLAP_IN = 8.0;
        /** TUNE: spacing of the grid of park spots the assist considers (in); smaller = finer choice but a slower plan. */
        public static double GRID_STEP_IN = 1.0;
        /** TUNE: the assist also tries parking at every this many degrees (90 = square to the walls). */
        public static double HEADING_STEP_DEG = 90.0;
        /** TUNE: most park spots wall-checked (nearest first) before the assist says "no safe route"; limits the wait after a press. */
        public static int MAX_ROUTE_CHECKS = 150;
        /** TUNE: the robot counts as arrived when it is this close to its park spot (inches) ... */
        public static double ARRIVE_IN = 2.0;
        /** TUNE: ... and facing within this many degrees of it ... */
        public static double ARRIVE_DEG = 10.0;
        /** TUNE: ... and slower than this (inches per second). The screen then says "Parked". */
        public static double ARRIVE_SPEED_IN_S = 4.0;
    }

    // =========================================================================================
    // VISION (Limelight 3A, AprilTag pipeline, mounted on top facing the REAR with the shooter)
    // =========================================================================================
    public static final class Vision {
        private Vision() {
        }

        /** Which axes the camera-space poses use. The Limelight docs contradict themselves; the diagnostic OpMode shows which is right. */
        public enum CameraSpaceConvention {
            /** x right, y DOWN, z forward out of the lens (the 3D coordinate-systems page, and OpenCV). */
            OPENCV_RIGHT_DOWN_FORWARD,
            /** x forward, y LEFT, z up in every space (the LimelightLib page). */
            NWU_FORWARD_LEFT_UP
        }

        /** VERIFY: how the Limelight reports camera-space positions. Flip if the diagnostic OpMode shows left/right or up/down swapped. */
        public static CameraSpaceConvention CAMERA_SPACE_CONVENTION = CameraSpaceConvention.OPENCV_RIGHT_DOWN_FORWARD;
        /** VERIFY: true if a positive tx means the tag is to the RIGHT of the camera's crosshair (as the docs say). */
        public static boolean TX_POSITIVE_IS_RIGHT = true;
        /** VERIFY: true if a positive ty means the tag is ABOVE the crosshair (the docs disagree with themselves). */
        public static boolean TY_POSITIVE_IS_UP = true;
        /**
         * VERIFY: true if the camera is UPSIDE DOWN, so every left/right and up/down value (tx, ty, 3D) is backwards together.
         * Ships TRUE; confirm with the guide step 41 test (if tx and ty are right, set false). Do NOT flip the two switches above.
         */
        public static boolean CAMERA_RESULTS_ROLLED_180 = true;

        /** MEASURED (team, 2026-11-13): lens position forward of the rotation center (in); negative = behind. */
        public static double CAMERA_FORWARD_IN = -3.655;
        /** MEASURED (team, 2026-11-13): sideways offset of the lens from the center line (in; positive = robot's left). */
        public static double CAMERA_LEFT_IN = 0.0;
        /** MEASURED (team, 2026-11-13): height of the center of the lens above the floor: 14.25 in. */
        public static double CAMERA_HEIGHT_IN = 14.25;
        /** FIXED by the mounting: the camera looks out the back, 180 degrees from the robot's forward direction. */
        public static final double CAMERA_YAW_DEG = 180.0;
        /** MEASURED (team, 2026-11-13): how far the camera is tilted UP from level (deg), about 40, to keep the tag rows in view. */
        public static double CAMERA_PITCH_UP_DEG = 40.0;

        /** FIXED by the setup checklist (docs/START_HERE.md): the AprilTag pipeline is index 0. */
        public static final int PIPELINE_INDEX = 0;
        /** FIXED by the setup checklist: hardware-configuration name of the Limelight. */
        public static final String DEVICE_NAME = "limelight";
        /** TUNE: how often the Control Hub polls the Limelight (1-250 Hz; set before start). */
        public static int POLL_RATE_HZ = 50;
        /** VERIFY: the tag family string the Limelight reports for 36h11 tags. */
        public static String EXPECTED_TAG_FAMILY = "36H11C";
        /** TUNE: during INIT, how often the code asks again until the camera accepts pipeline 0 (s). */
        public static double PIPELINE_RETRY_SEC = 2.0;

        /** TUNE: a result older than this is ignored, in milliseconds. */
        public static double MAX_FRAME_AGE_MS = 250.0;
        /** TUNE: if the camera link is up but no NEW frame has arrived for this long, vision is treated as stalled, in milliseconds. */
        public static double FRAME_STALL_MS = 400.0;
        /**
         * TUNE: a NEW camera picture is told by the camera's timestamp (ts), or the Control Hub's clock if ts is missing.
         * If ts stays the same while capture and targeting times change, it is distrusted after this many in a row (at least 1).
         */
        public static int TS_DISTRUST_AFTER_REPLIES = 3;
        /** TUNE: tags closer than this to the lens are ignored (inches). */
        public static double TAG_MIN_RANGE_IN = 8.0;
        /** TUNE: tags farther than this are ignored; 3.25 in tags are hard to read beyond about 100 in (inches). */
        public static double TAG_MAX_RANGE_IN = 110.0;
        /** TUNE: a tag whose measured height is this far from an UP or DOWN cell's tag row is rejected (inches). */
        public static double TAG_HEIGHT_TOLERANCE_IN = 7.0;
        /** TUNE: UP/DOWN is judged from the left-to-right tag ID order only if the tags are this far apart in the image (deg of tx). */
        public static double ORDER_MIN_TX_SPAN_DEG = 1.0;

        /** TUNE: the HIVE state belief changes only after this many NEW frames in a row agree. */
        public static int HIVE_CONFIRM_FRAMES = 3;
        /** TUNE: ... spread over at least this many seconds. */
        public static double HIVE_CONFIRM_SEC = 0.15;
        /**
         * TUNE: after seeing the up cell's tags for this long, losing all of them means a possible tip (s). Also the AUTO SETTLE TIME:
         * a HIVE counts as tipped only after the camera sees the new up cell for this long: do not launch at a rocking HIVE (G417).
         */
        public static double HIVE_STABLE_SEEN_SEC = 0.5;
        /** TUNE: tags missing this long (s, with the camera link healthy) after a steady sighting count as a suspected tip. */
        public static double HIVE_LOST_SEC = 0.6;

        // ---- using the camera to correct odometry drift ---------------------------------
        /**
         * TUNE: let a sighting of the HIVE's AprilTags correct the odometry position (not the heading) whenever tags are in view.
         * It uses odometry alone when no tags are seen. If the camera is mounted differently from Vision.CAMERA_*, the corrections pull
         * the wrong way: watch "Camera pose fix" on the screen and the Limelight Diagnostic's "IMPLIED robot position" error.
         */
        public static boolean POSE_CORRECTION_ENABLED = true;
        /** TUNE: fraction of the camera's position taken each time (0-1). 1.0 = the pose becomes the camera's position. */
        public static double POSE_CORRECTION_GAIN = 1.0;
        /** TUNE: largest single correction, in inches. */
        public static double POSE_CORRECTION_MAX_STEP_IN = 40.0;
        /** TUNE: a sighting that disagrees with odometry by more than this is assumed to be wrong and ignored, in inches. */
        public static double POSE_CORRECTION_GATE_IN = 20.0;
        /** TUNE: before the first correction of a run the start position may be this far off (in), so the first sighting can fix it. */
        public static double POSE_CORRECTION_FIRST_GATE_IN = 40.0;
        /** TUNE: only correct while the robot is slower than this, in inches per second (the image is a little old). */
        public static double POSE_CORRECTION_MAX_SPEED_IN_S = 12.0;
        /** TUNE: ... and turning slower than this, in degrees per second. */
        public static double POSE_CORRECTION_MAX_OMEGA_DEG_S = 40.0;
        /** TUNE: ... and the image is no older than this, in seconds. */
        public static double POSE_CORRECTION_MAX_FRAME_AGE_SEC = 0.15;
        /** TUNE: at least this many of the cluster's four tags must be seen. */
        public static int POSE_CORRECTION_MIN_TAGS = 2;
        /** TUNE: at least this long between two corrections, in seconds (writing the position costs an I2C transaction). */
        public static double POSE_CORRECTION_MIN_INTERVAL_SEC = 0.15;
    }

    // =========================================================================================
    // POSITIONING: where the robot is on the field (Pinpoint wheels + gyros + every HIVE AprilTag the Limelight sees)
    // =========================================================================================
    public static final class Positioning {
        private Positioning() {
        }

        /** Which gyro turns the odometry heading: AUTO = the Pinpoint, switching to the hub IMU if the two disagree; or one of them only. */
        public enum HeadingSource { AUTO, PINPOINT, HUB_IMU }

        /** TUNE: which gyro the heading follows between camera fixes (see {@link HeadingSource}). */
        public static HeadingSource HEADING_SOURCE = HeadingSource.AUTO;
        /** TUNE: AUTO switches to the hub IMU when the Pinpoint and the IMU disagree by more than this (degrees) within IMU_WINDOW_SEC. */
        public static double IMU_DISAGREE_DEG = 5.0;
        /** TUNE: ... the window (seconds) over which the two gyros are compared. */
        public static double IMU_WINDOW_SEC = 2.0;

        /** TUNE: a start pose saved by the Auto Route Picker is offered to the TeleOp only if it is newer than this (seconds). */
        public static double START_CARRYOVER_MAX_AGE_SEC = 30.0;
        /** TUNE: seconds of odometry kept, so a camera image is matched to where the robot was when the image was taken. */
        public static double HISTORY_SEC = 1.0;

        /** TUNE: camera images are not used while the robot turns faster than this (degrees per second): motion blur. */
        public static double CAMERA_MAX_OMEGA_DEG_S = 90.0;
        /** TUNE: ... or drives faster than this (inches per second). */
        public static double CAMERA_MAX_SPEED_IN_S = 40.0;
        /** TUNE: at least this many tags of ONE cell are needed to measure the heading (the line through them). */
        public static int MIN_TAGS_FOR_HEADING = 2;
        /** TUNE: a cell's tags must fit the field map this well (RMS inches) or the sighting is thrown away. */
        public static double TAG_FIT_MAX_RESIDUAL_IN = 2.0;
        /** TUNE: a camera position more than this far outside the field (inches) is thrown away. */
        public static double FIELD_MARGIN_IN = 6.0;
        /** TUNE: tags farther than this from the camera (horizontal inches) are not used: their 3D position is too noisy. */
        public static double MAX_TAG_RANGE_IN = 110.0;

        /** TUNE: share of each camera heading taken (0-1). Small = smooth. */
        public static double HEADING_FILTER_ALPHA = 0.2;
        /** TUNE: a camera heading more than this far (degrees) from the estimate is an outlier ... */
        public static double HEADING_OUTLIER_DEG = 12.0;
        /** TUNE: ... unless this many images in a row agree on it: then the camera's heading is taken at once (a wrong start heading). */
        public static int HEADING_OUTLIER_FRAMES = 5;
        /** TUNE: share of each camera position taken (0-1). */
        public static double POSITION_FILTER_ALPHA = 0.3;
        /** TUNE: a camera position more than this far (inches) from the estimate is an outlier ... */
        public static double POSITION_OUTLIER_IN = 10.0;
        /** TUNE: ... unless this many images in a row agree on it: then the camera's position is taken at once. */
        public static int POSITION_OUTLIER_FRAMES = 3;
        /** TUNE: the FIRST camera fix (or one replacing a start pose) needs this many images in a row that agree ... */
        public static int FIRST_LOCK_FRAMES = 3;
        /** TUNE: ... within this many inches ... */
        public static double FIRST_LOCK_AGREE_IN = 4.0;
        /** TUNE: ... and this many degrees. */
        public static double FIRST_LOCK_AGREE_DEG = 6.0;

        /** TUNE: a driving route is planned again if the odometry-to-field correction moved any of its points more than this (inches) ... */
        public static double ROUTE_REBUILD_SHIFT_IN = 3.0;
        /** TUNE: ... or turned more than this (degrees). */
        public static double ROUTE_REBUILD_SHIFT_DEG = 3.0;
        /**
         * TUNE: a hold spot or a route's END is turned into odometry again (same route, no new plan) once the correction moved it more
         * than this (inches). Keep it well under Park.ARRIVE_IN and AutoShoot.ALIGN_POS_TOL_IN, or the robot can stop short of its spot.
         * A spot where the camera aligned the robot is never moved.
         */
        public static double TARGET_REBUILD_SHIFT_IN = 0.75;
        /** TUNE: ... or a hold spot's heading turned more than this (degrees). Keep it under AutoShoot.ALIGN_HEADING_TOL_DEG. */
        public static double TARGET_REBUILD_SHIFT_DEG = 1.0;

        /** TUNE: TeleOp auto-aim stands on the arc AutoShoot.PREFERRED_RANGE_IN from the UP cell's opening, within this angle (degrees) each side of its center line. */
        public static double ARC_HALF_ANGLE_DEG = 30.0;
    }

    // =========================================================================================
    // CAMERA-FIRST AIM, MOVE AND TURN (the Limelight steers; the Pinpoint only fills the gaps when no tag is in view)
    // =========================================================================================
    public static final class CameraServo {
        private CameraServo() {
        }

        /** TUNE: use the camera to aim, move and turn in the final alignment (false = old pose-hold alignment). */
        public static boolean ENABLED = true;
        /**
         * TUNE: a controller made from AutoShootController.Config.fromConstants() aims by the camera only (no field map, no start pose;
         * the Pinpoint carries the aim point while no tag is in view). BioBuzzRobot does not use it: it always runs the fused mode
         * (the camera steers when it sees the UP cell, the field pose drives the rest). Autonomous always uses its planned poses.
         */
        public static boolean CAMERA_ONLY = true;
        /** TUNE: how long (s) the Pinpoint may carry the aim point after the last camera frame before auto-aim gives up. */
        public static double GAP_MAX_SEC = 3.0;
        /**
         * TUNE: AUTONOMOUS only (a planned shooting pose exists): the camera may turn the robot at most this far (degrees) from the
         * planned heading. Past it the camera is ignored for that volley and the robot goes back to the planned pose.
         */
        public static double LEASH_TURN_DEG = 15.0;
        /** TUNE: AUTONOMOUS only: ... and it may move at most this far (in) from the planned position. */
        public static double LEASH_MOVE_IN = 6.0;
        /** TUNE: drive power (0-1) per inch of range error. 0.04 means 10 in off gives 0.4. */
        public static double MOVE_KP = 0.04;
        /** TUNE: the smallest drive power outside the dead zone (0-1): below this the robot would not start moving. */
        public static double MOVE_MIN_POWER = 0.12;
        /** TUNE: the largest drive power while aligning (0-1). */
        public static double MOVE_MAX_POWER = 0.45;
        /** TUNE: turn power (0-1) per degree of aim error. 0.02 means 10 degrees off gives 0.2. */
        public static double TURN_KP = 0.02;
        /** TUNE: the smallest turn power outside the dead zone (0-1). */
        public static double TURN_MIN_POWER = 0.10;
        /** TUNE: the largest turn power while aligning (0-1). */
        public static double TURN_MAX_POWER = 0.40;
        /** TUNE: an aim error under this many degrees counts as aimed. Keep below AutoShoot.SHOT_HEADING_TOL_DEG. */
        public static double AIM_DEADBAND_DEG = 1.0;
        /** TUNE: a range error under this many inches counts as in place. */
        public static double RANGE_DEADBAND_IN = 1.0;
        /** TUNE: once stopped, move again only when the error grows past the dead zone times this (stops it twitching at the edge). */
        public static double DEADBAND_EXIT_RATIO = 1.6;
        /** TUNE: the drive power may change at most this much per second (0-1 per second). */
        public static double MOVE_SLEW_PER_SEC = 2.0;
        /** TUNE: the turn power may change at most this much per second (0-1 per second). */
        public static double TURN_SLEW_PER_SEC = 3.0;
        /** TUNE: the camera steers only while its newest frame is no older than this (s); then the Pinpoint holds the pose. */
        public static double MAX_FRAME_AGE_SEC = 0.25;
    }

    // =========================================================================================
    // DRIVER CONTROLS (Xbox-style gamepad 1) AND THE STARTING POSE
    // =========================================================================================
    public static final class Controls {
        private Controls() {
        }

        /** TUNE: hold this to drive to the scoring pose and shoot every stored POLLEN. */
        public static Button SHOOT_BUTTON = Button.DPAD_UP;
        /** TUNE: press this if the HIVE tipped and the robot does not know: it flips which cell it believes is up. */
        public static Button TOGGLE_HIVE_BUTTON = Button.DPAD_DOWN;
        /** TUNE: BioBuzzRobot starts with field-centric drive (the sticks mean field directions, using the odometry heading). */
        public static boolean FIELD_CENTRIC_START = true;
        /** TUNE: press this to switch BioBuzzRobot between field-centric and robot-centric drive (the D-pad: a deliberate press). */
        public static Button FIELD_CENTRIC_TOGGLE_BUTTON = Button.DPAD_RIGHT;
        /**
         * TUNE: field direction the stick pushes toward when held UP, in degrees (RED frame: 0 = +x, 90 = +y = away from the
         * audience wall). BLUE turns it half a turn. Change it if your driver stands somewhere else.
         */
        public static double FIELD_CENTRIC_FORWARD_DEG = 90.0;
        /**
         * TUNE: hold this (Manual.HEADING_RESET_HOLD_SEC) with the robot's FRONT facing AWAY from you. The robot then knows its field
         * heading (FIELD_CENTRIC_FORWARD_DEG, turned half a turn for BLUE); odometry is not changed. It is the only thing a person sets:
         * the position comes from the Limelight (any HIVE tag) and odometry carries it between sightings. The camera wins if it disagrees.
         */
        public static Button HEADING_ZERO_BUTTON = Button.BACK;
        /** TUNE: during INIT, press this to choose the RED alliance. */
        public static Button ALLIANCE_RED_BUTTON = Button.DPAD_LEFT;
        /** TUNE: during INIT, press this to choose the BLUE alliance. */
        public static Button ALLIANCE_BLUE_BUTTON = Button.DPAD_RIGHT;
        /** FIXED (safety): the jam-clearing reverse powers may never be set above this (0 to 1), so a typo cannot make them fast. */
        public static final double UNJAM_MAX_POWER = 0.5;
        /**
         * TUNE: HOLD to take POLLEN in (roller and both corner servos). On the RIGHT bumper so the left hand can drive slowly
         * (left stick + left bumper) while the right hand turns and takes POLLEN in. Shooting (right trigger) and intake never
         * run together, so they share the right hand.
         */
        public static Button INTAKE_BUTTON = Button.RIGHT_BUMPER;
        /** TUNE: HOLD to run the feeder slowly BACKWARD to free a jam (Shooter.FEEDER_REVERSE_POWER). Stops any shooting. */
        public static Button UNJAM_INDEXER_BUTTON = Button.Y;
        /** TUNE: HOLD to run the flywheel BACKWARD to free a jam (Shooter.FLYWHEEL_UNJAM_POWER). Brakes on release; stops any shooting. */
        public static Button UNJAM_SHOOTER_BUTTON = Button.B;
        /** TUNE: HOLD to run the intake ROLLER BACKWARD and push a POLLEN out (INTAKE_REVERSE_POWER). Beats taking POLLEN in. */
        public static Button REVERSE_INTAKE_BUTTON = Button.A;
        /** TUNE: HOLD to run BOTH corner servos ("feelers") BACKWARD (FEELER_REVERSE_POWER). Beats taking POLLEN in. */
        public static Button REVERSE_FEELERS_BUTTON = Button.X;
        /** TUNE: power of the intake roller while REVERSE_INTAKE_BUTTON is held (0 to 1). */
        public static double INTAKE_REVERSE_POWER = 0.5;
        /** TUNE: power of each corner servo while REVERSE_FEELERS_BUTTON is held (0 to 1; 1 = the full speed they pull in at). */
        public static double FEELER_REVERSE_POWER = 0.5;
        /**
         * TUNE: HOLD to park: the robot drives into its own LOADING ZONE (PARK, 5 points) and holds. Needs a trusted pose
         * (odometry and the Limelight give it automatically). Shoot or jam buttons cancel it. Do not hold START with A or B (re-assigns the gamepad).
         */
        public static Button PARK_BUTTON = Button.START;
        /** FIXED: manual buttons that are not settings: none (the shoot trigger). ConstantsCheck uses it to refuse a clash. */
        public static final Button[] FIXED_MANUAL_BUTTONS = {};

        /** TUNE: a trigger counts as pressed beyond this (0-1). */
        public static double TRIGGER_THRESHOLD = 0.3;
        /** TUNE: stick values smaller than this are treated as zero. */
        public static double STICK_DEADBAND = 0.05;
        /** VERIFY: +1 or -1. If pushing the left stick forward drives the robot backward, flip this. */
        public static double MANUAL_FORWARD_SIGN = 1.0;
        /** VERIFY: +1 or -1. If pushing the left stick right strafes left, flip this. */
        public static double MANUAL_STRAFE_SIGN = 1.0;
        /** VERIFY: +1 or -1. If pushing the right stick right turns the robot counter-clockwise, flip this. */
        public static double MANUAL_TURN_SIGN = 1.0;
        /** TUNE: manual drive power multipliers (0-1). */
        public static double MANUAL_DRIVE_SCALE = 1.0;
        public static double MANUAL_TURN_SCALE = 1.0;

        /**
         * VERIFY: the TeleOp's START PLACE choice (D-pad up at INIT; RED; BLUE = half-turn): CENTER of tile C1 (58.924 in from the red
         * wall), FRONT on the audience wall, back toward the HIVE (also the anchor shot spot). Place the robot exactly here.
         */
        public static double DEFAULT_START_X_IN = Field.CENTER_IN - Field.TILE_PITCH_IN / 2.0;
        public static double DEFAULT_START_Y_IN = Robot.FRONT_EXTENT_IN;
        public static double DEFAULT_START_HEADING_DEG = -90.0;
        /** TUNE: a pose saved by an earlier OpMode is only trusted if it is newer than this (seconds). */
        public static double POSE_CARRYOVER_MAX_AGE_SEC = 300.0;

        /** TUNE: driver feedback, in milliseconds. */
        public static int RUMBLE_STARTED_MS = 60;
        public static int RUMBLE_ARRIVED_MS = 100;
        public static int RUMBLE_DONE_BLIPS = 2;
        public static int RUMBLE_FAULT_MS = 500;
        /** TUNE: gamepad light colors for the alliance (red, green, blue, each 0-1). */
        public static double[] RED_LED = {1.0, 0.0, 0.0};
        public static double[] BLUE_LED = {0.0, 0.0, 1.0};
    }

    // =========================================================================================
    // MANUAL TELEOP (aim and shoot by hand): shoot = right trigger (fixed in code), intake = Controls.INTAKE_BUTTON (right bumper). Other buttons are here.
    // Jam-clearing buttons are in Controls; the normal shooting speed is Shooter.MANUAL_TARGET_TPS.
    // =========================================================================================
    public static final class Manual {
        private Manual() {
        }

        /** TUNE: true = Manual TeleOp starts FIELD-CENTRIC (stick up = away from the driver, any heading); false = robot-centric. */
        public static boolean FIELD_CENTRIC_START = true;
        /** TUNE: press this to switch between field-centric and robot-centric drive (the screen says which, and the gamepad rumbles). */
        public static Button DRIVE_MODE_BUTTON = Button.DPAD_RIGHT;
        /** TUNE: HOLD while the robot faces away from the driver to zero the field-centric heading: at match start and after gyro drift. */
        public static Button HEADING_RESET_BUTTON = Button.BACK;
        /** TUNE: how long HEADING_RESET_BUTTON must be held, in seconds, so a brush of the button cannot turn the controls. */
        public static double HEADING_RESET_HOLD_SEC = 0.5;
        /** TUNE: HOLD this to drive and turn slowly, for careful aiming. */
        public static Button SLOW_MODE_BUTTON = Button.LEFT_BUMPER;
        /** TUNE: in slow mode every stick request is multiplied by this (0.1 to 1): 0.35 is about a third of the speed. */
        public static double SLOW_MODE_SCALE = 0.35;
        /** TUNE: press this to make the shooting speed one step faster (on either gamepad). */
        public static Button SPEED_UP_BUTTON = Button.DPAD_UP;
        /** TUNE: press this to make the shooting speed one step slower. */
        public static Button SPEED_DOWN_BUTTON = Button.DPAD_DOWN;
        /** TUNE: press this to go back to the normal shooting speed (Shooter.MANUAL_TARGET_TPS). */
        public static Button SPEED_RESET_BUTTON = Button.DPAD_LEFT;
        /** TUNE: how much one press of the speed buttons changes the shooting speed, in ticks per second. */
        public static double SPEED_STEP_TPS = 25.0;
        /** TUNE: the slowest shooting speed the buttons can set, in ticks per second. */
        public static double SPEED_MIN_TPS = 800.0;
        /** TUNE: the fastest shooting speed the buttons can set, in ticks per second (the flywheel motor tops out near 2800). */
        public static double SPEED_MAX_TPS = 1600.0;
    }

    // =========================================================================================
    // "PINPOINT LIVE" (diagnostics/PinpointLive: shows what the two odometry pods really count, with the motors off)
    // =========================================================================================
    public static final class PinpointLive {
        private PinpointLive() {
        }

        /** FIXED (goBILDA data sheet): encoder ticks per millimeter of the goBILDA 4-BAR odometry pod. */
        public static final double FOUR_BAR_TICKS_PER_MM = 19.89436789;
        /** FIXED (goBILDA data sheet): encoder ticks per millimeter of the goBILDA SWINGARM odometry pod. */
        public static final double SWINGARM_TICKS_PER_MM = 13.26291192;
        /** TUNE: how far the student pushes the robot by hand (in), the same 48 in as the Pedro tuners and tests. */
        public static double PUSH_DISTANCE_IN = 48.0;
    }

    // =========================================================================================
    // RUNNING A ROUTE (the "Auto Route Picker" OpMode and the route runner, autoshoot.run). The route DATA is in Auto above.
    // These numbers say how the robot FOLLOWS a route: INIT menu buttons, when a move is finished, timeouts and intake powers.
    // =========================================================================================
    public static final class Run {
        private Run() {
        }

        // ---- the INIT menu of the Auto Route Picker (gamepad 1) --------------------------------------------

        /** TUNE: during INIT, press this to go to the PREVIOUS route in the list (up the list). */
        public static Button MENU_PREVIOUS_ROUTE_BUTTON = Button.DPAD_UP;
        /** TUNE: during INIT, press this to go to the NEXT route in the list (down the list). */
        public static Button MENU_NEXT_ROUTE_BUTTON = Button.DPAD_DOWN;
        /** TUNE: during INIT, press this to choose the RED alliance (the same button the TeleOp uses). */
        public static Button MENU_RED_BUTTON = Button.DPAD_LEFT;
        /** TUNE: during INIT, press this to choose the BLUE alliance (the same button the TeleOp uses). */
        public static Button MENU_BLUE_BUTTON = Button.DPAD_RIGHT;
        /** TUNE: how many validator findings (ERROR first, then WARN) the INIT screen lists; the rest are only counted. */
        public static int MENU_MAX_ISSUE_LINES = 6;
        /** TUNE: how many names of values still waiting for a measurement (marked ADD) the INIT screen lists; the rest are only counted. */
        public static int MENU_MAX_PLACEHOLDER_NAMES = 5;

        // ---- the clock ----------------------------------------------------------------------------------------

        /** FIXED (manual 10.1, G401): at this time (s since AUTO start) the drive holds and flywheel, feeder and intake stop. */
        public static final double CLOCK_STOP_SEC = Auto.AUTO_DURATION_SEC;

        // ---- when a move is finished and when to give up on it -------------------------------------------------

        /** TUNE: a move counts as arrived when the robot's center is within this many inches of where it was sent. */
        public static double ARRIVE_POS_TOL_IN = 1.5;
        /** TUNE: ... and it is moving slower than this (inches per second): a robot still rolling has not arrived. */
        public static double ARRIVE_SPEED_IN_S = 6.0;
        /** TUNE: a turn on the spot counts as finished when the heading is within this many degrees of the wanted one. */
        public static double TURN_DONE_DEG = 4.0;
        /** TUNE: looser arrival distance (in): still this close to a move's end = arrived after {@link #ARRIVE_LOOSE_STILL_SEC}. */
        public static double ARRIVE_LOOSE_IN = 4.0;
        /** TUNE: how long (seconds) the robot must stand still within {@link #ARRIVE_LOOSE_IN} of the end of a move to count as arrived. */
        public static double ARRIVE_LOOSE_STILL_SEC = 0.6;
        /** TUNE: before a DRIVE leg the robot turns in place to the leg's starting heading; a turn under this (deg) is skipped. */
        public static double PRE_TURN_MIN_DEG = 5.0;
        /** TUNE: a turn on the spot gives up after this many seconds (robot blocked or heading controller not working); it then goes on. */
        public static double TURN_TIMEOUT_SEC = 2.5;
        /** TUNE: a move gives up after (length / this speed, in/s) plus {@code AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC}. */
        public static double MOVE_TIMEOUT_SPEED_IN_S = AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;

        // ---- taking POLLEN ------------------------------------------------------------------------------------

        /** VERIFY: power of the LEFT corner intake servo while the intake is on in AUTO (-1 to 1); same as the TeleOp's left trigger. */
        public static double INTAKE_LEFT_SERVO_POWER = -1.0;
        /** VERIFY: power of the RIGHT corner intake servo while the intake is on in AUTO (-1 to 1); same as the TeleOp's right trigger. */
        public static double INTAKE_RIGHT_SERVO_POWER = 1.0;
        /** TUNE: the straight approach to a FLOWER starts when the robot is within this many inches of its line-up pose. */
        public static double FLOWER_LINEUP_TOL_IN = 1.0;
        /** TUNE: the wiggle starts when the robot is within this many inches of the pose where the wheel is beside the ball. */
        public static double FLOWER_START_TOL_IN = 1.0;

        // ---- shooting -----------------------------------------------------------------------------------------

        /** TUNE: one SHOOT step (drive, wait, aim, volley) gives up after this many seconds, so a stuck volley cannot eat the AUTO. */
        public static double SHOOT_STEP_TIMEOUT_SEC = 12.0;
    }

    // =========================================================================================
    // FIELD AND HIVE (CAD v26-27.2, manual TU09 9.2-9.9; RED frame). Origin: inner red/audience wall corner; +x toward blue,
    // +y away from the audience; heading 0 = +x, counter-clockwise +. BLUE: x -> SIZE_IN - x, y -> SIZE_IN - y, heading + 180.
    // =========================================================================================
    public static final class Field {
        private Field() {
        }

        /** FIXED (CAD v26-27.2): the field is 141.348 in square, wall face to wall face (manual: about 144 in; we trust the CAD). */
        public static final double SIZE_IN = 141.348;
        /** Derived from {@link #SIZE_IN}, not a setting: the field's middle on each axis (in). The HIVE frame is centered on it. */
        public static double CENTER_IN = SIZE_IN / 2.0;

        /** FIXED (CAD + AndyMark): tile pitch (center to center) is 23.5 in, not 24 in; seams at {@code CENTER_IN +/- 23.5, +/- 47.0}. */
        public static final double TILE_PITCH_IN = 23.5;
        /** FIXED (manual 9.2): 6 x 6 tiles. Columns A to F run along x from the red wall, rows 1 to 6 along y from the audience wall. */
        public static final int TILES_PER_SIDE = 6;

        /** FIXED (CAD): the HIVE frame is 49.466 in wide along x. Two cells hang from it, and the red and blue HIVE share it. */
        public static final double HIVE_FRAME_WIDTH_X_IN = 49.466;
        /** FIXED (CAD): the HIVE frame is 38.944 in deep along y, centered on the field center. */
        public static final double HIVE_FRAME_DEPTH_Y_IN = 38.944;

        // ---- the exact solid of the HIVE below the robot's height (official CAD) ----
        // Only the HIVE FRAME is low enough to touch the robot: two foot bars on the floor and four legs leaning inward.
        // Cells (30.65 in or higher) and crossbar (40.95 in) pass over it. Driving the lane between the feet needs a HIVE that cannot tip.

        /** FIXED (CAD): half the distance between the INNER faces of the two foot bars, 22.75 in. A robot can only drive between them. */
        public static final double HIVE_FOOT_BAR_INNER_HALF_GAP_IN = 22.75;
        /** FIXED (CAD): the foot bars are 2.148 in tall. */
        public static final double HIVE_FOOT_BAR_HEIGHT_IN = 2.148;
        /** FIXED (CAD): where the middle of a leg stands on its foot bar, from the HIVE center: 23.811 in along x and 18.561 in along y. */
        public static final double HIVE_LEG_FOOT_HALF_SPAN_X_IN = 23.811;
        /** FIXED (CAD): the y part of that (in). */
        public static final double HIVE_LEG_FOOT_HALF_SPAN_Y_IN = 18.561;
        /** FIXED (CAD): height above the floor where the leg starts, on top of the foot cap (in). */
        public static final double HIVE_LEG_FOOT_Z_IN = 0.533;
        /** FIXED (CAD): how many inches the middle of the leg moves TOWARD the HIVE center along x for every inch it climbs. */
        public static final double HIVE_LEG_LEAN_X_PER_Z = 0.2777;
        /** FIXED (CAD): the same along y (the legs of the two ends converge on the cell axles). */
        public static final double HIVE_LEG_LEAN_Y_PER_Z = 0.4452;
        /** FIXED (CAD): half the width of a leg seen from above, 0.55 in (the tube is 1.19 x 1.00 in, and a leaning tube looks wider). */
        public static final double HIVE_LEG_HALF_WIDTH_IN = 0.55;
        /** FIXED (CAD): lowest cell point (rim of a DOWN cell), 30.652 in high. The solid has no cells: valid only below this. */
        public static final double HIVE_LOWEST_CELL_POINT_IN = 30.652;

        /** FIXED (manual Fig 9-10): distance between the two HIVE axes, 25.5 in; the red axis is half of it left of the field center. */
        public static final double HIVE_AXIS_SPACING_IN = 25.5;
        /** FIXED: x of the red HIVE axis (the center line of its cell openings), 12.75 in left of the field center: 57.924 in. */
        public static final double RED_HIVE_AXIS_X_IN = CENTER_IN - HIVE_AXIS_SPACING_IN / 2.0;
        /** FIXED (CAD): a CELL opening is 20.03 in wide (and 14.03 in tall). */
        public static final double CELL_OPENING_WIDTH_IN = 20.03;
        /** FIXED (CAD): a cell's top-view outline is 21.06 in wide along x (opening plus side walls); used for the spill zone. */
        public static final double CELL_PLAN_WIDTH_X_IN = 21.06;

        /** FIXED (CAD): distance out from the pivot plane (y = CENTER_IN) to the aim point (opening center) of an UP cell, 16.518 in. */
        public static final double UP_CELL_ORIGIN_OUT_IN = 16.518;
        /** FIXED (CAD): height of that aim point above the floor for an UP cell, 58.254 in. */
        public static final double UP_CELL_ORIGIN_Z_IN = 58.254;
        /** FIXED (CAD): distance out from the pivot plane to the middle of the AprilTag row of an UP cell, 13.104 in. */
        public static final double UP_CELL_TAG_ROW_OUT_IN = 13.104;
        /** FIXED (CAD): height of the AprilTag row of an UP cell, 49.791 in. */
        public static final double UP_CELL_TAG_ROW_Z_IN = 49.791;
        /** FIXED (CAD): height of the AprilTag row of a DOWN cell, 35.522 in (used to tell UP from DOWN by tag height). */
        public static final double DOWN_CELL_TAG_ROW_Z_IN = 35.522;
        /** FIXED (CAD): distance out from the pivot plane to the AprilTag row of a DOWN cell, 11.611 in (it swings in as it tips). */
        public static final double DOWN_CELL_TAG_ROW_OUT_IN = 11.611;

        /** FIXED (CAD): the HIVE pivot axle is 43.95 in above the floor, on the pivot plane y = {@link #CENTER_IN}. */
        public static final double HIVE_PIVOT_Z_IN = 43.95;
        /** FIXED (CAD): a tip turns a cell exactly 60 degrees about the pivot axle; the DOWN rows are the UP rows turned by this. */
        public static final double HIVE_TIP_ANGLE_DEG = 60.0;
        /**
         * FIXED (CAD): a cell's base, opening axis and AprilTag sticker are tilted 30 degrees from horizontal.
         * Its tags look 60 degrees below horizontal toward its own side: the camera must be on that side of the sticker to read them.
         */
        public static final double CELL_TILT_DEG = 30.0;
        /** FIXED (FTC SDK AprilTagGameDatabase): the tag row is 7.1874 in behind the front of the cell, along the cell's tilted base. */
        public static final double TAG_ROW_BEHIND_CELL_FRONT_IN = 7.1874;
        /** FIXED (FTC SDK): the cluster origin, the aim point, is 5.622 in inside the cell from the sticker plane, perpendicular to it. */
        public static final double CLUSTER_ORIGIN_ABOVE_STICKER_IN = 5.622;

        /** FIXED (manual 9.9 / SDK): tag centers along the sticker (in), from its centerline, in tag-ID order. */
        public static final double[] TAG_X_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};
        /** FIXED (manual 9.9): tags are 3.25 in square (82.55 mm). */
        public static final double TAG_SIZE_IN = 3.25;
        /** FIXED (manual 9.9): four tags per cell. */
        public static final int TAGS_PER_CLUSTER = 4;

        /** FIXED (manual 9.9): first tag ID of the red cell on the side opposite the audience ("RED SCORING"). */
        public static final int RED_REAR_BASE_TAG_ID = 30;
        /** FIXED (manual 9.9): first tag ID of the red cell on the audience side ("RED AUDIENCE"). */
        public static final int RED_AUDIENCE_BASE_TAG_ID = 34;
        /** FIXED (manual 9.9): first tag ID of the blue cell on the audience side ("BLUE AUDIENCE"). */
        public static final int BLUE_AUDIENCE_BASE_TAG_ID = 38;
        /** FIXED (manual 9.9): first tag ID of the blue cell opposite the audience ("BLUE SCORING"). */
        public static final int BLUE_REAR_BASE_TAG_ID = 42;

        /** FIXED (manual Fig 10-2): at MATCH start the red HIVE's UP cell is on this side. */
        public static final Side RED_UP_SIDE_AT_MATCH_START = Side.AUDIENCE;
        /** FIXED (manual Fig 10-2): at MATCH start the blue HIVE's UP cell is on this side. */
        public static final Side BLUE_UP_SIDE_AT_MATCH_START = Side.REAR;

        /**
         * FIXED (CAD): the four FLOWERS as {x, y} centers of the POLLEN stack (in), RED frame, each 2.634 in from its wall.
         * Order: red (left), rear, blue (right), audience wall. Obstacles for the planner (a robot may touch one only to take POLLEN).
         */
        public static final double[][] FLOWER_CENTERS_IN = {
                {2.634, 47.281}, {47.281, 138.714}, {138.714, 94.067}, {94.067, 2.634}};
        /**
         * FIXED (CAD, the bottom ring): the FLOWER base plate is 4.871 in deep, from its back edge. The POLLEN stack stands in its middle.
         * The plate is what a robot hits; the rings above end at about the same distance.
         */
        public static final double FLOWER_PLATE_DEPTH_IN = 4.871;
        /** FIXED (CAD): the plate's back edge stands 0.162 in off the wall face (a gap the robot cannot enter). */
        public static final double FLOWER_PLATE_GAP_TO_WALL_IN = 0.162;
        /**
         * Derived, not a setting: the plate's FIELD-SIDE edge from the wall, 5.033 in (gap + depth above).
         * Checked as a box from the wall out to here: the robot cannot reach into the gap behind it.
         */
        public static double FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN = FLOWER_PLATE_GAP_TO_WALL_IN + FLOWER_PLATE_DEPTH_IN;
        /** FIXED (CAD): the plate is 5.95 in long along the wall, centered on the FLOWER's center point. */
        public static final double FLOWER_PLATE_ALONG_WALL_IN = 5.95;
        /**
         * FIXED (CAD): the center line of the POLLEN stack is this far out from the wall face (in).
         * The bottom POLLEN (2.8 in across) spans 1.234 to 4.034 in from the wall; the FLOWER centers are on this line.
         */
        public static final double FLOWER_POLLEN_CENTER_FROM_WALL_IN = 2.634;
        /** Derived (the plate): FLOWER keep-out extent measured along the wall, 5.95 in; the TeleOp planner grows it by its own margin. */
        public static double FLOWER_KEEPOUT_ALONG_WALL_IN = FLOWER_PLATE_ALONG_WALL_IN;
        /** Derived (the plate): FLOWER keep-out depth out from the wall, 5.033 in. */
        public static double FLOWER_KEEPOUT_DEPTH_IN = FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;

        // ---- the rest of the FLOWER, from the CAD (what the robot can meet) ----
        // Stack, z in inches: bottom ring 0 to 0.354, supports with the retrieval opening 0.354 to 3.904, middle ring 3.904 to 5.254,
        // green pipes 4.25 to 21.25, top ring 20.254 to 21.404. The robot meets the plate, supports, middle ring, pipes and wall bracket.

        /** FIXED (CAD): the hole of the bottom ring, 3.04 in. The manual disagrees: see the next constant. */
        public static final double FLOWER_BOTTOM_HOLE_CAD_IN = 3.04;
        /** FIXED (manual 9.7, "Bottom Ring ID"): 2.79 in, 0.25 in smaller than the CAD; the two could not be reconciled. */
        public static final double FLOWER_BOTTOM_HOLE_MANUAL_IN = 2.79;
        /**
         * The hole diameter used for ANY clearance decision: the SMALLER of the two figures, 2.79 in (no real ring is measured).
         * What works with 2.79 in works with 3.04 in too.
         */
        public static double FLOWER_BOTTOM_HOLE_PLANNING_IN = FLOWER_BOTTOM_HOLE_CAD_IN < FLOWER_BOTTOM_HOLE_MANUAL_IN
                ? FLOWER_BOTTOM_HOLE_CAD_IN : FLOWER_BOTTOM_HOLE_MANUAL_IN;
        /** FIXED (CAD; manual: about 0.43 in): the bottom ring lip is 0.354 in tall; the POLLEN rolls over it. Size a lift for 0.43 in. */
        public static final double FLOWER_BOTTOM_RING_LIP_CAD_IN = 0.354;
        /** FIXED (CAD): the retrieval opening, between the bottom ring and the middle ring, is 3.55 in tall. */
        public static final double FLOWER_RETRIEVAL_OPENING_HEIGHT_IN = 3.55;
        /** FIXED (CAD): the retrieval opening is 3.58 in deep, from the supports' field-side face to the edge of the ring. */
        public static final double FLOWER_RETRIEVAL_OPENING_DEPTH_IN = 3.58;
        /** FIXED (CAD): the middle ring's hole is at least 3.76 in wide, so a 3.6 in NECTAR passes; the bottom hole keeps NECTAR in. */
        public static final double FLOWER_MIDDLE_RING_HOLE_MIN_IN = 3.76;

        /**
         * FIXED (CAD, the black "Field Bracket" holding the FLOWER): sticks out 1.67 in from the wall, 11.437 to 11.837 in above the tile.
         * A robot part higher than 11.44 in and within 1.67 in of the wall next to a FLOWER can touch it.
         */
        public static final double FLOWER_BRACKET_PROTRUSION_IN = 1.67;
        /** FIXED (CAD): the bracket is 6.67 in long along the wall (the plate is 5.95): it reaches 0.36 in past each end of the plate. */
        public static final double FLOWER_BRACKET_ALONG_WALL_IN = 6.67;
        /** FIXED (CAD): the bottom of the bracket, 11.437 in above the tile. */
        public static final double FLOWER_BRACKET_BOTTOM_Z_IN = 11.437;
        /** FIXED (CAD): the top of the bracket, 11.837 in above the tile. */
        public static final double FLOWER_BRACKET_TOP_Z_IN = 11.837;
    }

    // =========================================================================================
    // ROBOT CHECK ("00 Robot Check": the guided test of every robot part, for people who have never run the robot)
    // The decisions live in autoshoot/core/RobotCheck*.java; the OpMode is diagnostics/RobotCheckOpMode.java.
    // =========================================================================================
    public static final class RobotCheck {
        private RobotCheck() {
        }

        // ---- gamepad 1 buttons (Xbox names) ------------------------------------------------

        /** TUNE: "yes" and "continue": the answer to a question, and the button that starts a step or goes to the next one. */
        public static Button YES_BUTTON = Button.A;
        /** TUNE: "no" and "there is a problem". While a motor is running it also stops the motor at once. */
        public static Button NO_BUTTON = Button.B;
        /** TUNE: skip the step you are on (the safety step can never be skipped). */
        public static Button SKIP_BUTTON = Button.Y;
        /** TUNE: do the part you are on again (spin a wheel again, or repeat a whole step from its result screen). */
        public static Button REPEAT_BUTTON = Button.X;
        /** TUNE: finish the gamepad step early. It must not be one of the buttons that step asks you to press. */
        public static Button GAMEPAD_FINISH_BUTTON = Button.RIGHT_STICK_BUTTON;
        /** TUNE: scroll the summary list up and down when it is longer than the screen. */
        public static Button SCROLL_UP_BUTTON = Button.DPAD_UP;
        public static Button SCROLL_DOWN_BUTTON = Button.DPAD_DOWN;
        /**
         * FIXED (the buttons BioBuzzRobot uses): the buttons the gamepad step asks you to press once (the two triggers are checked too).
         * The yes / no / skip / repeat buttons are in this list too: here they are only tested, they do not act.
         */
        public static final Button[] GAMEPAD_BUTTONS_TO_CHECK = {
                Button.A, Button.B, Button.X, Button.Y,
                Button.DPAD_UP, Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT,
                Button.LEFT_BUMPER, Button.RIGHT_BUMPER, Button.BACK, Button.START};
        /** TUNE: a press is ignored this soon (s) after the screen changes, so a double click cannot skip a screen or start a motor. */
        public static double BUTTON_LOCKOUT_SEC = 0.4;

        // ---- safety limits ---------------------------------------------------------------------------

        /** FIXED: no motor or servo power in this OpMode may exceed this fraction of full power (0 to 1); the logic clamps all commands. */
        public static final double POWER_LIMIT = 0.6;

        // ---- step 1: battery (volts, read from the Control Hub) --------------------------------------

        /** TUNE: this many volts or more is a PASS. A freshly charged 12 volt robot battery reads about 13 volts. */
        public static double BATTERY_PASS_VOLTS = 12.4;
        /** TUNE: below this many volts is a FAIL. Between this and the PASS voltage is a WARN. */
        public static double BATTERY_FAIL_VOLTS = 11.0;

        // ---- step 3: drive wheels ----------------------------------------------------------------------

        /** TUNE: power for each wheel test, as a fraction of full power (0 to 1). Gentle on purpose. */
        public static double DRIVE_TEST_POWER = 0.25;
        /** TUNE: how long each wheel spins, in seconds. */
        public static double DRIVE_TEST_SEC = 0.6;

        // ---- step 4: Pinpoint odometry (distances in inches, angles in degrees) ------------------------

        /** FIXED (a ruler is 12 inches, half a floor tile): how far the student pushes the robot forward, in inches. */
        public static final double PINPOINT_PUSH_DISTANCE_IN = 12.0;
        /** TUNE: the push counts as the right size when the measured forward distance is within this many inches of it. */
        public static double PINPOINT_PUSH_TOLERANCE_IN = 3.0;
        /** TUNE: more sideways drift than this (in) in the forward push is a WARN (crooked push, or a strafe pod that reads too much). */
        public static double PINPOINT_PUSH_SIDEWAYS_MAX_IN = 3.0;
        /** TUNE: the position changed by less than this many inches means "nothing moved" (the Pinpoint or its pods are not working). */
        public static double PINPOINT_NO_MOVEMENT_IN = 1.0;
        /** FIXED: how far the student turns the robot counter-clockwise: a quarter turn, in degrees. */
        public static final double PINPOINT_TURN_DEG = 90.0;
        /** TUNE: the turn counts as a quarter turn when the heading changed by this many degrees either side of it. */
        public static double PINPOINT_TURN_TOLERANCE_DEG = 15.0;
        /** TUNE: the heading changed by less than this many degrees means "the heading did not change". */
        public static double PINPOINT_NO_TURN_DEG = 5.0;
        /** TUNE: position drift (in) during the turn before a WARN (robot slid, or the pod offsets in pedro/Constants.java are wrong). */
        public static double PINPOINT_TURN_DRIFT_WARN_IN = 3.0;

        // ---- step 5: intake (power is a fraction of full power) ---------------------------------------

        /** TUNE: power of the front intake roller motor during its test (0 to 1). */
        public static double INTAKE_MOTOR_POWER = 0.4;
        /** TUNE: power size of each corner servo during its test (0 to 1). */
        public static double INTAKE_SERVO_POWER = 0.5;
        /** FIXED (same sign as Run.INTAKE_LEFT_SERVO_POWER, -1): sign that pulls POLLEN inward. Change both together. */
        public static final double INTAKE_LEFT_SERVO_SIGN = -1.0;
        /** FIXED (same sign as Run.INTAKE_RIGHT_SERVO_POWER, +1): sign that pulls POLLEN inward. Change both together. */
        public static final double INTAKE_RIGHT_SERVO_SIGN = 1.0;
        /** TUNE: how long the roller motor, and then each corner servo, runs, in seconds. */
        public static double INTAKE_RUN_SEC = 1.5;

        // ---- step 6: flywheel (speed in encoder ticks per second; the target is Shooter.MANUAL_TARGET_TPS) --

        /** FIXED: the TeleOp's spin-up timeout (AutoShoot.SPINUP_TIMEOUT_SEC): the flywheel may take this many seconds to reach speed. */
        public static final double FLYWHEEL_TIMEOUT_SEC = AutoShoot.SPINUP_TIMEOUT_SEC;
        /** TUNE: a flywheel that never went faster than this many ticks per second (either way) counts as "not turning at all". */
        public static double FLYWHEEL_NOT_TURNING_TPS = 50.0;

        // ---- step 7: feeder -------------------------------------------------------------------------------

        /** TUNE: power size of the feeder servo during its test (0 to 1). */
        public static double FEEDER_TEST_POWER = 0.3;
        /** TUNE: the feeder runs forward (pushing toward the flywheel) this many seconds... */
        public static double FEEDER_FORWARD_SEC = 1.0;
        /** TUNE: ... and then backward this many seconds. */
        public static double FEEDER_REVERSE_SEC = 0.5;

        // ---- step 8: Limelight camera ---------------------------------------------------------------------

        /** TUNE: how long the camera is watched for new pictures, in seconds. */
        public static double LIMELIGHT_CHECK_SEC = 1.0;
        /** TUNE: at least this many NEW camera pictures must arrive during the check. */
        public static int LIMELIGHT_MIN_NEW_FRAMES = 3;
        /** TUNE: how long the student has to hold a HIVE tag in front of the camera, in seconds. */
        public static double LIMELIGHT_TAG_TIMEOUT_SEC = 20.0;
        /** FIXED (manual 9.9, same as Field): the lowest HIVE AprilTag ID, 30. */
        public static final int HIVE_TAG_ID_MIN = Field.RED_REAR_BASE_TAG_ID;
        /** FIXED (manual 9.9, same as Field): the highest HIVE AprilTag ID, 45 (the last cell's base ID plus its 4 tags). */
        public static final int HIVE_TAG_ID_MAX = Field.BLUE_REAR_BASE_TAG_ID + Field.TAGS_PER_CLUSTER - 1;

        // ---- step 9: gamepad ---------------------------------------------------------------------------------

        /** TUNE: the gamepad step ends by itself after this many seconds, with whatever buttons it has seen. */
        public static double GAMEPAD_TIMEOUT_SEC = 90.0;

        // ---- step 10: summary --------------------------------------------------------------------------------

        /** TUNE: lines of the summary shown at once; with more lines the scroll buttons move the list. */
        public static int SUMMARY_LINES_PER_PAGE = 12;
    }
}
