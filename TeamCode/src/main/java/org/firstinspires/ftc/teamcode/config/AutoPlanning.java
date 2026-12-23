// ADVANCED (ask a mentor): route checker limits, start search, the route runner and route diagram style.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Settings of the autonomous route tools: the route checker and start search (Checker), how the robot follows a route
 * (Run, the Auto Route Picker) and the PC route diagrams (Diagram). Robot-day auto timings are in BioBuzzConstants.Auto.
 */
public final class AutoPlanning {
    private AutoPlanning() {
    }

    /** ROUTE CHECKER (logic.routes): planning margins, keep-outs, start search and shooting standoff. */
    @KineticTunable(label = "Route checker", description = "Auto route planning margins, keep-outs, the legal start search and the shooting standoff.")
    public static final class Checker {
        private Checker() {
        }

        // ---- live on Kinetic ----
        /** TUNE: a route must end this long before the 30 s limit, or WARN (s). */
        @KineticTunable(label = "Route time spare", units = "s", min = 0, max = 30,
                description = "The checker warns if a route ends later than this before the 30 s limit.")
        public static double TIME_SAFETY_MARGIN_SEC = 0.0;
        /** TUNE: HIVE parts below this height are obstacles (in); at least the robot's height. */
        @KineticTunable(label = "HIVE solid height", units = "in", min = 0.01, max = FieldGeometry.HIVE_LOWEST_CELL_POINT_IN - 0.01,
                description = "HIVE parts below this height are obstacles; more treats more of the HIVE as solid.")
        public static double HIVE_SOLID_HEIGHT_IN = 16.1;
        /** TUNE: closest ball exit to aim point distance (in), the near end of SHOT_TABLE. */
        @KineticTunable(label = "Closest shot", units = "in", min = 0.01, max = 144,
                description = "Closest ball exit to aim point distance of a SHOOT; the near end of SHOT_TABLE.")
        public static double SHOOT_STANDOFF_MIN_IN = 33.0;
        /** TUNE: farthest ball exit to aim point distance (in), the far end of SHOT_TABLE. */
        @KineticTunable(label = "Farthest shot", units = "in", min = 0.01, max = 144,
                description = "Farthest ball exit to aim point distance of a SHOOT; the far end of SHOT_TABLE.")
        public static double SHOOT_STANDOFF_MAX_IN = 43.0;
        /** TUNE: distance of the pose drawn for a SHOOT without its own pose (in). */
        @KineticTunable(label = "Drawn shot distance", units = "in", min = 0.01, max = 144,
                description = "Distance drawn for a SHOOT without its own pose.")
        public static double SHOOT_STANDOFF_NOMINAL_IN = 35.0;

        // ---- fixed ----
        /** TUNE: spare POLLEN planned for a cell that holds NECTAR (first tip 3 + 1 = 4); an empty cell gets none (8). */
        public static final int TIP_PLANNING_MARGIN_POLLEN = 1;
        /** TUNE: least slack of a route that waits for the partner's tip (s); WARN below it. */
        public static final double PARTNER_TIP_MIN_SLACK_SEC = 3.0;
        /** TUNE: an INTAKE target this close to a FLOWER or GARDEN belongs to it (in). */
        public static final double INTAKE_TARGET_MATCH_RADIUS_IN = 12.0;
        /** FIXED: coarse sample spacing of the route checker along a leg (in). */
        public static final double PATH_SAMPLE_STEP_IN = 1.0;
        /** FIXED: the same while turning (deg). */
        public static final double TURN_SAMPLE_STEP_DEG = 5.0;
        /** FIXED: how finely a collision is measured once near one (in); numeric precision. */
        public static final double SWEEP_RESOLUTION_IN = 0.001;
        /** FIXED (numeric guard): most halvings of a gap between samples. */
        public static final int SWEEP_MAX_CUTS = 40;
        /** TUNE (G409, G417): clearance on every side of the HIVE frame footprint (in). */
        public static final double HIVE_KEEPOUT_MARGIN_IN = 3.0;
        /** TUNE (G409, G417): clearance beside the HIVE foot bars and legs (in). */
        public static final double HIVE_LANE_MARGIN_IN = 3.0;
        /** TUNE: clearance around a FLOWER plate (in); a collect may bring its front onto that plate's edge. */
        public static final double FLOWER_KEEPOUT_MARGIN_IN = 0.5;
        /** FIXED (AUTO opponent interference): the whole robot stays this far on our side of the center line in every pose (in). */
        public static final double SIDE_LINE_MARGIN_IN = 0.5;

        // ---- legal starts (rule G304: touch an own wall, clear of the HIVE, FLOWERS and LOADING ZONE) ----
        /** TUNE (G304.C): a start this close to a wall counts as touching it (in). */
        public static final double START_WALL_CONTACT_TOLERANCE_IN = 0.75;
        /** TUNE: start search step along each own wall (in). */
        public static final double START_SEARCH_STEP_IN = 0.25;
        /** TUNE: start search heading step (deg); must divide 90. */
        public static final double START_SEARCH_HEADING_STEP_DEG = 5.0;
        /** TUNE: a route must still work with the robot placed this far off by hand (in). */
        public static final double START_PLACEMENT_MARGIN_IN = 1.0;
        /** TUNE: a route must still work with the robot turned this far off by hand (deg). */
        public static final double START_PLACEMENT_MARGIN_DEG = 3.0;
        /** TUNE: most full route checks the start search makes before it gives up. */
        public static final int START_SEARCH_MAX_VALIDATIONS = 3000;
        /** TUNE: route times closer than this are a tie; then the easier start wins (s). */
        public static final double START_SEARCH_TIE_SEC = 0.001;
        /** TUNE: a heading this close to 0, 90, 180 or -90 is called straight (deg). */
        public static final double PLACEMENT_ALIGNED_TOLERANCE_DEG = 1.0;
        /** TUNE: wall overlap forgiven for rounding (in); never clip a wall. */
        public static final double FIELD_BOUNDS_TOLERANCE_IN = 0.1;

        // ---- end of AUTO and shooting ----
        /** TUNE: gap off every wall at the end of AUTO (in): touching a wall loses LEAVE (QA21); the 1.5 in is our own margin. */
        public static final double LEAVE_WALL_MARGIN_IN = 1.5;
        /** TUNE (manual Fig 10-7): a PARK overlapping the zone by less than this is a WARN (in). */
        public static final double PARK_MIN_OVERLAP_IN = 3.0;
        /** TUNE: an INTAKE/SHOOT/PARK pose this far from the robot is a WARN: add a DRIVE (in). */
        public static final double IMPLICIT_MOVE_WARN_IN = 3.0;
        /** TUNE: largest aim error of the robot's back toward the cell before a WARN (deg). */
        public static final double SHOOT_AIM_TOLERANCE_DEG = 15.0;
    }

    /** RUNNING A ROUTE (the Auto Route Picker and logic.run): INIT menu, arrival, time-outs. */
    @KineticTunable(label = "Route runner", description = "How the Auto Route Picker follows a route: arrival, time-outs, the park guard and odometry checks.")
    public static final class Run {
        private Run() {
        }

        // ---- live on Kinetic ----
        /** TUNE: one SHOOT step (drive, wait, aim, volley) gives up after this (s). */
        @KineticTunable(label = "SHOOT step time-out", units = "s", min = 0.01,
                description = "One SHOOT step (drive, wait, aim, volley) gives up after this.")
        public static double SHOOT_STEP_TIMEOUT_SEC = 14.5;

        // ---- fixed ----
        /** TUNE: an auto move has arrived only within this distance (in). */
        public static final double ARRIVE_POS_TOL_IN = 1.5;
        /** TUNE: an auto move has arrived only below this speed (in/s). */
        public static final double ARRIVE_SPEED_IN_S = 6.0;
        /** TUNE: the same for a gentle-stop leg: backing with POLLEN, or M^2's creep (in/s). */
        public static final double ARRIVE_SPEED_GENTLE_IN_S = 3.0;
        /** TUNE: a turn on the spot is done within this heading error (deg). */
        public static final double TURN_DONE_DEG = 4.0;
        /** TUNE: also arrived within this distance (in) after standing still ARRIVE_LOOSE_STILL_SEC (s). */
        public static final double ARRIVE_LOOSE_IN = 4.0;
        /** TUNE: the standing-still time for that (s). */
        public static final double ARRIVE_LOOSE_STILL_SEC = 0.6;
        /** TUNE: a DRIVE followed by a DRIVE is done this close to its end, still moving (in); 0 = always stop. Gentle stops always stop. */
        public static final double PASS_THROUGH_IN = 3.0;
        /** TUNE: only with its heading within this (deg). */
        public static final double PASS_THROUGH_DEG = 15.0;
        /** TUNE: a LINEAR leg finishes its turn by this share of the leg (0-1). The routes are only checked at 1. */
        public static final double LINEAR_TURN_DONE_SHARE = 1.0;
        /** TUNE: a turn in place before a DRIVE leg smaller than this is skipped (deg). */
        public static final double PRE_TURN_MIN_DEG = 5.0;
        /** TUNE: a turn on the spot gives up after this (s) and the route goes on. */
        public static final double TURN_TIMEOUT_SEC = 2.5;
        /** TUNE: a move gives up after length / this speed (in/s) + AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC. */
        public static final double MOVE_TIMEOUT_SPEED_IN_S = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
        /** TUNE: the FLOWER collect spot counts as reached within this distance (in); the seating then puts the robot on it. */
        public static final double FLOWER_LINEUP_TOL_IN = 1.0;
        /** TUNE: at most this long to seat the robot on the FLOWER collect spot (s), then it goes on anyway; 0 = no seating. */
        public static final double FLOWER_SEAT_MAX_SEC = 1.0;
        /** TUNE: a pick-up is lined up within this distance of its straight line in (in); farther than ARRIVE_POS_TOL_IN = no pick-up. */
        public static final double INTAKE_LINEUP_TOL_IN = 1.0;
        /** TUNE: PLANS only: time a tip wait keeps for PARK after a late tip (s). */
        public static final double LATE_VOLLEY_PARK_MARGIN_SEC = 0.0;
        /** TUNE: RUN TIME only: time a late volley or collect keeps for PARK (s); 0.25 would shorten route 1's rear collect. */
        public static final double LATE_VOLLEY_RUN_MARGIN_SEC = 0.2;
        /** TUNE: park guard: when the robot runs late, cut the steps that may be cut and drive on to PARK. false = off. */
        public static final boolean PARK_GUARD_ON = true;
        /** TUNE: park guard: leave for PARK this much earlier (s); 0.3 would cut route 1 even on plan. */
        public static final double PARK_GUARD_MARGIN_SEC = 0.2;
        /** TUNE: park guard: planned times to PARK times this; raise it only if the logs show slower legs. */
        public static final double PARK_GUARD_TIME_FACTOR = 1.0;

        // ---- odometry and camera checks (a dead Pinpoint once made the robot run away) ----
        /** FIXED (safety): cap of START_POSE_TOL_IN (in): more would accept a wrong start pose. */
        public static final double START_POSE_TOL_IN_MAX = 6.0;
        /** FIXED (safety): cap of START_POSE_TOL_DEG (deg). */
        public static final double START_POSE_TOL_DEG_MAX = 15.0;
        /** TUNE: after START the odometry must show the start pose within this (in), or the robot stops. */
        public static final double START_POSE_TOL_IN = 3.0;
        /** TUNE: and within this heading (deg). */
        public static final double START_POSE_TOL_DEG = 5.0;
        /** TUNE: how long the robot holds still for the odometry to show the start pose before it stops (s). */
        public static final double START_POSE_CONFIRM_SEC = 0.5;
        /** FIXED (safety): cap of ODOMETRY_FAULT_LOOPS: a dead Pinpoint once made the robot run away (10 loops = 0.2 s). */
        public static final int ODOMETRY_FAULT_LOOPS_MAX = 10;
        /** TUNE: this many loops in a row without a READY Pinpoint stop the route for good (one bad read is normal). */
        public static final int ODOMETRY_FAULT_LOOPS = 5;
        /** FIXED: a loose cable fails every 2nd or 3rd read, so the last this many loops are watched too. */
        public static final int ODOMETRY_FAULT_WINDOW_LOOPS = 20;
        /** FIXED: this many bad reads in that window stop the route; one in 10 is normal. */
        public static final int ODOMETRY_FAULT_WINDOW_MAX = 6;
        /** FIXED: the route stops once the Pinpoint and hub IMU headings drift this far apart (deg); 0 = off. Only a second gyro sees a drifting Pinpoint. */
        public static final double HEADING_CROSS_CHECK_DEG = 10.0;
        /** FIXED: for this many loops in a row. */
        public static final int HEADING_CROSS_CHECK_LOOPS = 3;
        /** FIXED: a hub IMU jump above this in one loop is an IMU reset: the cross-check turns off (deg). */
        public static final double HEADING_CROSS_CHECK_IMU_JUMP_DEG = 45.0;
        /** FIXED (safety): cap of PLAY_GRACE_SEC (s). */
        public static final double PLAY_GRACE_SEC_MAX = 2.0;
        /** TUNE: at PLAY a camera or Pinpoint that was OK this recently still counts as OK (s). */
        public static final double PLAY_GRACE_SEC = 1.0;
        /** FIXED (safety): cap of PLAY_GYRO_HOLD_SEC (s): longer costs too much of AUTO. */
        public static final double PLAY_GYRO_HOLD_SEC_MAX = 1.0;
        /** TUNE: PLAY pressed while the gyro is still zeroing: the first drive waits up to this long, then goes with a warning (s); 0 = no wait. */
        public static final double PLAY_GYRO_HOLD_SEC = 0.5;
        /** FIXED: no AprilTag odometry reset until the robot was once this far from its start (in): the hand-placed pose is better there. */
        public static final double ODOMETRY_FIX_LEAVE_START_IN = 12.0;

        // ---- Pinpoint gyro zero check in INIT (a gyro zeroed while the robot moved turns the robot in place for the whole AUTO) ----
        /** FIXED: INIT gyro zero: still = both pod counts stay within this many ticks (8 = 0.4 mm). */
        public static final int GYRO_STILL_TICKS = 8;
        /** FIXED: INIT gyro zero: zeroed after this long still; the drift is then measured over the same time (s). */
        public static final double GYRO_STILL_SEC = 1.0;
        /** FIXED: more heading drift while still is a bad zero, so it is zeroed again (deg/s). */
        public static final double GYRO_DRIFT_MAX_DEG_S = 0.3;
        /** FIXED: this many drifting zeros in a row: REFUSED (shaking robot or faulty gyro). */
        public static final int GYRO_ZERO_ATTEMPTS_MAX = 3;
    }

    /** ROUTE DIAGRAMS (logic.render; SVG top view, audience at the bottom; PC only). */
    @KineticTunable(label = "Route diagrams", description = "Style of the PC route diagrams (SVG top view, audience at the bottom); not used on the robot.")
    public static final class Diagram {
        private Diagram() {
        }

        /** TUNE: SVG width and height (px). */
        public static final double RENDER_CANVAS_PX = 900.0;
        /** TUNE: pixels per field inch (px/in). */
        public static final double RENDER_FIELD_SCALE_PX_PER_IN = 4.6;
        /** TUNE: SVG top to the rear wall (px). */
        public static final double RENDER_FIELD_TOP_PX = 64.0;
        /** TUNE: how much of the ALLIANCE AREA is drawn outside the wall (in). */
        public static final double RENDER_ALLIANCE_AREA_SHOWN_IN = 20.0;
        /** TUNE: route ink of red routes. */
        public static final String RENDER_INK_RED = "#c62828";
        /** TUNE: route ink of blue routes. */
        public static final String RENDER_INK_BLUE = "#1565c0";
        /** TUNE: color of the robot outline's FRONT (intake) end. */
        public static final String RENDER_FRONT_COLOR = "#2e7d32";
        /** TUNE: color of its BACK (shooter) end. */
        public static final String RENDER_BACK_COLOR = "#ef6c00";
        /** TUNE: light tiles. */
        public static final String RENDER_TILE_LIGHT = "#f3f1ea";
        /** TUNE: dark tiles. */
        public static final String RENDER_TILE_DARK = "#e0ddd2";
        /** TUNE: page background. */
        public static final String RENDER_BACKGROUND = "#ffffff";
        /** TUNE: label text. */
        public static final String RENDER_TEXT_COLOR = "#222222";
        /** TUNE: base label font size (px). */
        public static final double RENDER_FONT_PX = 11.0;
        /** TUNE: average glyph width (share of the font size), to keep labels apart. */
        public static final double RENDER_LABEL_CHAR_WIDTH_EM = 0.58;
        /** TUNE: radius of the numbered step circles (px). */
        public static final double RENDER_BADGE_RADIUS_PX = 8.5;
        /** TUNE: radius of the dot at the center of rotation (px). */
        public static final double RENDER_POSE_MARK_RADIUS_PX = 3.4;
        /** TUNE: radius of the dashed ring around a floor INTAKE target (in). */
        public static final double RENDER_INTAKE_RING_FLOOR_IN = 5.0;
        /** TUNE: around a FLOWER (in). */
        public static final double RENDER_INTAKE_RING_FLOWER_IN = 7.5;
        /** TUNE: around a GARDEN (in). */
        public static final double RENDER_INTAKE_RING_GARDEN_IN = 7.0;
        /** TUNE: route findings listed under a diagram; the rest are counted. */
        public static final int RENDER_MAX_ISSUE_LINES = 5;
        /** TUNE: gap between the field labels and the legend (px). */
        public static final double RENDER_LEGEND_GAP_PX = 56.0;
        /** TUNE: thickness of the legal-start strips along the walls (in). */
        public static final double RENDER_START_BAND_THICKNESS_IN = 2.5;
        /** TUNE: tint of those strips (0-1). */
        public static final double RENDER_START_BAND_OPACITY = 0.35;
        /** TUNE: the programmer gallery (tools/render-autos.sh --debug) shows those strips; the print gallery never does. */
        public static final boolean RENDER_GALLERY_SHOWS_START_BANDS = true;
    }
}
