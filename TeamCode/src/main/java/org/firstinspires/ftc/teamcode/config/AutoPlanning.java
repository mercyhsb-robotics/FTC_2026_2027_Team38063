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

        /** TUNE: spare POLLEN planned beyond the minimum for a cell that holds NECTAR (first tip 3 + 1 = 4); an empty cell gets none (8). */
        @KineticTunable(min = 0, description = "Spare POLLEN planned beyond the minimum for a cell holding NECTAR; raising it plans more balls before each tip.")
        public static int TIP_PLANNING_MARGIN_POLLEN = 1;
        /** TUNE: least slack of a route that waits for the partner's tip (s); WARN below it. */
        @KineticTunable(units = "s", description = "Least slack a route that waits for the partner's tip must keep, or the checker warns; raising it demands more spare time.")
        public static double PARTNER_TIP_MIN_SLACK_SEC = 3.0;
        /** TUNE: an INTAKE target this close to a FLOWER or GARDEN belongs to it (in). */
        @KineticTunable(units = "in", description = "An INTAKE target this close to a FLOWER or GARDEN belongs to it; raising it matches targets from farther away.")
        public static double INTAKE_TARGET_MATCH_RADIUS_IN = 12.0;
        /** TUNE: a route must end this long before the 30 s limit, or WARN (s). 0 (2026-12-16, was 2): plan the full 30 s, the sims check it. */
        @KineticTunable(units = "s", description = "A route must end this long before the 30 s limit or the checker warns; raising it demands shorter routes.")
        public static double TIME_SAFETY_MARGIN_SEC = 0.0;
        /** FIXED: coarse sample spacing of the route checker along a leg (in) and while turning (deg). */
        public static final double PATH_SAMPLE_STEP_IN = 1.0;
        public static final double TURN_SAMPLE_STEP_DEG = 5.0;
        /** FIXED: how finely a collision is measured once near one (in); numeric precision. */
        public static final double SWEEP_RESOLUTION_IN = 0.001;
        /** FIXED (numeric guard): most halvings of a gap between samples. */
        public static final int SWEEP_MAX_CUTS = 40;
        /** TUNE (G409, G417): clearance on every side of the HIVE frame footprint (in). */
        @KineticTunable(units = "in", description = "Route checker clearance on every side of the HIVE frame footprint; raising it keeps auto routes farther from the HIVE.")
        public static double HIVE_KEEPOUT_MARGIN_IN = 3.0;
        /**
         * TUNE: HIVE parts below this height are obstacles (in); robot height + 1, below HIVE_LOWEST_CELL_POINT_IN.
         * Kinetic min 0.01: the INIT check wants at least the robot and camera height, and the camera height is at least 0.01.
         */
        @KineticTunable(units = "in", min = 0.01, max = FieldGeometry.HIVE_LOWEST_CELL_POINT_IN - 0.01, description = "HIVE parts below this height are obstacles for the route checker; raising it treats more of the HIVE as solid.")
        public static double HIVE_SOLID_HEIGHT_IN = 16.1;
        /** TUNE (G409, G417): clearance beside the HIVE foot bars and legs (in). */
        @KineticTunable(units = "in", description = "Route checker clearance beside the HIVE foot bars and legs; raising it keeps routes farther from them.")
        public static double HIVE_LANE_MARGIN_IN = 3.0;
        /** TUNE: clearance around a FLOWER plate for the robot (in); a collect may bring its front onto the plate edge of that FLOWER. */
        @KineticTunable(units = "in", description = "Route checker clearance around a FLOWER plate; raising it keeps auto routes farther from the FLOWERS.")
        public static double FLOWER_KEEPOUT_MARGIN_IN = 0.5;
        /**
         * FIXED (AUTO opponent interference): the whole robot stays this far on our side of the center line (in) at every pose
         * of every move. Columns A-C are red, D-F blue in AUTO. Final, so Kinetic can never make a route fail at INIT.
         */
        public static final double SIDE_LINE_MARGIN_IN = 0.5;

        // ---- legal starts (rule G304: touch an own wall, clear of the HIVE, FLOWERS and LOADING ZONE) ----
        /** TUNE (G304.C): a start this close to a wall counts as touching it (in). */
        @KineticTunable(units = "in", description = "A start this close to a wall counts as touching it (G304.C); raising it accepts starts farther off the wall.")
        public static double START_WALL_CONTACT_TOLERANCE_IN = 0.75;
        /** TUNE: start search step along each own wall (in). */
        @KineticTunable(units = "in", min = 0.01, description = "Start search step along each own wall; raising it searches faster but tries fewer start spots.")
        public static double START_SEARCH_STEP_IN = 0.25;
        /** TUNE: start search heading step (deg); must divide 90. */
        @KineticTunable(units = "deg", min = 0.01, max = 90, description = "Start search heading step, which must divide 90; raising it searches faster but tries fewer start headings.")
        public static double START_SEARCH_HEADING_STEP_DEG = 5.0;
        /** TUNE: a route must still work with the robot placed this far off by hand (in, deg). */
        @KineticTunable(units = "in", min = 0, description = "A route must still work with the robot placed this far off by hand; raising it demands more forgiving routes.")
        public static double START_PLACEMENT_MARGIN_IN = 1.0;
        @KineticTunable(units = "deg", min = 0, description = "A route must still work with the robot set this far off its start heading; raising it demands more forgiving turns.")
        public static double START_PLACEMENT_MARGIN_DEG = 3.0;
        /** TUNE: most full route checks the start search makes before it gives up. */
        @KineticTunable(min = 1, description = "Most full route checks the start search makes before it gives up; raising it searches longer for a working start.")
        public static int START_SEARCH_MAX_VALIDATIONS = 3000;
        /** TUNE: route times closer than this are a tie; then the easier start wins (s). */
        @KineticTunable(units = "s", min = 0, description = "Route times closer than this count as a tie, and then the easier start wins; raising it prefers easy starts more often.")
        public static double START_SEARCH_TIE_SEC = 0.001;
        /** TUNE: a heading this close to 0, 90, 180 or -90 is called straight (deg). */
        @KineticTunable(units = "deg", min = 0, max = 44.99, description = "A heading this close to 0, 90, 180 or -90 is called straight; raising it calls more start headings straight.")
        public static double PLACEMENT_ALIGNED_TOLERANCE_DEG = 1.0;
        /** TUNE: wall overlap forgiven for rounding (in); never clip a wall. */
        @KineticTunable(units = "in", description = "Wall overlap the route checker forgives for rounding; raising it accepts routes that clip the walls more.")
        public static double FIELD_BOUNDS_TOLERANCE_IN = 0.1;

        // ---- end of AUTO and shooting ----
        /** TUNE: our safety gap off every wall at the end of AUTO (in). QA21: touching any wall loses LEAVE; 1.5 in is our margin, not a rule value. */
        @KineticTunable(units = "in", description = "Our gap off every wall at the end of AUTO, since touching a wall loses LEAVE; raising it ends routes farther from walls.")
        public static double LEAVE_WALL_MARGIN_IN = 1.5;
        /** TUNE (manual Fig 10-7): a PARK overlapping the zone by less than this is a WARN (in). */
        @KineticTunable(units = "in", min = 0.01, description = "A PARK overlapping the zone by less than this is a checker warning; raising it demands deeper parks.")
        public static double PARK_MIN_OVERLAP_IN = 3.0;
        /** TUNE: an INTAKE/SHOOT/PARK pose this far from the robot is a WARN: add a DRIVE (in). */
        @KineticTunable(units = "in", description = "An INTAKE, SHOOT or PARK pose this far from the robot is a warning to add a DRIVE; raising it warns less often.")
        public static double IMPLICIT_MOVE_WARN_IN = 3.0;
        /** TUNE (user, 2026-12-16): closest and farthest ball exit to aim point distance (in), the SHOT_TABLE ends (33 and 43 in). */
        @KineticTunable(units = "in", description = "Closest ball exit to aim point distance a SHOOT may use, the near end of SHOT_TABLE; raising it forbids closer shots.")
        public static double SHOOT_STANDOFF_MIN_IN = 33.0;
        @KineticTunable(units = "in", description = "Farthest ball exit to aim point distance a SHOOT may use, the far end of SHOT_TABLE; raising it allows farther shots.")
        public static double SHOOT_STANDOFF_MAX_IN = 43.0;
        /** TUNE: standoff of the pose drawn for a SHOOT without its own pose (in). 35 (2026-12-16, was 34): inside the 34.5-41.5 in range band. */
        @KineticTunable(units = "in", description = "Standoff of the pose drawn for a SHOOT without its own pose; raising it draws that pose farther from the cell.")
        public static double SHOOT_STANDOFF_NOMINAL_IN = 35.0;
        /** TUNE: largest aim error of the robot's back toward the cell before a WARN (deg). */
        @KineticTunable(units = "deg", description = "Largest aim error of the robot's back toward the cell before the checker warns; raising it accepts rougher aims.")
        public static double SHOOT_AIM_TOLERANCE_DEG = 15.0;
    }

    /** RUNNING A ROUTE (the Auto Route Picker and logic.run): INIT menu, arrival, time-outs. */
    @KineticTunable(label = "Route runner", description = "How the Auto Route Picker follows a route: arrival, time-outs, the park guard and odometry checks.")
    public static final class Run {
        private Run() {
        }

        /** TUNE: an auto move has arrived within this distance (in) and below this speed (in/s). */
        @KineticTunable(units = "in", min = 0.01, description = "An auto move has arrived within this distance of its end; raising it finishes moves sooner but less precisely.")
        public static double ARRIVE_POS_TOL_IN = 1.5;
        @KineticTunable(units = "in/s", min = 0.01, description = "An auto move has arrived only below this speed; raising it finishes moves while the robot still rolls.")
        public static double ARRIVE_SPEED_IN_S = 6.0;
        /** TUNE: a gentle-stop leg (backing with POLLEN held, or M^2's creep to its hold) has arrived only below this speed (in/s). */
        @KineticTunable(units = "in/s", min = 0.01, description = "A gentle-stop leg (backing with POLLEN held) has arrived only below this speed; raising it stops less gently.")
        public static double ARRIVE_SPEED_GENTLE_IN_S = 3.0;
        /** TUNE: a turn on the spot is done within this heading error (deg). */
        @KineticTunable(units = "deg", min = 0.01, description = "A turn on the spot is done within this heading error; raising it ends turns sooner with a rougher heading.")
        public static double TURN_DONE_DEG = 4.0;
        /** TUNE: also arrived within this distance (in) after standing still ARRIVE_LOOSE_STILL_SEC (s). */
        @KineticTunable(units = "in", min = 0.01, description = "A move also counts as arrived within this distance after standing still ARRIVE_LOOSE_STILL_SEC; raising it accepts more.")
        public static double ARRIVE_LOOSE_IN = 4.0;
        @KineticTunable(units = "s", min = 0.01, description = "Standing-still time after which the loose arrival distance applies; raising it waits longer before accepting it.")
        public static double ARRIVE_LOOSE_STILL_SEC = 0.6;
        /**
         * TUNE: a DRIVE leg followed by another DRIVE counts as done this close to its end (in), still moving, if its heading is within
         * PASS_THROUGH_DEG: the robot flows into the next leg instead of stopping and settling (2026-12-16). 0 = always stop. A gentle
         * stop (backing with POLLEN held) always stops.
         */
        @KineticTunable(units = "in", min = 0, max = 8, description = "A DRIVE leg followed by another DRIVE is done this close to its end, still moving (0 = stop); raising it flows on earlier.")
        public static double PASS_THROUGH_IN = 3.0;
        @KineticTunable(units = "deg", min = 1, max = 45, description = "A pass-through is allowed only if the leg's heading is within this; raising it lets more legs flow on without stopping.")
        public static double PASS_THROUGH_DEG = 15.0;
        /**
         * TUNE: a LINEAR-heading DRIVE leg finishes its turn by this share (0-1) of the leg, then drives on square. 1 = turn over the
         * whole leg. 0.65 tried 2026-12-16: no time saved in the simulation and the checker found new wall/FLOWER hits on routes 1, 2, 4
         * and 5, so 1. The routes are only checked at 1.
         */
        @KineticTunable(min = 0.3, max = 1, description = "Share of a LINEAR-heading DRIVE leg by which its turn finishes (1 = whole leg); routes are only checked at 1.")
        public static double LINEAR_TURN_DONE_SHARE = 1.0;
        /** TUNE: a turn in place before a DRIVE leg smaller than this is skipped (deg). */
        @KineticTunable(units = "deg", min = 0.01, description = "A turn in place before a DRIVE leg smaller than this is skipped; raising it skips more small turns.")
        public static double PRE_TURN_MIN_DEG = 5.0;
        /** TUNE: a turn on the spot gives up after this (s) and the route goes on. */
        @KineticTunable(units = "s", min = 0.01, description = "A turn on the spot gives up after this and the route goes on; raising it waits longer for a stuck turn.")
        public static double TURN_TIMEOUT_SEC = 2.5;
        /**
         * TUNE: a move gives up after length / this speed (in/s) + AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC.
         * Starts as AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S; a Kinetic change of that one does not reach this one.
         */
        @KineticTunable(units = "in/s", min = 0.01, description = "A move gives up after its length divided by this speed plus a fixed extra; raising it gives each move less time.")
        public static double MOVE_TIMEOUT_SPEED_IN_S = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
        /** TUNE: the FLOWER collect spot counts as reached within this distance (in); the seating then puts the robot on it. */
        @KineticTunable(units = "in", min = 0.01, description = "The FLOWER collect spot counts as reached within this distance before seating; raising it starts seating sooner.")
        public static double FLOWER_LINEUP_TOL_IN = 1.0;
        /**
         * TUNE: after the move to the FLOWER collect spot, at most this long (s) to seat the robot on it with slow robot power, within
         * Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN, before the shovel goes out. Then it goes on anyway. 0 = no seating.
         */
        @KineticTunable(units = "s", min = 0, max = 3, description = "Most time spent seating on the FLOWER collect spot before the shovel goes out (0 = none); raising it seats longer.")
        public static double FLOWER_SEAT_MAX_SEC = 1.0;
        /** TUNE: GARDEN or floor pick-up: lined up within this distance (in) of the straight line in. Up to ARRIVE_POS_TOL_IN off it drives in on a parallel line; farther, no pick-up. */
        public static final double INTAKE_LINEUP_TOL_IN = 1.0;
        /** TUNE: one SHOOT step (drive, wait, aim, volley) gives up after this (s). 14.5 (2026-12-07, was 12.5): longer spin-up and volley. */
        @KineticTunable(units = "s", min = 0.01, description = "One SHOOT step (drive, wait, aim, volley) gives up after this; raising it allows slower volleys before moving on.")
        public static double SHOOT_STEP_TIMEOUT_SEC = 14.5;
        /**
         * TUNE: PLANS only: time (s) the switch and give-up times of a tip wait keep for PARK after a late tip (PartnerTipRoutes,
         * RouteAnalysis). The runner's own spare is LATE_VOLLEY_RUN_MARGIN_SEC.
         */
        @KineticTunable(units = "s", min = 0, max = 2, description = "Plans only: time the tip-wait switch and give-up times keep for PARK after a late tip; raising it plans earlier exits.")
        public static double LATE_VOLLEY_PARK_MARGIN_SEC = 0.0;     // 0 (2026-12-16, was 0.3): plan the full 30 s
        /**
         * TUNE: RUN TIME only: time (s) kept for PARK by the late checks: a volley cut for time ends this much earlier, a FLOWER collect
         * or GARDEN pick-up that does not fit with it is shortened or skipped. Plans stay on the full 30 s. 0.2 (user, 2026-12-17): the
         * largest step of 0.05 s that changes no on-plan simulated run (0.25 shortens route 1's rear FLOWER collect, LEFT park).
         */
        @KineticTunable(units = "s", min = 0, max = 2, description = "Run time only: time the late checks keep for PARK; raising it cuts or skips late volleys and collects sooner.")
        public static double LATE_VOLLEY_RUN_MARGIN_SEC = 0.2;
        /** TUNE: park guard: when the robot runs late, cut the steps that may be cut and drive on to PARK. false = off. */
        @KineticTunable(description = "Park guard: when the robot runs late, cut the steps that may be cut and drive on to PARK; turn off to never cut.")
        public static boolean PARK_GUARD_ON = true;
        /**
         * TUNE: park guard: leave for PARK this much earlier (s), a run-time spare (plans stay on the full 30 s). 0.2 (user, 2026-12-17):
         * on-plan simulated runs are never cut (0.3 fires the guard on route 1, LEFT park).
         */
        @KineticTunable(units = "s", min = 0, max = 2, description = "Park guard leaves for PARK this much earlier than planned; raising it fires the guard sooner and cuts more.")
        public static double PARK_GUARD_MARGIN_SEC = 0.2;
        /** TUNE: park guard: the planned driving and step times to PARK times this (a wait until a clock time is not). 1 = the plan's model; raise it only if logs show slower legs. */
        @KineticTunable(min = 1, max = 2, description = "Park guard multiplies the planned driving and step times to PARK by this; raise it only if logs show slower legs.")
        public static double PARK_GUARD_TIME_FACTOR = 1.0;

        // ---- odometry and camera checks (a dead Pinpoint once made the robot run away) ----
        /** Fixed safety caps (not tunable): a bigger start pose tolerance would accept a wrong pose (in, deg). */
        public static final double START_POSE_TOL_IN_MAX = 6.0;
        public static final double START_POSE_TOL_DEG_MAX = 15.0;
        /** TUNE: after START the odometry must show the start pose within this (in, deg), or the robot stops. */
        @KineticTunable(units = "in", min = 0.01, max = START_POSE_TOL_IN_MAX, description = "After START the odometry must show the start position within this or the robot stops; raising it accepts more error.")
        public static double START_POSE_TOL_IN = 3.0;
        @KineticTunable(units = "deg", min = 0.01, max = START_POSE_TOL_DEG_MAX, description = "After START the odometry heading must match the start within this or the robot stops; raising it accepts more error.")
        public static double START_POSE_TOL_DEG = 5.0;
        /** TUNE: how long the robot holds still for the odometry to show the start pose before it stops (s). */
        @KineticTunable(units = "s", min = 0.01, description = "How long the robot holds still for the odometry to show the start pose before it stops; raising it waits longer.")
        public static double START_POSE_CONFIRM_SEC = 0.5;
        /** Fixed safety cap (not tunable): more bad loops would let a dead Pinpoint drive the robot longer (10 loops is about 0.2 s). */
        public static final int ODOMETRY_FAULT_LOOPS_MAX = 10;
        /** TUNE: after this many loops in a row without a READY Pinpoint the route stops for good, zero drive power (one bad read is normal). */
        @KineticTunable(units = "loops", min = 1, max = ODOMETRY_FAULT_LOOPS_MAX, description = "Loops in a row without a READY Pinpoint before the route stops for good; raising it tolerates longer dropouts.")
        public static int ODOMETRY_FAULT_LOOPS = 5;
        /**
         * Fixed: also stop once this many of the last ODOMETRY_FAULT_WINDOW_LOOPS loops were not READY. A loose cable that fails
         * every 2nd or 3rd read never makes 5 in a row, but each bad read can jerk the robot toward heading 0 (2026-12-13 auto-spin
         * notes). 6 of 20 still lets the normal one bad read in 10 go on.
         */
        public static final int ODOMETRY_FAULT_WINDOW_LOOPS = 20;
        public static final int ODOMETRY_FAULT_WINDOW_MAX = 6;
        /**
         * Fixed: the route stops (zero power) once the Pinpoint heading and the Control Hub IMU heading have changed by more than this
         * (deg) apart since the start, for HEADING_CROSS_CHECK_LOOPS loops in a row. 0 = off. A drifting Pinpoint gyro turns the robot
         * in place while its own reading looks still; only a second gyro sees it.
         */
        public static final double HEADING_CROSS_CHECK_DEG = 10.0;
        public static final int HEADING_CROSS_CHECK_LOOPS = 3;
        /** Fixed: a hub IMU reading that jumps more than this in one loop (deg) is a hub IMU reset: the cross-check turns off. */
        public static final double HEADING_CROSS_CHECK_IMU_JUMP_DEG = 45.0;
        /** Fixed safety cap (not tunable): a longer grace would accept a camera or Pinpoint that failed long before PLAY (s). */
        public static final double PLAY_GRACE_SEC_MAX = 2.0;
        /** TUNE: at PLAY a camera or Pinpoint that was OK this recently still counts as OK (s); one bad read must not refuse the route. */
        @KineticTunable(units = "s", min = 0, max = PLAY_GRACE_SEC_MAX, description = "At PLAY a camera or Pinpoint that was OK this recently still counts as OK; raising it forgives older failures.")
        public static double PLAY_GRACE_SEC = 1.0;
        /** Fixed safety cap (not tunable): a longer hold at PLAY would cost too much of AUTO's 30 s (s). */
        public static final double PLAY_GYRO_HOLD_SEC_MAX = 1.0;
        /**
         * TUNE (ADD 2026-12-18, field log 12-18 12:27:45 and 12:28:10: PLAY 1.1 s and 0.8 s after INIT, the gyro still zeroing): at PLAY
         * with the gyro not "Gyro: OK" the first drive waits up to this long (s) for the zero to finish; a still robot that still needs its
         * zero gets it at once. Then the route goes anyway, with a warning; a zero still settling then is waited out (0.4 s at most: driving
         * during the calibration spoils it). 0 = no wait (the warning stays).
         */
        @KineticTunable(units = "s", min = 0, max = PLAY_GYRO_HOLD_SEC_MAX, description = "At PLAY with the gyro not OK, the first drive waits up to this for its zero (0 = no wait); raising it waits longer.")
        public static double PLAY_GYRO_HOLD_SEC = 0.5;
        /**
         * FIXED (user, 2026-12-17): no AprilTag odometry reset until the robot has once been this far from its start pose (in). Near the
         * start the odometry is the hand-placed start pose: a camera reset there only adds error (M^2's hold is 0.5 in off the center line).
         */
        public static final double ODOMETRY_FIX_LEAVE_START_IN = 12.0;

        // ---- Pinpoint gyro zero check in INIT (a gyro zeroed while the robot moved turns the robot in place for the whole AUTO) ----
        /** Fixed: the robot counts as still while both pod counts stay within this many ticks (8 ticks = 0.4 mm on 4-bar pods). */
        public static final int GYRO_STILL_TICKS = 8;
        /** Fixed: after this long still (s) the Pinpoint gyro is zeroed again; its drift is then measured over the same time. */
        public static final double GYRO_STILL_SEC = 1.0;
        /** Fixed: heading drift while still above this (deg/s) means a bad gyro zero, so it is zeroed again. */
        public static final double GYRO_DRIFT_MAX_DEG_S = 0.3;
        /** Fixed: this many zeros in a row that all drift: REFUSED (the robot is shaking, or the gyro is faulty). */
        public static final int GYRO_ZERO_ATTEMPTS_MAX = 3;
    }

    /** ROUTE DIAGRAMS (logic.render; SVG top view, audience at the bottom; PC only). */
    @KineticTunable(label = "Route diagrams", description = "Style of the PC route diagrams (SVG top view, audience at the bottom); not used on the robot.")
    public static final class Diagram {
        private Diagram() {
        }

        /** TUNE: SVG width and height (px). */
        @KineticTunable(units = "px", description = "Width and height of the route diagram SVG; raising it draws bigger diagrams.")
        public static double RENDER_CANVAS_PX = 900.0;
        /** TUNE: pixels per field inch (px/in). */
        @KineticTunable(units = "px/in", description = "Pixels per field inch in the route diagrams; raising it draws the field larger on the canvas.")
        public static double RENDER_FIELD_SCALE_PX_PER_IN = 4.6;
        /** TUNE: SVG top to the rear wall (px). */
        @KineticTunable(units = "px", description = "Space from the SVG top to the rear wall; raising it moves the field down the canvas.")
        public static double RENDER_FIELD_TOP_PX = 64.0;
        /** TUNE: how much of the ALLIANCE AREA is drawn outside the wall (in). */
        @KineticTunable(units = "in", description = "How much of the ALLIANCE AREA is drawn outside the wall; raising it shows more of it.")
        public static double RENDER_ALLIANCE_AREA_SHOWN_IN = 20.0;
        /** TUNE: route ink per alliance. */
        @KineticTunable(description = "Route ink color of red alliance routes, as a hex color.")
        public static String RENDER_INK_RED = "#c62828";
        @KineticTunable(description = "Route ink color of blue alliance routes, as a hex color.")
        public static String RENDER_INK_BLUE = "#1565c0";
        /** TUNE: color of the robot outline's FRONT (intake) and BACK (shooter) end. */
        @KineticTunable(description = "Color of the FRONT (intake) end of the robot outline in route diagrams.")
        public static String RENDER_FRONT_COLOR = "#2e7d32";
        @KineticTunable(description = "Color of the BACK (shooter) end of the robot outline in route diagrams.")
        public static String RENDER_BACK_COLOR = "#ef6c00";
        /** TUNE: tile, page background and text colors. */
        @KineticTunable(description = "Fill color of the light field tiles in route diagrams.")
        public static String RENDER_TILE_LIGHT = "#f3f1ea";
        @KineticTunable(description = "Fill color of the dark field tiles in route diagrams.")
        public static String RENDER_TILE_DARK = "#e0ddd2";
        @KineticTunable(description = "Page background color of the route diagrams.")
        public static String RENDER_BACKGROUND = "#ffffff";
        @KineticTunable(description = "Color of the label text in the route diagrams.")
        public static String RENDER_TEXT_COLOR = "#222222";
        /** TUNE: base label font size (px). */
        @KineticTunable(units = "px", description = "Base label font size in route diagrams; raising it draws larger text.")
        public static double RENDER_FONT_PX = 11.0;
        /** TUNE: average glyph width (share of the font size), to keep labels apart. */
        @KineticTunable(units = "em", description = "Assumed average glyph width as a share of the font size; raising it spaces labels farther apart.")
        public static double RENDER_LABEL_CHAR_WIDTH_EM = 0.58;
        /** TUNE: radius of the numbered step circles (px). */
        @KineticTunable(units = "px", description = "Radius of the numbered step circles; raising it draws bigger step badges.")
        public static double RENDER_BADGE_RADIUS_PX = 8.5;
        /** TUNE: radius of the dot at the center of rotation (px). */
        @KineticTunable(units = "px", description = "Radius of the dot at the robot's center of rotation; raising it draws a bigger dot.")
        public static double RENDER_POSE_MARK_RADIUS_PX = 3.4;
        /** TUNE: radius of the dashed ring around a floor, FLOWER and GARDEN INTAKE target (in). */
        @KineticTunable(units = "in", description = "Radius of the dashed ring around a floor INTAKE target; raising it draws a wider floor ring.")
        public static double RENDER_INTAKE_RING_FLOOR_IN = 5.0;
        @KineticTunable(units = "in", description = "Radius of the dashed ring around a FLOWER INTAKE target; raising it draws a wider FLOWER ring.")
        public static double RENDER_INTAKE_RING_FLOWER_IN = 7.5;
        @KineticTunable(units = "in", description = "Radius of the dashed ring around a GARDEN INTAKE target; raising it draws a wider GARDEN ring.")
        public static double RENDER_INTAKE_RING_GARDEN_IN = 7.0;
        /** TUNE: route findings listed under a diagram; the rest are counted. */
        @KineticTunable(description = "Route findings listed under a diagram before the rest are only counted; raising it lists more findings.")
        public static int RENDER_MAX_ISSUE_LINES = 5;
        /** TUNE: gap between the field labels and the legend (px). */
        @KineticTunable(units = "px", description = "Gap between the field labels and the legend; raising it pushes the legend farther down.")
        public static double RENDER_LEGEND_GAP_PX = 56.0;
        /** TUNE: thickness (in) and tint (0-1) of the legal-start strips along the walls. */
        @KineticTunable(units = "in", min = 0.01, max = 17.99, description = "Thickness of the legal-start strips drawn along the walls; raising it draws wider strips.")
        public static double RENDER_START_BAND_THICKNESS_IN = 2.5;
        @KineticTunable(min = 0.01, max = 1, description = "Tint (0-1) of the legal-start strips; raising it draws them darker.")
        public static double RENDER_START_BAND_OPACITY = 0.35;
        /** TUNE: the programmer gallery (tools/render-autos.sh --debug) shows the legal-start strips. The print gallery never does. */
        @KineticTunable(description = "Shows the legal-start strips in the programmer gallery (render-autos.sh --debug); the print gallery never shows them.")
        public static boolean RENDER_GALLERY_SHOWS_START_BANDS = true;
    }
}
