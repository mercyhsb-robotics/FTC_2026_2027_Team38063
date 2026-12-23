// Game rules and scores. FIXED: change only if the manual or a Q&A changes. VERIFY: change only after a test on a real HIVE, with a mentor.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Game rules and scores from the manual (TU12, 2026-12-05) and FIRST's field guides.
 */
@KineticTunable(label = "Game rules", description = "HIVE tip model and spill zone guesses to check on a real HIVE; the fixed manual values are read-only.")
public final class GameRules {
    private GameRules() {
    }

    /** FIXED (manual 10.1/10.4): AUTO lasts 30 s; the route runner stops everything then. */
    public static final double AUTO_DURATION_SEC = 30.0;
    /** FIXED (manual Table 9-1): TELEOP lasts 2:00 (s). */
    public static final double TELEOP_DURATION_SEC = 120.0;
    /** FIXED (manual Table 9-1): 8 s pause between AUTO and TELEOP; no powered moves (G403). */
    public static final double TRANSITION_SEC = 8.0;
    /** FIXED (G407): a robot may control at most 4 SCORING ELEMENTS, so a volley is at most 4 shots. */
    public static final int POLLEN_CAPACITY = 4;
    /** FIXED (G304.G): the robot starts with exactly 4 POLLEN pre-loads. */
    public static final int PRELOAD_POLLEN = 4;
    /** FIXED (manual 10.3.1): POLLEN in each FLOWER and in each GARDEN line at the start. */
    public static final int FLOWER_POLLEN = 4;
    public static final int GARDEN_POLLEN = 4;

    // ---- when a HIVE cell tips ----
    /** FIXED (manual Fig 10-2): NECTAR in the UP cell at the start; a cell that comes up after a tip is empty. */
    public static final int NECTAR_STAGED_IN_UP_CELL = 3;
    /** VERIFY (FIRST field guide): one NECTAR counts as 5/3 POLLEN: the 5, */
    public static final int NECTAR_POLLEN_EQUIVALENT_NUMERATOR = 5;
    /** VERIFY (FIRST field guide): and the 3. */
    public static final int NECTAR_POLLEN_EQUIVALENT_DENOMINATOR = 3;
    /** VERIFY (FIRST): a cell tips at 8 POLLEN-equivalents (an empty cell tips with the 8th POLLEN). */
    public static final int TIP_POLLEN_EQUIVALENT_THRESHOLD = 8;
    /** VERIFY (G409, do not catch): POLLEN and NECTAR fall this long after a tip starts (s). A guess; stay out of the spill zone. */
    public static final double TIP_FALL_WINDOW_SEC = 1.0;
    /** VERIFY (G409): the spill zone reaches this far from the HIVE pivot line (in). Raise it if balls reach the robot. */
    public static final double TIP_SPILL_REACH_IN = 40.0;
    /** VERIFY (G409): spill zone margin around the cell's top-view outline (in). A guess. */
    public static final double TIP_SPILL_MARGIN_IN = 6.0;

    // ---- AUTO points ----
    /** FIXED (manual Table 10-2): AUTO points for LEAVE, PARK and a HIVE TIP. */
    public static final int LEAVE_POINTS = 3;
    public static final int PARK_POINTS = 5;
    public static final int TIP_POINTS = 20;
}
