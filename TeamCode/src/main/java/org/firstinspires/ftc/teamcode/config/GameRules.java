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
    /**
     * FIXED (G407): a robot may control at most 4 SCORING ELEMENTS (POLLEN + NECTAR). Our robot only takes POLLEN, so this is
     * 4 POLLEN, and a volley is at most 4 shots.
     */
    public static final int POLLEN_CAPACITY = 4;
    /** FIXED (G304.G): the robot starts with exactly 4 POLLEN pre-loads. */
    public static final int PRELOAD_POLLEN = 4;
    /** FIXED (manual 10.3.1): POLLEN in each FLOWER and in each GARDEN line at the start. */
    public static final int FLOWER_POLLEN = 4;
    public static final int GARDEN_POLLEN = 4;

    // ---- when a HIVE cell tips ----
    /** FIXED (manual Fig 10-2): NECTAR in the UP cell at the start; a cell that comes up after a tip is empty. */
    public static final int NECTAR_STAGED_IN_UP_CELL = 3;
    /** VERIFY (FIRST field guide): one NECTAR counts as 5/3 POLLEN (numerator, denominator). */
    @KineticTunable(min = 1, description = "Top of the NECTAR-to-POLLEN ratio; raising it makes each NECTAR count more toward tipping a cell.")
    public static int NECTAR_POLLEN_EQUIVALENT_NUMERATOR = 5;
    @KineticTunable(min = 1, description = "Bottom of the NECTAR-to-POLLEN ratio; raising it makes each NECTAR count less toward tipping a cell.")
    public static int NECTAR_POLLEN_EQUIVALENT_DENOMINATOR = 3;
    /** VERIFY (FIRST): a cell tips at 8 POLLEN-equivalents (an empty cell tips with the 8th POLLEN). */
    @KineticTunable(min = 1, description = "POLLEN-equivalents in a HIVE cell that make it tip; raising it means more shots go in before each tip.")
    public static int TIP_POLLEN_EQUIVALENT_THRESHOLD = 8;
    /**
     * VERIFY (G409, do not catch): how long POLLEN and NECTAR fall after a tip starts (s). A guess. The first tip also spills the
     * 3 NECTAR staged in the UP cell. Only then must the robot be out of the spill zone; balls already on the floor may be driven
     * through, and the robot may be under the HIVE while it tips.
     */
    @KineticTunable(units = "s", min = 0, description = "How long balls fall after a tip starts; raising it keeps routes out of the spill zone longer.")
    public static double TIP_FALL_WINDOW_SEC = 1.0;
    /**
     * VERIFY (G409): how far out from the HIVE pivot line the spill zone reaches (in). Raise it if balls reach the robot.
     * Check it on a first tip with the 3 NECTAR staged: NECTAR (3.6 in) bounce differently from POLLEN (2.8 in).
     */
    @KineticTunable(units = "in", min = FieldGeometry.DOWN_CELL_PLAN_OUT_FAR_IN + 0.01,  // past the tipped cell
            description = "How far the spill zone reaches out from the HIVE pivot line; raising it keeps routes farther from a tip.")
    public static double TIP_SPILL_REACH_IN = 40.0;
    /** VERIFY (G409): spill zone margin around the cell's top-view outline (in). A guess. Check it with POLLEN and the 3 staged NECTAR. */
    @KineticTunable(units = "in", min = 0, description = "Margin around the tipping cell's top-view outline; raising it widens the spill zone on each side.")
    public static double TIP_SPILL_MARGIN_IN = 6.0;

    // ---- AUTO points ----
    /** FIXED (manual Table 10-2): AUTO points for LEAVE, PARK and a HIVE TIP. */
    public static final int LEAVE_POINTS = 3;
    public static final int PARK_POINTS = 5;
    public static final int TIP_POINTS = 20;
}
