package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;

/**
 * Tipping a HIVE: a POLLEN counts 1, a NECTAR 5/3, a cell tips at 8 (FIRST: first tip 3 POLLEN,
 * later 8).
 */
public final class TipModel {
    private TipModel() {
    }

    public static boolean tips(int nectar, int pollen) {
        return tips(nectar, pollen, GameRules.NECTAR_POLLEN_EQUIVALENT_NUMERATOR,
                GameRules.NECTAR_POLLEN_EQUIVALENT_DENOMINATOR, GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD);
    }

    /** Same rule with other figures for the NECTAR weight and the threshold. */
    public static boolean tips(int nectar, int pollen, int weightNumerator, int weightDenominator, int thresholdPollen) {
        return nectar * weightNumerator + pollen * weightDenominator >= thresholdPollen * weightDenominator;
    }

    /** More POLLEN the cell needs to tip (0 = tips already). */
    public static int pollenStillNeeded(int nectar, int pollenAlready) {
        int k = 0;
        while (!tips(nectar, pollenAlready + k)) {
            k++;
        }
        return k;
    }

    public static int minimumPollen(int nectar) {
        return pollenStillNeeded(nectar, 0);
    }

    public static int firstTipPollen() {
        return minimumPollen(GameRules.NECTAR_STAGED_IN_UP_CELL);
    }

    public static int laterTipPollen() {
        return minimumPollen(0);
    }

    /** Spare POLLEN for a NECTAR cell: 3 NECTAR + 3 POLLEN only may tip. */
    public static int planningMargin(int nectar) {
        return nectar > 0 ? AutoPlanning.Checker.TIP_PLANNING_MARGIN_POLLEN : 0;
    }

    /** The minimum plus {@link #planningMargin}. */
    public static int planningPollen(int nectar) {
        return minimumPollen(nectar) + planningMargin(nectar);
    }

    /** POLLEN-equivalents as exact text, e.g. "7 2/3". */
    static String equivalentsText(int nectar, int pollen) {
        int den = GameRules.NECTAR_POLLEN_EQUIVALENT_DENOMINATOR;
        int total = nectar * GameRules.NECTAR_POLLEN_EQUIVALENT_NUMERATOR + pollen * den;
        int whole = total / den;
        int rest = total % den;
        if (rest == 0) {
            return Integer.toString(whole);
        }
        return (whole == 0 ? "" : whole + " ") + rest + "/" + den;
    }

    static String weightText() {
        return GameRules.NECTAR_POLLEN_EQUIVALENT_NUMERATOR + "/" + GameRules.NECTAR_POLLEN_EQUIVALENT_DENOMINATOR;
    }

    /**
     * POLLEN still launched after the tipping one before the feeder stops (at most {@code spare}).
     */
    public static int launchedBeforeTheFeederStops(int spare, double secondsPerShot, double flightSec, double stopLatencySec) {
        if (spare <= 0 || !(secondsPerShot > 0.0)) {
            return 0;
        }
        // an exact match does not count
        int fed = (int) Math.ceil((flightSec + stopLatencySec) / secondsPerShot - 1e-9) - 1;
        return Math.max(0, Math.min(spare, fed));
    }

    /** Binomial chance that at least {@code needed} of {@code shots} POLLEN land. */
    public static double chanceAtLeast(int shots, int needed, double chanceEach) {
        if (needed <= 0) {
            return 1.0;
        }
        if (needed > shots) {
            return 0.0;
        }
        double total = 0.0;
        double ways = 1.0;                                   // C(shots, i)
        for (int i = 0; i <= shots; i++) {
            if (i >= needed) {
                total += ways * Math.pow(chanceEach, i) * Math.pow(1.0 - chanceEach, shots - i);
            }
            ways = ways * (shots - i) / (i + 1);
        }
        return Math.min(1.0, total);
    }

    /** One volley in plain words: what the UP cell holds and what the volley does to it. */
    public static String explainVolley(int nectar, int pollenBefore, int count, boolean stopsAtTip, int launchedAfterTip) {
        int threshold = GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD;
        int pollenAfter = pollenBefore + count;
        StringBuilder s = new StringBuilder();
        s.append("the UP cell holds ").append(nectar).append(" NECTAR and ").append(pollenBefore)
                .append(" POLLEN of ours; this volley fires up to ").append(count).append(": ");
        if (tips(nectar, pollenAfter)) {
            int needed = Math.max(1, pollenStillNeeded(nectar, pollenBefore));
            int onTheTip = pollenBefore + needed;
            s.append(nectar).append(" NECTAR x ").append(weightText()).append(" + ").append(onTheTip).append(" POLLEN = ")
                    .append(equivalentsText(nectar, onTheTip)).append(" POLLEN-equivalents, the ").append(threshold)
                    .append(" that tip a cell, so the HIVE tips on POLLEN ").append(needed).append(" of the ").append(count);
            int spare = count - needed;
            if (spare > 0 && stopsAtTip && launchedAfterTip > 0) {
                int kept = spare - launchedAfterTip;
                s.append(" and the camera stops the volley, but only about ").append(String.format(Locale.ROOT, "%.2f",
                        BioBuzzConstants.Auto.TIP_STOP_LATENCY_SEC)).append(" s after the tip, so the next ").append(launchedAfterTip)
                        .append(" POLLEN ").append(launchedAfterTip == 1 ? "is" : "are").append(" probably launched into the cell while it swings down and ")
                        .append(launchedAfterTip == 1 ? "is" : "are").append(" spent")
                        .append(kept > 0 ? "; the last " + kept + " stay" + (kept == 1 ? "s" : "") + " in the robot" : "; none stays in the robot as a spare")
                        .append(" (the spare makes the tip reliable; it is not a POLLEN to carry on)");
            } else if (spare > 0 && stopsAtTip) {
                s.append(" and the volley stops there; the last ").append(spare).append(" stay").append(spare == 1 ? "s" : "")
                        .append(" in the robot as the spare");
            } else if (spare > 0) {
                s.append("; this volley is TIMED and cannot stop, so the last ").append(spare).append(spare == 1 ? " goes" : " go")
                        .append(" into a cell that is already tipping down");
            } else {
                s.append(nectar > 0 ? ": NO spare, and with NECTAR in the cell exactly the minimum may not tip" : ": no spare, as planned for an empty cell");
            }
        } else {
            s.append(nectar).append(" NECTAR x ").append(weightText()).append(" + ").append(pollenAfter).append(" POLLEN = ")
                    .append(equivalentsText(nectar, pollenAfter)).append(" POLLEN-equivalents, short of the ").append(threshold)
                    .append(" that tip a cell, so no tip yet (").append(pollenStillNeeded(nectar, pollenAfter))
                    .append(" more POLLEN into this cell would tip it)");
        }
        return s.toString();
    }

    public static String ruleShort() {
        return "a cell tips at " + GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD + " POLLEN-equivalents (each POLLEN counts 1, each NECTAR "
                + weightText() + ")";
    }

    private static final int ORDINAL_HUNDRED = 100;
    private static final int ORDINAL_TEN = 10;
    private static final int ORDINAL_TEENS_FROM = 11;
    private static final int ORDINAL_TEENS_TO = 13;

    static String ordinal(int n) {
        int lastTwo = n % ORDINAL_HUNDRED;
        int last = n % ORDINAL_TEN;
        String suffix = lastTwo >= ORDINAL_TEENS_FROM && lastTwo <= ORDINAL_TEENS_TO ? "th" : last == 1 ? "st" : last == 2 ? "nd" : last == 3 ? "rd" : "th";
        return n + suffix;
    }

    /** The rule in plain words, for the gallery page. */
    public static String explainRule() {
        int threshold = GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD;
        int staged = GameRules.NECTAR_STAGED_IN_UP_CELL;
        int first = firstTipPollen();
        int later = laterTipPollen();
        int margin = planningMargin(staged);
        StringBuilder s = new StringBuilder();
        s.append("A HIVE cell tips when its POLLEN plus ").append(weightText()).append(" POLLEN for every NECTAR add up to ")
                .append(threshold).append(" POLLEN-equivalents (FIRST's own calibration, Event Field Setup Guide section 12.3: an empty cell tips with the ")
                .append(ordinal(later)).append(" POLLEN and ").append(later - 1).append(" do not; a cell with the ").append(staged)
                .append(" staged NECTAR tips with the ").append(ordinal(first)).append(" POLLEN and ").append(first - 1)
                .append(" do not). The cell that is UP at the start holds those ").append(staged)
                .append(" NECTAR, so the FIRST tip needs only ").append(first).append(" POLLEN (the robot starts with ")
                .append(GameRules.PRELOAD_POLLEN).append(", so ").append(GameRules.PRELOAD_POLLEN - first)
                .append(" is spare). The cell that comes up after a tip is empty, so each LATER tip needs ").append(later)
                .append(" POLLEN. Whether ").append(staged).append(" NECTAR + ").append(first).append(" POLLEN tip a cell depends on where the NECTAR sit and")
                .append(" where the POLLEN land, so a route plans ").append(margin).append(" POLLEN more than the minimum for a cell that holds NECTAR (")
                .append(planningPollen(staged)).append(" for the first tip, which is reliable) and exactly the minimum for an empty cell (")
                .append(planningPollen(0)).append("). The page shows each route's spare.");
        return s.toString();
    }
}
