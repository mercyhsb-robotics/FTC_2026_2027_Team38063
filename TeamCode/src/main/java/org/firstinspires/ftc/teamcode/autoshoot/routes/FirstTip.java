package org.firstinspires.ftc.teamcode.autoshoot.routes;

import java.util.Locale;

/**
 * Who shoots the first tip of our HIVE in AUTO. Only the UP cell may be launched into (G417). Partner's tip: 20 points for the alliance.
 * First tip needs 3 POLLEN (3 staged NECTAR help); the next tip, into the OTHER cell with no NECTAR, needs 8 POLLEN ({@link TipModel}).
 */
public enum FirstTip {
    /** OUR robot shoots the first tip: its 3rd of 4 pre-loads plus the staged NECTAR tip the HIVE (the 4th is spare). The default. */
    SELF,
    /**
     * The alliance PARTNER shoots the first tip, assumed {@code BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC} s into the match.
     * The robot goes on only when its camera SEES the tipped cell steady. Worth 20 points to the alliance, NOT counted as ours.
     */
    PARTNER;

    /** One plain-words line for the gallery and diagrams; {@code partnerTipSec} (seconds) is only used by PARTNER. */
    public String summary(double partnerTipSec) {
        if (this == SELF) {
            return "we shoot the first tip";
        }
        return String.format(Locale.ROOT, "partner tips first, assumed at %.1f s", partnerTipSec);
    }
}
