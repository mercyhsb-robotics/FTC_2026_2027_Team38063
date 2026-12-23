package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

/** Who shoots the first tip of our HIVE in AUTO. */
public enum FirstTip {
    /** OUR robot, with 3 of its 4 pre-loads (the default). */
    SELF,
    /**
     * The PARTNER (assumed at {@code Auto.PARTNER_FIRST_TIP_DONE_SEC}); we go on only when the
     * camera sees it. Not counted as our points.
     */
    PARTNER;

    /** Text for the gallery and diagrams. */
    public String summary(double partnerTipSec) {
        if (this == SELF) {
            return "we shoot the first tip";
        }
        return String.format(Locale.ROOT, "partner tips first, assumed at %.1f s", partnerTipSec);
    }
}
