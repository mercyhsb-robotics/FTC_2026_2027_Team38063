package org.firstinspires.ftc.teamcode.logic.vision;

import java.util.List;
import java.util.Locale;

/**
 * WAIT_FOR_TIP step: stand still until the camera confirms the tip ({@link TipConfirmation}), or give up at the deadline (route clock, s).
 * Only the camera can give CONFIRMED, never a time.
 */
public final class TipWait {

    public enum Outcome {
        WAITING,
        CONFIRMED,
        GAVE_UP
    }

    private final TipConfirmation confirmation;
    private final double giveUpSec;
    private Outcome outcome = Outcome.WAITING;
    private double endedAtSec = Double.NaN;

    public TipWait(TipConfirmation confirmation, double giveUpSec) {
        this.confirmation = confirmation;
        this.giveUpSec = giveUpSec;
    }

    /** Call once per loop, after {@link HiveTracker#update} with the same frame. */
    public Outcome update(double nowSec, VisionFrame frame, List<ClusterView> views) {
        if (outcome != Outcome.WAITING) {
            return outcome;
        }
        TipConfirmation.State state = confirmation.update(nowSec, frame, views);
        if (state == TipConfirmation.State.CONFIRMED && nowSec <= giveUpSec) {
            outcome = Outcome.CONFIRMED;
            endedAtSec = nowSec;
        } else if (nowSec >= giveUpSec) {
            outcome = Outcome.GAVE_UP;
            endedAtSec = nowSec;
        }
        return outcome;
    }

    /** Why the volley is not (yet) allowed; "" once it is. */
    public String why(double nowSec) {
        switch (outcome) {
            case CONFIRMED:
                return "";
            case GAVE_UP:
                return "gave up at " + String.format(Locale.ROOT, "%.1f", endedAtSec) + " s without a confirmed tip: " + confirmation.why(nowSec);
            default:
                return confirmation.why(nowSec);
        }
    }
}
