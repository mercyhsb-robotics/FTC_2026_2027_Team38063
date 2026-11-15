package org.firstinspires.ftc.teamcode.autoshoot.core;

import java.util.List;

/**
 * WAIT_FOR_TIP step: stand still until the camera confirms the tip ({@link TipConfirmation}), or give up at the deadline (route clock, s).
 * Safety: only the camera can give {@link Outcome#CONFIRMED}, never a time. After GAVE_UP skip tip-dependent volleys; do LEAVE and PARK.
 */
public final class TipWait {

    /** How the wait stands. */
    public enum Outcome {
        /** Still waiting: no confirmed tip and the deadline has not passed. */
        WAITING,
        /** The camera confirmed the tip: the volley may start (its own shot gate still applies). */
        CONFIRMED,
        /** The deadline passed without a confirmed tip: skip the tip-dependent volleys. */
        GAVE_UP
    }

    private final TipConfirmation confirmation;
    private final double giveUpSec;
    private Outcome outcome = Outcome.WAITING;
    private double endedAtSec = Double.NaN;

    /**
     * @param confirmation the camera-only confirmation of the cell the volley aims at
     * @param giveUpSec    route-clock time (s) at which the robot stops waiting
     */
    public TipWait(TipConfirmation confirmation, double giveUpSec) {
        this.confirmation = confirmation;
        this.giveUpSec = giveUpSec;
    }

    /** The deadline on the route clock, in seconds. */
    public double giveUpSec() {
        return giveUpSec;
    }

    public Outcome outcome() {
        return outcome;
    }

    /** True only when the camera confirmed the tip in time: the one condition under which the volley may start. */
    public boolean volleyMayStart() {
        return outcome == Outcome.CONFIRMED;
    }

    /** True if the robot gave up and must leave the tip-dependent volleys out. */
    public boolean gaveUp() {
        return outcome == Outcome.GAVE_UP;
    }

    /** Route time (s) at which the wait ended (confirmed or gave up); NaN while waiting. */
    public double endedAtSec() {
        return endedAtSec;
    }

    /** The underlying confirmation (for telemetry and the spill rule). */
    public TipConfirmation confirmation() {
        return confirmation;
    }

    /**
     * Call once per loop, after {@link HiveTracker#update} with the same frame.
     * @param nowSec the route clock, s since the start of AUTO
     */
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

    /** Why the volley is not (yet) allowed, in plain words, or "" once it is. */
    public String why(double nowSec) {
        switch (outcome) {
            case CONFIRMED:
                return "";
            case GAVE_UP:
                return "gave up at " + String.format(java.util.Locale.ROOT, "%.1f", endedAtSec) + " s without a confirmed tip: " + confirmation.why(nowSec);
            default:
                return confirmation.why(nowSec);
        }
    }
}
