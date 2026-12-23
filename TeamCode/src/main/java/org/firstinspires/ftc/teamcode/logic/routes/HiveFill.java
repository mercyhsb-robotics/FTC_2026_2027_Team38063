package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * What the UP cell of our HIVE holds: NECTAR and OUR POLLEN fired into it (partner POLLEN are not
 * counted). The tip rule is {@link TipModel}.
 */
public final class HiveFill {
    private Side upSide;
    private int nectar;
    private int pollenOurs;
    /** False = contents unknown (TeleOp without an AUTO hand-off) until a tip. */
    private boolean known;

    private HiveFill(Side upSide, int nectar, int pollenOurs, boolean known) {
        this.upSide = upSide;
        this.nectar = nectar;
        this.pollenOurs = pollenOurs;
        this.known = known;
    }

    /** Match start: the staged NECTAR, no POLLEN. */
    public static HiveFill start(Side up) {
        return new HiveFill(up, GameRules.NECTAR_STAGED_IN_UP_CELL, 0, true);
    }

    /** A known fill, e.g. handed over from AUTO. */
    public static HiveFill of(Side up, int nectar, int pollenOurs) {
        return new HiveFill(up, Math.max(0, nectar), Math.max(0, pollenOurs), true);
    }

    public static HiveFill unknown(Side up) {
        return new HiveFill(up, 0, 0, false);
    }

    /** Only shots at the UP cell count. */
    public void fired(Side target, int n) {
        if (target == upSide && n > 0) {
            pollenOurs += n;
        }
    }

    /** {@code newUp} is UP now and empty. */
    public void flipped(Side newUp) {
        if (newUp == null || newUp == upSide) {
            return;
        }
        upSide = newUp;
        nectar = 0;
        pollenOurs = 0;
        known = true;
    }

    public Side upSide() {
        return upSide;
    }

    public int nectar() {
        return nectar;
    }

    public int pollenOurs() {
        return pollenOurs;
    }

    public boolean known() {
        return known;
    }

    /** The cell should have tipped by now. */
    public boolean full() {
        return known && TipModel.tips(nectar, pollenOurs);
    }

    /** POLLEN still needed to tip (0 = should have tipped); -1 if unknown. */
    public int stillNeeded() {
        return known ? TipModel.pollenStillNeeded(nectar, pollenOurs) : -1;
    }

    /** POLLEN-equivalents, e.g. "7 2/3"; "?" if unknown. */
    public String equivalents() {
        return known ? TipModel.equivalentsText(nectar, pollenOurs) : "?";
    }

    /** Short Driver Hub text. */
    public String text() {
        if (!known) {
            return "? more to tip";
        }
        int need = stillNeeded();
        return need > 0 ? "~" + need + " more to tip" : "~0: tip not seen";
    }

    @Override
    public String toString() {
        return upSide + " cell: " + nectar + " NECTAR + " + pollenOurs + " POLLEN of ours = " + equivalents() + " of "
                + GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD;
    }
}
