package org.firstinspires.ftc.teamcode.autoshoot.routes;

import org.firstinspires.ftc.teamcode.autoshoot.core.Side;

/**
 * Which cell of the own HIVE a SHOOT step fires into: the cell that is UP (the normal choice), or a fixed side.
 * Only an UP cell may be shot into (G417), so a fixed side promises that side is UP.
 */
public final class ShootTarget {
    private static final ShootTarget UP = new ShootTarget(null);

    private final Side fixedSide;

    private ShootTarget(Side fixedSide) {
        this.fixedSide = fixedSide;
    }

    /** The cell of the own HIVE that is UP when the shot is taken. */
    public static ShootTarget upCell() {
        return UP;
    }

    /** The cell on the given side of the own HIVE, whichever state it is in. */
    public static ShootTarget fixedSide(Side side) {
        if (side == null) {
            throw new IllegalArgumentException("side must not be null");
        }
        return new ShootTarget(side);
    }

    public boolean isUpCell() {
        return fixedSide == null;
    }

    /** The fixed side, or null when this target is "whichever cell is UP". */
    public Side fixedSideOrNull() {
        return fixedSide;
    }

    /** The target after the half-turn to the other alliance: a fixed side flips to the opposite side, "UP cell" stays. */
    public ShootTarget halfTurn() {
        return fixedSide == null ? this : new ShootTarget(fixedSide.opposite());
    }

    @Override
    public boolean equals(Object o) {
        return o instanceof ShootTarget && ((ShootTarget) o).fixedSide == fixedSide;
    }

    @Override
    public int hashCode() {
        return fixedSide == null ? 0 : fixedSide.hashCode() + 1;
    }

    @Override
    public String toString() {
        return fixedSide == null ? "UP cell" : fixedSide + " cell";
    }
}
