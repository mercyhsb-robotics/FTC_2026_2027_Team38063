package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * The cell a SHOOT step fires into: the one that is UP, or a fixed side (which must be UP then,
 * G417).
 */
public final class ShootTarget {
    private static final ShootTarget UP = new ShootTarget(null);

    private final Side fixedSide;

    private ShootTarget(Side fixedSide) {
        this.fixedSide = fixedSide;
    }

    public static ShootTarget upCell() {
        return UP;
    }

    public static ShootTarget fixedSide(Side side) {
        if (side == null) {
            throw new IllegalArgumentException("side must not be null");
        }
        return new ShootTarget(side);
    }

    public boolean isUpCell() {
        return fixedSide == null;
    }

    public Side fixedSideOrNull() {
        return fixedSide;
    }

    /** The other alliance's target: a fixed side flips. */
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
