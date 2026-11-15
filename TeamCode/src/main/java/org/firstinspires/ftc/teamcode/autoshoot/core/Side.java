package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Which end of a HIVE a CELL is on: AUDIENCE (small y) or REAR (large y), the same for both alliances.
 * Exactly one CELL of a HIVE is tipped UP (scorable) at a time; every TIP flips which one.
 */
public enum Side {
    /** The cell nearer the audience wall (small y). Its UP opening faces -y. */
    AUDIENCE,
    /** The cell nearer the rear wall (large y). Its UP opening faces +y. */
    REAR;

    /** The other end of the HIVE. */
    public Side opposite() {
        return this == AUDIENCE ? REAR : AUDIENCE;
    }

    /**
     * Heading (rad) the opening of an UP cell on this side faces: -y for AUDIENCE, +y for REAR
     * (0 = +x, counter-clockwise positive).
     */
    public double openingFacingHeading() {
        return this == AUDIENCE ? -Math.PI / 2.0 : Math.PI / 2.0;
    }

    /** +1 if this side is at larger y than the HIVE pivot, -1 if at smaller y. */
    public int ySign() {
        return this == REAR ? 1 : -1;
    }
}
