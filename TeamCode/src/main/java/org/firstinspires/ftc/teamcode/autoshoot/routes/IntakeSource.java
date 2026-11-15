package org.firstinspires.ftc.teamcode.autoshoot.routes;

/** Where an INTAKE step takes POLLEN from. */
public enum IntakeSource {
    /** Loose POLLEN on the tiles (none at match start; only missed or spilled shots). */
    FLOOR,
    /** A FLOWER's bottom retrieval opening (manual 9.7); the robot's front is at the wall. */
    FLOWER,
    /** The line of POLLEN in a GARDEN along the wall (manual 9.3). */
    GARDEN;

    /** True for sources at the field wall (GARDEN and FLOWER). Information only: the robot may touch the wall but not overlap it. */
    public boolean isWallContact() {
        return this != FLOOR;
    }
}
