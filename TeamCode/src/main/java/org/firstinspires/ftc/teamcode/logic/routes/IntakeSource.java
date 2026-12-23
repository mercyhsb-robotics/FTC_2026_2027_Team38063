package org.firstinspires.ftc.teamcode.logic.routes;

/** Where an INTAKE step takes POLLEN from. */
public enum IntakeSource {
    /** Missed or spilled shots. */
    FLOOR,
    FLOWER,
    GARDEN;

    /** GARDEN and FLOWER are at the field wall. */
    public boolean isWallContact() {
        return this != FLOOR;
    }
}
