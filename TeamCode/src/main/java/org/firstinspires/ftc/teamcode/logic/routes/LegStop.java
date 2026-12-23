package org.firstinspires.ftc.teamcode.logic.routes;

/** How a DRIVE leg brakes at its end. */
public enum LegStop {
    /** Gently only if it backs while holding POLLEN. */
    AUTO,
    /** Always gently (M^2's creep to its hold). */
    GENTLE,
    /** Never gently: the robot must get out of a partner's way. */
    QUICK
}
