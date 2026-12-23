package org.firstinspires.ftc.teamcode.logic.routes;

/** The kinds of route step. */
public enum StepKind {
    START,
    DRIVE,
    INTAKE,
    SHOOT,
    WAIT,
    /** Partner-first routes only: stand still until the partner's tip is seen, or give up. */
    WAIT_FOR_TIP,
    PARK
}
