package org.firstinspires.ftc.teamcode.logic.routes;

/** Heading control along one DRIVE leg (names match Pedro's interpolators). */
public enum HeadingMode {
    /** FRONT points along travel. */
    TANGENT,
    /** BACK points along travel. */
    REVERSE_TANGENT,
    /** Turns evenly from start to target heading. */
    LINEAR,
    /** Turns to the target heading at the start and holds it. */
    CONSTANT,
    /** Keeps facing a field point. */
    FACE_POINT
}
