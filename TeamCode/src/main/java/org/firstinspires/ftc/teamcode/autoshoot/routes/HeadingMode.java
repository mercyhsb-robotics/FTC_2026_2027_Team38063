package org.firstinspires.ftc.teamcode.autoshoot.routes;

/** How the heading is controlled along one DRIVE leg. Names match Pedro Pathing's heading interpolators. */
public enum HeadingMode {
    /** The FRONT (intake) points along the direction of travel. The target heading is ignored. */
    TANGENT,
    /** The BACK (shooter) points along the direction of travel, so the robot drives backwards. The target heading is ignored. */
    REVERSE_TANGENT,
    /** The heading turns evenly from the start heading to the target heading. */
    LINEAR,
    /** The robot turns to the target heading at the start of the leg and holds it. */
    CONSTANT,
    /** The robot keeps facing a fixed field point (front, or back when the leg asks for it). */
    FACE_POINT
}
