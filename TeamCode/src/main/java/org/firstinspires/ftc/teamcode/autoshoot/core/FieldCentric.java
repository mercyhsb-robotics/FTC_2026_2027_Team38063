package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Field-centric driving maths as plain functions (no FTC SDK). Stick up = away from the driver, however the robot is turned.
 * x = right, y = forward (away from the driver). Heading in radians, 0 = facing away from the driver, counter-clockwise positive.
 */
public final class FieldCentric {
    private FieldCentric() {
    }

    /** A push in some frame: right and forward, each -1..1 for a stick. */
    public static final class Push {
        /** To the right. */
        public final double right;
        /** Forward. */
        public final double forward;

        Push(double right, double forward) {
            this.right = right;
            this.forward = forward;
        }
    }

    /**
     * Turns a stick push in FIELD directions into the push the robot's wheels need (same length).
     * {@code headingRad}: robot heading, radians, counter-clockwise positive.
     */
    public static Push toRobotFrame(double right, double forward, double headingRad) {
        // Rotate the vector by -heading.
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double robotRight = right * c + forward * s;
        double robotForward = -right * s + forward * c;
        return new Push(robotRight, robotForward);
    }
}
