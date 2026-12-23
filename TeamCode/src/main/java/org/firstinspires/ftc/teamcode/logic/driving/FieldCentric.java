package org.firstinspires.ftc.teamcode.logic.driving;

/**
 * Field-centric driving maths: stick up = away from the driver, however the robot is turned. Heading in radians, 0 = facing away from the
 * driver, counter-clockwise positive.
 */
public final class FieldCentric {
    private FieldCentric() {
    }

    /** A push in some frame: right and forward, each -1..1 for a stick. */
    public static final class Push {
        public final double right;
        public final double forward;

        Push(double right, double forward) {
            this.right = right;
            this.forward = forward;
        }
    }

    /** Turns a stick push in FIELD directions into the push the robot's wheels need (same length). */
    public static Push toRobotFrame(double right, double forward, double headingRad) {
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        return new Push(right * c + forward * s, -right * s + forward * c);
    }
}
