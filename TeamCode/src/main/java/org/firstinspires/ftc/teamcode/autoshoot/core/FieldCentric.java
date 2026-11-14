package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * The maths of FIELD-CENTRIC driving, as plain functions (no FTC SDK, so unit tests can check it on a PC).
 *
 * <p><b>Robot-centric</b> driving means the sticks are relative to the robot: "forward" is whichever way the robot's front points, so
 * after the robot turns, pushing the stick up sends it somewhere else on the field. <b>Field-centric</b> driving means the sticks are
 * relative to the FIELD (really: relative to the driver): pushing the stick up always drives the robot away from the driver, however
 * the robot is turned, and pushing it right always drives it to the driver's right. The robot knows which way it is turned from its
 * <b>heading</b> (here from the Control Hub's gyroscope, the IMU).
 *
 * <p>The trick: the driver's stick push is a vector in field directions. The wheels need that same push in the ROBOT's own directions,
 * so the vector is turned by minus the heading. Example: the robot has turned 90 degrees counter-clockwise (it faces the field's left).
 * Field "forward" is now to the robot's RIGHT, so pushing the stick up must make the robot strafe right.
 *
 * <p>Conventions: x = to the right, y = forward (away from the driver). The heading is in radians, 0 = the way the robot faced when the
 * heading was last zeroed, and POSITIVE = turned counter-clockwise (seen from above), which is what the FTC SDK's IMU reports.
 */
public final class FieldCentric {
    private FieldCentric() {
    }

    /** A push in some frame: how much to the right and how much forward, each -1..1 for a stick (a turned stick vector can reach 1.41 only on a corner). */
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
     * Turns a stick push given in FIELD directions into the push the robot's own wheels need.
     *
     * @param right how far the driver pushes to the right (field right)
     * @param forward how far the driver pushes forward (away from the driver)
     * @param headingRad the robot's heading, radians, counter-clockwise positive, 0 = facing away from the driver
     * @return the same push in the robot's own directions (right of the robot, forward of the robot); the length of the push does not change
     */
    public static Push toRobotFrame(double right, double forward, double headingRad) {
        // Turn the vector by -heading. (cos(-h) = cos(h) and sin(-h) = -sin(h).)
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double robotRight = right * c + forward * s;
        double robotForward = -right * s + forward * c;
        return new Push(robotRight, robotForward);
    }
}
