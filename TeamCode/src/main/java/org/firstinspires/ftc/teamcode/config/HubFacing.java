package org.firstinspires.ftc.teamcode.config;

/**
 * A robot direction that says how the Control Hub is mounted, so the IMU (gyro) knows which way is up.
 * FORWARD = intake end, BACKWARD = shooter end, LEFT and RIGHT as seen from behind the robot.
 */
public enum HubFacing {
    UP(0),
    DOWN(0),
    LEFT(1),
    RIGHT(1),
    FORWARD(2),
    BACKWARD(2);

    /** The line the direction lies along: 0 = up/down, 1 = left/right, 2 = forward/backward. */
    private final int axis;

    HubFacing(int axis) {
        this.axis = axis;
    }

    /** True if the two directions lie along different lines (right angles). */
    public static boolean atRightAngles(HubFacing a, HubFacing b) {
        return a.axis != b.axis;
    }
}
