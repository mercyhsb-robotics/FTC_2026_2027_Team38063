package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * A direction on the robot, used to say how the Control Hub is mounted so its gyroscope (IMU) knows which way is "up" and which way the
 * robot turns. Plain Java with no FTC SDK (the names are the same as the SDK's {@code RevHubOrientationOnRobot} directions, and
 * {@code MecanumDrive} turns them into the SDK's).
 *
 * <p>All six are seen from the robot: FORWARD is the way the robot's front points (the intake end), BACKWARD the shooter end, UP away from the floor,
 * DOWN toward the floor, LEFT and RIGHT as seen standing behind the robot looking forward.
 */
public enum HubFacing {
    UP(0),
    DOWN(0),
    LEFT(1),
    RIGHT(1),
    FORWARD(2),
    BACKWARD(2);

    private final int axis;

    HubFacing(int axis) {
        this.axis = axis;
    }

    /** Which line the direction lies along: 0 = up/down, 1 = left/right, 2 = forward/backward. Two directions on the same line cannot be at right angles. */
    public int axis() {
        return axis;
    }

    /** True if the two directions are at right angles to each other (they lie along different lines). */
    public static boolean atRightAngles(HubFacing a, HubFacing b) {
        return a.axis != b.axis;
    }
}
