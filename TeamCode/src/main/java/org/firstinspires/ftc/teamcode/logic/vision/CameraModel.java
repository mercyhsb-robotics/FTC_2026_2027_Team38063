package org.firstinspires.ftc.teamcode.logic.vision;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Camera mounting and the maths between camera space (right, down, forward) and the robot frame (forward, left, up).
 * Mounting is {@code BioBuzzConstants.Vision}: lens position (in), yaw (deg; 0 = front, 180 = back, CCW +), pitch (deg up); roll must be 0.
 */
public final class CameraModel {
    // Lens position in the robot frame: inches from the rotation center, and height above the floor.
    private final double forwardIn;
    private final double leftIn;
    private final double heightIn;
    // Cosine and sine of yaw and pitch, computed once.
    private final double cosYaw;
    private final double sinYaw;
    private final double cosPitch;
    private final double sinPitch;

    /**
     * @param forwardIn  lens position, inches forward of the rotation center (negative = behind it)
     * @param leftIn     lens position, inches left of the center line (negative = right)
     * @param heightIn   lens height above the floor, inches
     * @param yawDeg     direction the camera looks, degrees counter-clockwise from robot forward (180 = out the back)
     * @param pitchUpDeg camera tilt up from level, degrees
     */
    public CameraModel(double forwardIn, double leftIn, double heightIn, double yawDeg, double pitchUpDeg) {
        this.forwardIn = forwardIn;
        this.leftIn = leftIn;
        this.heightIn = heightIn;
        double yaw = Math.toRadians(yawDeg);
        double pitch = Math.toRadians(pitchUpDeg);
        this.cosYaw = Math.cos(yaw);
        this.sinYaw = Math.sin(yaw);
        this.cosPitch = Math.cos(pitch);
        this.sinPitch = Math.sin(pitch);
    }

    /**
     * The camera as mounted on the real robot ({@code CAMERA_*} in {@code BioBuzzConstants.Vision}).
     * The Limelight's own camera-pose setting is NOT used.
     */
    public static CameraModel fromConstants() {
        return new CameraModel(BioBuzzConstants.Vision.CAMERA_FORWARD_IN, BioBuzzConstants.Vision.CAMERA_LEFT_IN,
                BioBuzzConstants.Vision.CAMERA_HEIGHT_IN, BioBuzzConstants.Vision.CAMERA_YAW_DEG,
                BioBuzzConstants.Vision.CAMERA_PITCH_UP_DEG);
    }

    /** Rotates a camera-space vector into the robot frame (no lens offset). */
    private double[] directionToRobot(double right, double down, double forward) {
        double up = -down;
        // Pitch: tilting the camera up swings its forward axis upward.
        double levelForward = forward * cosPitch - up * sinPitch;
        double levelUp = forward * sinPitch + up * cosPitch;
        // Yaw (turn about the vertical axis): with 180 degrees, image-right becomes robot-left.
        double f = levelForward * cosYaw + right * sinYaw;
        double l = levelForward * sinYaw - right * cosYaw;
        return new double[]{f, l, levelUp};
    }

    /** A camera-space point to the robot frame: {forward, left, height above the floor}. */
    public double[] cameraToRobot(double right, double down, double forward) {
        double[] d = directionToRobot(right, down, forward);
        return new double[]{d[0] + forwardIn, d[1] + leftIn, d[2] + heightIn};
    }

    /** The inverse of {@link #cameraToRobot}: a robot-frame point to camera space {right, down, forward}. */
    public double[] robotToCamera(double forward, double left, double height) {
        // The steps of cameraToRobot, backwards.
        double f = forward - forwardIn;
        double l = left - leftIn;
        double levelUp = height - heightIn;
        double levelForward = f * cosYaw + l * sinYaw;
        double right = f * sinYaw - l * cosYaw;
        double z = levelForward * cosPitch + levelUp * sinPitch;
        double up = -levelForward * sinPitch + levelUp * cosPitch;
        return new double[]{right, -up, z};
    }

    /**
     * Floor-plan direction of a tag seen at tx (degrees, positive = right) and ty (degrees, positive = up) from the image center.
     * Returns radians counter-clockwise from robot forward. This camera looks out the back, so a tag straight behind gives about +/-PI.
     */
    public double azimuthOf(double txRightDeg, double tyUpDeg) {
        // Make a camera-space ray (1.0 = one unit out of the lens), rotate it into the robot frame, keep its floor direction.
        double right = Math.tan(Math.toRadians(txRightDeg));
        double up = Math.tan(Math.toRadians(tyUpDeg));
        double[] d = directionToRobot(right, -up, 1.0);
        return Math.atan2(d[1], d[0]);
    }

    /** Degrees {tx right+, ty up+} at which a robot-frame point appears (for tests that fake the camera). */
    public double[] txTyOf(double forward, double left, double height) {
        double[] c = robotToCamera(forward, left, height);
        return new double[]{Math.toDegrees(Math.atan2(c[0], c[2])), Math.toDegrees(Math.atan2(-c[1], c[2]))};
    }
}
