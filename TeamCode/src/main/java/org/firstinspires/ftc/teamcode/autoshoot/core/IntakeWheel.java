package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * One of the two flat intake wheels at the front corners (LEFT and RIGHT are the robot's own sides).
 * {@link #AUTO} asks {@code WheelChoice} to pick the cheaper wheel; it is not a wheel, so {@link #sign()} refuses it.
 */
public enum IntakeWheel {
    /** "Pick the cheaper wheel for me" (see {@code WheelChoice}). Not a real wheel. */
    AUTO(0.0),
    /** The robot's left wheel (positive left in the robot frame of {@link Pose2}). */
    LEFT(1.0),
    /** The robot's right wheel. */
    RIGHT(-1.0);

    private static final IntakeWheel[] REAL = {LEFT, RIGHT};

    private final double sign;

    IntakeWheel(double sign) {
        this.sign = sign;
    }

    /** True for {@link #AUTO}, which is not a wheel. */
    public boolean isAuto() {
        return this == AUTO;
    }

    /** +1 for the left wheel, -1 for the right. Throws for {@link #AUTO}, which has no side. */
    public double sign() {
        if (this == AUTO) {
            throw new IllegalStateException("AUTO is not a wheel: it has no side. Choose LEFT or RIGHT first (WheelChoice does).");
        }
        return sign;
    }

    /** The other wheel. Throws for {@link #AUTO}. */
    public IntakeWheel other() {
        if (this == AUTO) {
            throw new IllegalStateException("AUTO is not a wheel, so it has no other wheel.");
        }
        return this == LEFT ? RIGHT : LEFT;
    }

    /** The two real wheels (LEFT, RIGHT) in a fresh array. */
    public static IntakeWheel[] physical() {
        return REAL.clone();
    }
}
