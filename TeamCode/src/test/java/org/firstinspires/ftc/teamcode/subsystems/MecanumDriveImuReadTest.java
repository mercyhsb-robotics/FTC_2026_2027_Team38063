package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.driving.ImuReadGuard;

/**
 * A failed SDK IMU read does not throw: it gives 0 angles with acquisition time 0. It must read as failed (NaN), never as heading 0,
 * or field-centric drive goes the wrong way when the robot is turned.
 */
public class MecanumDriveImuReadTest {
    private static final double TOL = 1e-9;

    /** Situation: a good read (yaw 90 deg, pitch 1 deg, roll 2 deg). Expected: the three angles in rad. */
    @Test
    public void aGoodReadGivesTheAngles() {
        double[] o = MecanumDrive.toOrientationRad(new YawPitchRollAngles(AngleUnit.DEGREES, 90, 1, 2, 123L));
        assertEquals(Math.PI / 2, o[0], TOL);
        assertEquals(Math.toRadians(1), o[1], TOL);
        assertEquals(Math.toRadians(2), o[2], TOL);
    }

    /** Situation: the SDK's failed read (0 angles, acquisition time 0), or no read at all. Expected: all NaN. */
    @Test
    public void aFailedReadIsNaNNotZero() {
        for (YawPitchRollAngles a : new YawPitchRollAngles[]{new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0L), null}) {
            for (double v : MecanumDrive.toOrientationRad(a)) {
                assertTrue(Double.isNaN(v));
            }
        }
    }

    /** Situation: a read with an infinite yaw. Expected: all NaN. */
    @Test
    public void anInfiniteYawIsAFailedRead() {
        double[] o = MecanumDrive.toOrientationRad(new YawPitchRollAngles(AngleUnit.RADIANS, Double.POSITIVE_INFINITY, 0, 0, 5L));
        assertTrue(Double.isNaN(o[0]));
    }

    /** Situation: robot faces the driver (180 deg), then the SDK's failed read. Expected: Manual TeleOp still drives with 180 deg. */
    @Test
    public void turnedAroundAFailedReadKeeps180() {
        ImuReadGuard g = new ImuReadGuard(10, 5, 0.3);
        g.read(MecanumDrive.toOrientationRad(new YawPitchRollAngles(AngleUnit.DEGREES, 180, 0, 0, 1L))[0]);
        g.read(MecanumDrive.toOrientationRad(new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0L))[0]);
        assertEquals(Math.PI, Math.abs(g.headingRad()), TOL);
        assertEquals(1, g.failures());
    }
}
