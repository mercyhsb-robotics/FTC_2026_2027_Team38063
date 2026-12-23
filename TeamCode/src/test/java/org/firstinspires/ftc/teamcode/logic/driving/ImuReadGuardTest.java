package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;

/**
 * Tests that a failed IMU read never becomes heading 0, that a dead IMU is called LOST (Manual TeleOp then drives robot-centric),
 * and that LOST ends after enough good reads (back to field-centric only without a heading jump).
 */
public class ImuReadGuardTest {
    private static final double TOL = 1e-9;
    // Test guard: LOST after 3 failed reads in a row, back after 4 good reads in a row, a jump is more than 20 deg.
    private static final int LOST_AFTER = 3;
    private static final int BACK_AFTER = 4;
    private static final double MAX_JUMP_RAD = Math.toRadians(20.0);

    private static ImuReadGuard guard(int lostAfter) {
        return new ImuReadGuard(lostAfter, BACK_AFTER, MAX_JUMP_RAD);
    }

    /** Feeds {@code n} reads of {@code rad} (NaN = failed reads). */
    private static void reads(ImuReadGuard g, int n, double rad) {
        for (int i = 0; i < n; i++) {
            g.read(rad);
        }
    }

    /** Robot turned 180 deg, then one failed read (NaN): heading stays 180 deg, not 0; one failure counted. */
    @Test
    public void aFailedReadKeepsTheLastGoodHeading() {
        ImuReadGuard g = guard(10);
        assertTrue(g.read(Math.PI));
        assertFalse(g.read(Double.NaN));
        assertEquals(Math.PI, g.headingRad(), TOL);
        assertEquals(1, g.failures());
        assertFalse(g.lost());
    }

    /** An infinite read: counted as failed, the heading is kept. */
    @Test
    public void anInfiniteReadIsAFailedRead() {
        ImuReadGuard g = guard(10);
        g.read(1.0);
        assertFalse(g.read(Double.POSITIVE_INFINITY));
        assertEquals(1.0, g.headingRad(), TOL);
    }

    /** 3 failed reads in a row with a limit of 3: LOST after the 3rd, not before. */
    @Test
    public void tooManyFailedReadsInARowMeansLost() {
        ImuReadGuard g = guard(3);
        g.read(0.5);
        g.read(Double.NaN);
        g.read(Double.NaN);
        assertFalse(g.lost());
        g.read(Double.NaN);
        assertTrue(g.lost());
        assertEquals(0.5, g.headingRad(), TOL);
    }

    /** Failed reads with good reads in between: the streak restarts, so never LOST; all failures counted. */
    @Test
    public void aGoodReadRestartsTheStreak() {
        ImuReadGuard g = guard(3);
        for (int i = 0; i < 5; i++) {
            g.read(Double.NaN);
            g.read(Double.NaN);
            g.read(0.1 * i);
        }
        assertFalse(g.lost());
        assertEquals(10, g.failures());
    }

    /**
     * A short outage, then good reads: never LOST, never "just back", heading follows the good reads; field-centric is never turned off.
     */
    @Test
    public void aShortOutageThenGoodReadsIsNeverLost() {
        ImuReadGuard g = guard(LOST_AFTER);
        g.read(1.0);
        reads(g, LOST_AFTER - 1, Double.NaN);
        assertFalse(g.lost());
        assertEquals(1.0, g.headingRad(), TOL);
        for (int i = 0; i < 10; i++) {
            assertTrue(g.read(1.0 + 0.01 * i));
            assertFalse(g.lost());
            assertFalse(g.justBack());
        }
        assertEquals(1.09, g.headingRad(), TOL);
        assertFalse(g.jumped());
    }

    /** LOST until the 4th good read in a row, "just back" for that read only, no jump, so field-centric comes back. */
    @Test
    public void aLongOutageThenRecovery() {
        ImuReadGuard g = guard(LOST_AFTER);
        g.read(0.5);
        reads(g, 50, Double.NaN);
        assertTrue(g.lost());
        reads(g, BACK_AFTER - 1, 0.6);
        assertTrue("still LOST before enough good reads", g.lost());
        g.read(0.6);
        assertFalse(g.lost());
        assertTrue(g.justBack());
        assertFalse(g.jumped());
        assertTrue(g.backToFieldCentric(true));
        assertFalse(g.backToFieldCentric(false));
        g.read(0.6);
        assertFalse("just back lasts one read", g.justBack());
        assertFalse(g.backToFieldCentric(true));
        assertEquals(50, g.failures());
    }

    /** LOST, then good reads with a failed read in the middle: the good-read count restarts, so still LOST. */
    @Test
    public void aFailedReadRestartsTheGoodReadCount() {
        ImuReadGuard g = guard(LOST_AFTER);
        reads(g, LOST_AFTER, Double.NaN);
        reads(g, BACK_AFTER - 1, 0.0);
        g.read(Double.NaN);
        reads(g, BACK_AFTER - 1, 0.0);
        assertTrue(g.lost());
        g.read(0.0);
        assertFalse(g.lost());
    }

    /** LOST ends, but jumped, so field-centric does NOT come back by itself. Zeroing the heading clears the jump. */
    @Test
    public void aRecoveryWithAHeadingJumpStaysRobotCentric() {
        ImuReadGuard g = guard(LOST_AFTER);
        g.read(0.5);
        reads(g, LOST_AFTER, Double.NaN);
        reads(g, BACK_AFTER, 0.0);
        assertFalse(g.lost());
        assertTrue(g.justBack());
        assertTrue(g.jumped());
        assertFalse(g.backToFieldCentric(true));
        g.zeroed();
        assertFalse(g.jumped());
    }

    /** Heading 3.1 rad, LOST, back at -3.1 rad (only about 5 deg apart across +-180): not a jump. */
    @Test
    public void aJumpIsMeasuredTheShortWayRound() {
        ImuReadGuard g = guard(LOST_AFTER);
        g.read(3.1);
        reads(g, LOST_AFTER, Double.NaN);
        reads(g, BACK_AFTER, -3.1);
        assertTrue(g.justBack());
        assertFalse(g.jumped());
    }

    /** Heading 2 rad, the driver zeroes it, then a read fails: the kept heading is 0, not the old 2 rad. */
    @Test
    public void zeroingResetsTheKeptHeading() {
        ImuReadGuard g = guard(10);
        g.read(2.0);
        g.zeroed();
        g.read(Double.NaN);
        assertEquals(0.0, g.headingRad(), TOL);
    }

    /** The shipped limits and bad ones go through ConstantsCheck: shipped passes, 0 and 500 reads fail, 0 and 200 deg fail. */
    @Test
    public void theLimitsAreChecked() {
        ConstantsCheck.Report ok = new ConstantsCheck.Report();
        ConstantsCheck.checkImuLostAfter(ok, BioBuzzConstants.Driving.IMU_LOST_AFTER_FAILED_READS);
        ConstantsCheck.checkImuBack(ok, BioBuzzConstants.Driving.IMU_BACK_AFTER_GOOD_READS, BioBuzzConstants.Driving.IMU_BACK_MAX_JUMP_DEG);
        assertTrue(ok.errors.toString(), ok.errors.isEmpty());
        for (int bad : new int[]{0, 500}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkImuLostAfter(r, bad);
            assertEquals(1, r.errors.size());
            ConstantsCheck.Report back = new ConstantsCheck.Report();
            ConstantsCheck.checkImuBack(back, bad, 20.0);
            assertEquals(1, back.errors.size());
        }
        for (double badDeg : new double[]{0.0, 200.0}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkImuBack(r, 25, badDeg);
            assertEquals(1, r.errors.size());
        }
    }

    /** The shipped limit: about 1 s of loops (40 to 100 reads at 10 to 25 ms a loop), not the old 10 (0.2 s). */
    @Test
    public void theShippedLimitIsAboutOneSecond() {
        int n = BioBuzzConstants.Driving.IMU_LOST_AFTER_FAILED_READS;
        assertTrue("IMU_LOST_AFTER_FAILED_READS = " + n, n >= 40 && n <= 100);
    }
}
