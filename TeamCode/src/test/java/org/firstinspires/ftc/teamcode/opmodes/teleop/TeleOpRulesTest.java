package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ShootWorld;

/** BioBuzzRobot's small rules: sticks, assists, the HIVE fill of an RT press and AUTO's shovel. */
public class TeleOpRulesTest {
    private static final double EPS = 1e-9;
    private static final AutoShootController.State IDLE = AutoShootController.State.IDLE;
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;
    private static final AutoShootController.State FEED = AutoShootController.State.FEED;

    // ---- sticks

    /** A centered stick is 0 even with no dead zone, never 0/0 = NaN (NaN would reach the motors). */
    @Test
    public void noDeadZoneCenteredStickIsZero() {
        assertEquals(0.0, TeleOpRules.deadbandScale(0.0, 0.0), 0.0);
        assertEquals(1.0, TeleOpRules.deadbandScale(0.5, 0.0), EPS);
        assertEquals(0.0, TeleOpRules.deadbandScale(0.04, 0.05), 0.0);
        assertEquals(1.0, TeleOpRules.deadbandScale(1.0, 0.05), EPS);
    }

    @Test
    public void theDriveKeepsItsPowerAndTheTurnGetsTheRest() {
        assertArrayEquals("less than full power: unchanged", new double[]{0.5, 0.0, 0.4}, TeleOpRules.driveFirst(0.5, 0.0, 0.4, 0.3), EPS);
        assertArrayEquals("the kept share of the turn", new double[]{0.7, 0.0, -0.3}, TeleOpRules.driveFirst(1.0, 0.0, -1.0, 0.3), EPS);
        assertArrayEquals("what the drive leaves", new double[]{0.6, 0.0, 0.4}, TeleOpRules.driveFirst(0.6, 0.0, 1.0, 0.3), EPS);
        assertArrayEquals("kept share 1: the wheels scale both", new double[]{1.0, 0.0, 1.0}, TeleOpRules.driveFirst(1.0, 0.0, 1.0, 1.0), EPS);
    }

    @Test
    public void neverAsksMoreThanAWheelHas() {
        for (double f = -1; f <= 1; f += 0.25) {
            for (double s = -1; s <= 1; s += 0.25) {
                for (double t = -1; t <= 1; t += 0.25) {
                    assertTrue(sum(TeleOpRules.driveFirst(f, s, t, 0.3)) <= 1.0 + EPS);
                }
            }
        }
    }

    /** Field-centric, robot turned 45 deg, full stick and full turn: rotate first, then mix, so the turn keeps its share. */
    @Test
    public void theTurnShareIsKeptAfterTheFieldCentricTurn() {
        double[] sticks = {1.0, 0.0, 1.0, 1.0};
        TeleOpRules.rotateToField(sticks, Math.toRadians(45.0));
        TeleOpRules.mixTurn(sticks, 0.3);
        assertEquals(0.3, sticks[2], EPS);
        assertEquals(1.0, sum(sticks), 1e-6);

        double[] wrongOrder = {1.0, 0.0, 1.0, 1.0};
        TeleOpRules.mixTurn(wrongOrder, 0.3);
        TeleOpRules.rotateToField(wrongOrder, Math.toRadians(45.0));
        assertTrue("the other order asks for more than full power", sum(wrongOrder) > 1.2);
    }

    private static double sum(double[] m) {
        return Math.abs(m[0]) + Math.abs(m[1]) + Math.abs(m[2]);
    }

    /** The "Sticks" line says what the sticks really do. */
    @Test
    public void theSticksLine() {
        String mode = Button.DPAD_RIGHT.shortLabel();
        String view = Button.BACK.shortLabel();
        assertEquals("robot-centric, LEGACY (" + Button.LEFT_BUMPER.shortLabel() + " slow)", sticks(true, true, false, false, false));
        assertEquals("FIELD; hold " + view + ": set heading", sticks(false, true, false, false, false));
        assertEquals("FIELD (" + mode + " robot)", sticks(false, true, false, true, false));
        assertEquals("robot-centric (assist)", sticks(false, true, true, true, false));
        assertEquals("robot-centric: Pinpoint NOT READY", sticks(false, true, false, true, true));
        assertEquals("robot (" + mode + " field)", sticks(false, false, false, true, false));
        assertEquals("robot-centric anyway: no Pinpoint note", "robot (" + mode + " field)", sticks(false, false, false, true, true));
    }

    private static String sticks(boolean legacy, boolean fieldCentric, boolean assist, boolean headingKnown, boolean pinpointLost) {
        return TeleOpRules.sticksLine(legacy, fieldCentric, assist, headingKnown, pinpointLost, Button.DPAD_RIGHT, Button.BACK,
                Button.LEFT_BUMPER);
    }

    // ---- assists

    /** The slow hub IMU read is skipped only while auto-aim aligns or feeds and the heading does not need it. */
    @Test
    public void theImuIsSkippedOnlyWhileAiming() {
        for (AutoShootController.State st : AutoShootController.State.values()) {
            assertEquals(st.name(), st == ALIGN || st == FEED, TeleOpRules.skipImuRead(st, false));
            assertFalse(st.name(), TeleOpRules.skipImuRead(st, true));
        }
        assertFalse(TeleOpRules.skipImuRead(null, false));
    }

    /** RT held while the shovel is out stays blocked until it is let go; a new press works. */
    @Test
    public void heldThroughBusyNeedsANewPress() {
        assertTrue(TeleOpRules.blockedUntilRelease(true, false, true));
        assertTrue("still held after busy ended", TeleOpRules.blockedUntilRelease(true, true, false));
        assertFalse(TeleOpRules.blockedUntilRelease(false, true, false));
        assertFalse("a new press works", TeleOpRules.blockedUntilRelease(true, false, false));
    }

    /** LT with no field pose puts the shovel out by hand: busy, so RT and park must not swing it in. */
    @Test
    public void theHandShovelIsBusy() {
        FlowerAssist a = new FlowerAssist(new AllianceField(new FieldModel(), Alliance.RED), FlowerAssist.Config.fromConstants());
        assertFalse(TeleOpRules.flowerBusy(a));
        a.update(new FlowerAssist.Inputs());
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.nowSec = 0.02;
        in.held = true;
        a.update(in);
        assertEquals(FlowerAssist.State.HAND, a.state());
        assertTrue(TeleOpRules.flowerBusy(a));
        assertFalse(TeleOpRules.flowerBusy(null));
    }

    /** An AprilTag reset would move a planned hold spot, but not a "stay here" one or the camera's steering. */
    @Test
    public void tagResetOnlyWhenItKeepsTheRobotStill() {
        AutoShootController.Outputs out = new AutoShootController.Outputs();
        out.driveMode = AutoShootController.DriveMode.HOLD;
        assertFalse("planned spot would move", TeleOpRules.tagResetKeepsHold(out));
        out.holdInPlace = true;
        assertTrue(TeleOpRules.tagResetKeepsHold(out));
        out.driveMode = AutoShootController.DriveMode.MANUAL;
        out.holdInPlace = false;
        assertTrue(TeleOpRules.tagResetKeepsHold(out));
        assertTrue(TeleOpRules.tagResetKeepsHold(null));
    }

    /** RT held 12 s on the simulated robot with 4 POLLEN: the intake runs exactly while the feeder feeds, and stops when RT is let go. */
    @Test
    public void autoScoreRunsTheIntakeOnlyWhileTheFeederFeeds() {
        ShootWorld s = new ShootWorld(Alliance.RED, Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90));
        s.ctrlCfg.feedUntilRelease = true;
        s.held = true;
        double intakeSec = 0.0;
        while (s.t < 12.0) {
            s.step();
            boolean on = TeleOpRules.autoScoreIntakeOn(s.last);
            assertEquals("at " + s.t + " s (" + s.last.state + ")", s.last.state == FEED && s.last.feederOn, on);
            intakeSec += on ? ShootWorld.DT : 0.0;
        }
        assertEquals("all 4 fired", 4, s.shotsFired);
        assertTrue("the intake pushed while it fed", intakeSec > 0.0);
        s.held = false;
        s.step();
        assertEquals(IDLE, s.controller.state());
        assertFalse(TeleOpRules.autoScoreIntakeOn(s.last));

        AutoShootController.Outputs out = new AutoShootController.Outputs();
        out.state = FEED;
        assertFalse("between balls", TeleOpRules.autoScoreIntakeOn(out));
        out.state = ALIGN;
        out.feederOn = true;
        assertFalse("not in FEED", TeleOpRules.autoScoreIntakeOn(out));
        assertFalse("RT up", TeleOpRules.autoScoreIntakeOn(null));
    }

    // ---- HIVE fill

    /** An RT press fires 2, the camera sees the tip, 1 more is fired: only that one counts for the new UP cell. */
    @Test
    public void shotsBeforeATipDoNotCountForTheNewCell() {
        int[] p = HiveFillTracker.pressShots(false, FEED, IDLE, 0, 0, 0);
        p = HiveFillTracker.pressShots(false, FEED, FEED, 2, p[0], p[1]);
        p = HiveFillTracker.pressShots(true, FEED, FEED, 2, p[0], p[1]);
        p = HiveFillTracker.pressShots(false, FEED, FEED, 3, p[0], p[1]);
        assertEquals("for the new cell", 1, p[0] - p[1]);
        p = HiveFillTracker.pressShots(false, IDLE, FEED, 0, p[0], p[1]);
        assertEquals("let go: kept for the count", 1, p[0] - p[1]);
        p = HiveFillTracker.pressShots(false, FEED, IDLE, 1, p[0], p[1]);
        assertArrayEquals("a new press starts from 0", new int[]{1, 0}, p);
    }

    // ---- AUTO's shovel

    /** The first read after PLAY can still be AUTO's old pose: that jump is no back-out, only real driving (1 in per loop here) counts. */
    @Test
    public void aStaleFirstReadIsNotABackOut() {
        double need = AutoShovelHold.backOutIn();
        Pose2 stale = new Pose2(60.0, 30.0, 0.0);
        Pose2 start = AutoShovelHold.backOutStart(null, null, stale);
        Pose2 now = new Pose2(0.0, 0.0, 0.0);
        start = AutoShovelHold.backOutStart(start, stale, now);
        assertTrue("the jump is not a back-out", now.distanceTo(start) < need);
        int loops = 0;
        while (now.distanceTo(start) < need) {
            Pose2 last = now;
            now = new Pose2(now.x - 1.0, 0.0, 0.0);
            start = AutoShovelHold.backOutStart(start, last, now);
            loops++;
        }
        assertEquals((int) Math.ceil(need), loops);
        assertNull(AutoShovelHold.backOutStart(null, null, null));
    }

    @Test
    public void autoShovelBackOutIsTheClearGap() {
        assertTrue(AutoShovelHold.backOutIn() >= BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN - EPS);
        assertEquals(BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN
                + Math.max(0.0, BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN - BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN),
                AutoShovelHold.backOutIn(), EPS);
    }
}
