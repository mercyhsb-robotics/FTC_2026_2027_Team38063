package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The TeleOp camera aim on a robot with real delays: the image is 60-100 ms old when it arrives, the drive command reaches the wheels one
 * loop late, and a slow turn command does not turn the robot at all (stiction). Today's robot report: the aim hunted left-right at the
 * aim point. These tests check that the camera aim settles without hunting and still shoots.
 */
public class CameraAimDelaySimTest {
    private static final AutoShootController.State ALIGN = AutoShootController.State.ALIGN;
    private static final AutoShootController.State FEED = AutoShootController.State.FEED;
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;
    /** Stiction (rad/s): a turn command below about 0.08 power does not turn the simulated robot (TURN_MIN_POWER 0.10 does). */
    private static final double STICTION_RAD_S = 0.25;

    /** A world whose camera frames can claim to be brand new (age 0), which switches the controller's delay fix off. */
    private static final class World extends ShootWorld {
        boolean hideFrameAge;
        /** Count swings back past the aim point (true aim error out of the dead band, on the other side from last time). */
        boolean trackSwings;
        int swings;
        private int side;

        World(Pose2 start) {
            super(Alliance.RED, start, false);
        }

        @Override
        public void step() {
            super.step();
            double aim = trueAimDeg(this, pose());
            if (trackSwings && held && Math.abs(aim) > BioBuzzConstants.CameraServo.AIM_DEADBAND_DEG) {
                int sign = aim > 0.0 ? 1 : -1;
                if (side != 0 && sign != side) {
                    swings++;
                }
                side = sign;
            }
        }

        @Override
        public VisionFrame makeFrame() {
            VisionFrame f = super.makeFrame();
            return hideFrameAge ? new VisionFrame(f.status, f.newFrame, 0.0, f.nowSec, f.tags) : f;
        }
    }

    /** What one press did. */
    private static final class Result {
        String what;
        int signChanges;
        double secToFeed = Double.NaN;
        double worstAimWhileFeedingDeg;
        World s;
    }

    /** RED robot at the TeleOp start place turned {@code offDeg}, with the delays; camera-only or fused (as BioBuzzRobot). */
    private static World world(boolean fused, double latencySec, double offDeg) {
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN, AutoAimSettings.Positioning.DEFAULT_START_Y_IN,
                AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + offDeg);
        World s = new World(start);
        s.cameraLatencySec = latencySec;
        s.commandDelayTicks = 1;
        s.minTurnRateRadS = STICTION_RAD_S;
        if (fused) {
            s.ctrlCfg.fused = true;
            s.ctrlCfg.cameraOnly = false;
            s.ctrlCfg.visionTrim = false;
            s.ctrlCfg.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
            s.ctrlCfg.servoLeashMoveIn = Double.POSITIVE_INFINITY;
        } else {
            s.ctrlCfg.cameraOnly = true;
        }
        s.step();                 // one loop with the button up, as at PLAY
        return s;
    }

    /** True aim error (deg, counter-clockwise +) of {@code p} at the UP cell. */
    private static double trueAimDeg(ShootWorld s, Pose2 p) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return Math.toDegrees(ShotGeometry.aimError(p, BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY));
    }

    /**
     * Presses and holds until DONE or FAULT. Counts the camera turn's sign changes after the TRUE aim error first gets inside the servo's
     * dead band (each change = one swing back), the time to FEED, and the worst true aim error while the feeder ran.
     */
    private static Result press(World s, String what) {
        Result r = new Result();
        r.what = what;
        r.s = s;
        s.held = true;
        double pressAt = s.t;
        boolean entered = false;
        int lastSign = 0;
        while (s.t < pressAt + 15.0 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            double aim = trueAimDeg(s, s.pose());
            entered |= Math.abs(aim) < BioBuzzConstants.CameraServo.AIM_DEADBAND_DEG;
            double turn = s.last.driveMode == AutoShootController.DriveMode.ROBOT ? s.last.cmdTurn : 0.0;
            if (Math.abs(turn) > 1e-6) {
                int sign = turn > 0.0 ? 1 : -1;
                if (entered && lastSign != 0 && sign != lastSign) {
                    r.signChanges++;
                }
                lastSign = sign;
            }
            if (Double.isNaN(r.secToFeed) && s.controller.state() == FEED) {
                r.secToFeed = s.t - pressAt;
            }
            if (s.last.feederOn) {
                r.worstAimWhileFeedingDeg = Math.max(r.worstAimWhileFeedingDeg, Math.abs(aim));
            }
        }
        return r;
    }

    /**
     * Situation: camera-only and fused (BioBuzzRobot), images 60 and 100 ms old, commands one loop late, stiction; the robot starts 3, 8
     * and 20 deg off either way. Expected: at most ONE turn sign change after the aim first gets inside the dead band (no hunting), FEED
     * well before the ALIGN time-out (aimed for real, not by the time-out rule), DONE with 4 balls in the UP cell, and the feeder never
     * runs while the aim is outside the shot tolerance.
     */
    @Test
    public void withCameraDelayAndStictionTheAimSettlesWithoutHuntingAndShoots() {
        for (boolean fused : new boolean[]{false, true}) {
            for (double latency : new double[]{0.06, 0.10}) {
                for (double off : new double[]{3.0, -3.0, 8.0, -8.0, 20.0, -20.0}) {
                    String what = (fused ? "fused" : "camera-only") + ", image " + latency + " s old, " + off + " deg off";
                    Result r = press(world(fused, latency, off), what);
                    assertTrue(what + ": " + r.signChanges + " turn sign changes after reaching the dead band", r.signChanges <= 1);
                    assertTrue(what + ": FEED after " + r.secToFeed + " s", r.secToFeed < AutoAimSettings.AutoShoot.ALIGN_TIMEOUT_SEC);
                    assertEquals(what + ": " + r.s.last.message, DONE, r.s.controller.state());
                    assertEquals(what, 4, r.s.shotsIntoUpCell);
                    assertEquals(what, 0, r.s.badShots);
                    assertTrue(what + ": aim while feeding " + r.worstAimWhileFeedingDeg + " deg",
                            r.worstAimWhileFeedingDeg <= AutoAimSettings.AutoShoot.SHOT_HEADING_TOL_DEG);
                }
            }
        }
    }

    /**
     * Situation: the same robot with 100 ms old images, but every frame claims to be brand new, so the controller cannot take off the
     * turn made since the image, and no coast time (TURN_COAST_SEC 0): the behaviour before the fix. Expected: it hunts (2 or more turn
     * sign changes): the simulation can see the robot's problem, so the test above means something.
     */
    @Test
    public void withoutTheDelayFixTheSameRobotHunts() {
        int worst = 0;
        for (double off : new double[]{8.0, -8.0, 20.0}) {
            World s = world(false, 0.10, off);
            s.hideFrameAge = true;
            s.ctrlCfg.servo.turnCoastSec = 0.0;
            worst = Math.max(worst, press(s, "no delay fix, " + off + " deg off").signChanges);
        }
        assertTrue("turn sign changes without the delay fix: " + worst, worst >= 2);
    }

    /**
     * Situation: 100 ms old images, the robot turning toward the aim point. Expected (sign convention): the aim error the servo acts on
     * is the camera's minus the turn made since the image, so it is SMALLER than the image's error and close to the true error now.
     */
    @Test
    public void theTurnUsesTheAimErrorNowNotTheOneInTheImage() {
        World s = world(false, 0.10, 15.0);
        s.held = true;
        int checked = 0;
        while (s.t < 3.0 && checked < 5) {
            s.step();
            double servoErr = s.controller.servoAimErrorDeg();
            if (Double.isNaN(servoErr) || Math.abs(s.omega) < 0.2) {
                continue;                       // only while the camera steers and the robot really turns
            }
            double ageSec = s.cameraLatencySec + (s.t - s.lastFrameAt);
            double inImage = trueAimDeg(s, s.poseAgo(ageSec));
            double now = trueAimDeg(s, s.poseAgo(0.0));          // the pose the controller saw this loop
            if (Math.abs(inImage - now) < 0.5) {
                continue;                       // too little turn since the image to tell
            }
            assertTrue("turning toward the aim point: the error shrinks, image " + inImage + " servo " + servoErr,
                    Math.abs(servoErr) < Math.abs(inImage) && Math.signum(servoErr) == Math.signum(inImage));
            assertEquals("the servo's error is the error now", now, servoErr, 0.5);
            checked++;
        }
        assertTrue("checked " + checked + " loops", checked >= 3);
    }

    /**
     * Situation: a robot that turns 3 times as fast (3 x MAX_OMEGA), images 80 ms old, commands one loop late, stiction. Its
     * TURN_MIN_POWER is set to a third, so its slowest turn is the same as today's robot (at 0.10 it would hunt at that power whatever
     * the coast time), and TURN_COAST_SEC is set to the simulated drive lag (0.12 s).
     * Expected: at most ONE swing back past the aim point (out of the dead band on the other side), DONE with 4 balls, and the feeder
     * never runs outside the shot tolerance. With no coast time the same robot swings back twice or more (the setting matters).
     */
    @Test
    public void aFastTurningRobotSettlesWithTheCoastTimeSetToItsLag() {
        int worstWithoutCoast = 0;
        for (double off : new double[]{8.0, -8.0, 20.0, -20.0}) {
            String what = "3 x turn rate, " + off + " deg off";
            World s = fastTurningWorld(off, 0.12);
            Result r = press(s, what);
            int swings = swingsBack(s);
            assertTrue(what + ": " + swings + " swings back past the aim point", swings <= 1);
            assertEquals(what + ": " + r.s.last.message, DONE, r.s.controller.state());
            assertEquals(what, 4, r.s.shotsIntoUpCell);
            assertTrue(what + ": aim while feeding " + r.worstAimWhileFeedingDeg + " deg",
                    r.worstAimWhileFeedingDeg <= AutoAimSettings.AutoShoot.SHOT_HEADING_TOL_DEG);
            World none = fastTurningWorld(off, 0.0);
            press(none, what + ", no coast time");
            worstWithoutCoast = Math.max(worstWithoutCoast, swingsBack(none));
        }
        assertTrue("swings back with no coast time: " + worstWithoutCoast, worstWithoutCoast >= 2);
    }

    /** A camera-only world (80 ms old images) for a robot that turns 3 x as fast, with the given coast time (s). */
    private static World fastTurningWorld(double offDeg, double coastSec) {
        World s = world(false, 0.08, offDeg);
        s.turnRateScale = 3.0;
        s.ctrlCfg.servo.turnMin = BioBuzzConstants.CameraServo.TURN_MIN_POWER / 3.0;
        s.ctrlCfg.servo.turnCoastSec = coastSec;
        s.trackSwings = true;
        return s;
    }

    /** Swings back past the aim point the world saw: the true aim error left the dead band on the other side. */
    private static int swingsBack(World s) {
        return s.swings;
    }

    /**
     * Situation: the robot turned 10 deg (in place) while a 100 ms old image arrived; the analyzer used this loop's heading for its
     * offsets (sticker, tag row to aim point), as on the robot. One edge tag, then every tag in view.
     * Expected: the aim error the servo acts on is the true error NOW within 0.05 deg (turning the whole camera vector instead would
     * be off by about the offsets x the turn).
     */
    @Test
    public void theAimNowTurnsOnlyTheTagsNotTheAnalyzersOffsets() {
        for (boolean oneTag : new boolean[]{true, false}) {
            for (double turnDeg : new double[]{10.0, -10.0}) {
                String what = (oneTag ? "one edge tag" : "all tags") + ", turned " + turnDeg + " deg";
                World s = world(false, 0.10, 25.0);
                s.held = true;
                while (s.t < 3.0 && Double.isNaN(s.controller.servoAimErrorDeg())) {
                    s.step();
                }
                assertEquals(what, ALIGN, s.controller.state());
                // The image: the tags as seen from here.
                Pose2 img = s.pose();
                s.t += 0.04;
                s.teleported();
                List<TagObservation> tags = s.makeFrame().tags;
                assertTrue(what + ": tags in view", !tags.isEmpty());
                CellSpec cell = s.field.cell(s.alliance, s.trueUp);
                if (oneTag) {
                    TagObservation edge = tags.get(0);
                    for (TagObservation t : tags) {
                        if (Math.abs(cell.tagOffsetAlongSticker(cell.tagIndex(t.id)))
                                > Math.abs(cell.tagOffsetAlongSticker(cell.tagIndex(edge.id)))) {
                            edge = t;
                        }
                    }
                    List<TagObservation> one = new ArrayList<TagObservation>();
                    one.add(edge);
                    tags = one;
                }
                // Loop 1: the image is brand new. Loop 2, 0.1 s later: the robot turned in place, the same image is 0.1 s old.
                update(s, img, tags, 0.0, 0.0);
                Pose2 now = new Pose2(img.x, img.y, Angles.normalize(img.heading + Math.toRadians(turnDeg)));
                update(s, now, tags, 0.10, Math.toRadians(turnDeg) / 0.10);
                assertEquals(what, ALIGN, s.controller.state());
                double trueNow = trueAimDeg(s, now);
                assertEquals(what + ": the servo's error is the error now", trueNow, s.controller.servoAimErrorDeg(), 0.05);
                // The old way (the whole camera vector turned) is visibly off, so this test can tell the two apart.
                double old = wholeVectorTurned(s, now, tags, Math.toRadians(turnDeg));
                assertTrue(what + ": turning the whole vector is off by " + (old - trueNow), Math.abs(old - trueNow) > 0.3);
            }
        }
    }

    /** One controller loop by hand: pose {@code p}, the given tags in an image {@code ageSec} old, turn rate {@code omega} (rad/s). */
    private static void update(World s, Pose2 p, List<TagObservation> tags, double ageSec, double omega) {
        s.t += ageSec > 0.0 ? ageSec : ShootWorld.DT;
        AutoShootController.Inputs in = new AutoShootController.Inputs();
        in.nowSec = s.t;
        in.shootHeld = true;
        in.pose = p;
        in.omegaRadS = omega;
        in.poseTrusted = true;
        in.flywheelTps = s.flyV;
        in.frame = new VisionFrame(VisionFrame.Status.OK, true, ageSec, s.t, tags);
        in.views = s.analyzer.analyze(s.alliance, p.heading, tags);   // this loop's heading, as on the robot
        s.controller.update(in);
    }

    /** The aim error (deg) from turning the analyzer's whole aim vector back by the turn: the math before this fix. */
    private static double wholeVectorTurned(World s, Pose2 now, List<TagObservation> tags, double turnRad) {
        double lf = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
        double ll = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
        ClusterView v = s.analyzer.analyze(s.alliance, now.heading, tags).get(0);
        double pf = lf - v.rangeIn * Math.cos(v.aimErrorRad);
        double pl = ll - v.rangeIn * Math.sin(v.aimErrorRad);
        double c = Math.cos(turnRad);
        double sn = Math.sin(turnRad);
        double vf = c * pf + sn * pl - lf;
        double vl = -sn * pf + c * pl - ll;
        return Math.toDegrees(Angles.error(Math.PI, Math.atan2(vl, vf)));
    }
}
