package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * The FLOWER assist (hold LT in BioBuzzRobot) on a simple test robot: FOLLOW drives at 20 in/s toward each point and turns to the end
 * heading; ROBOT power moves it at 40 in/s per unit of power. FLOWER 0 is on the left wall at y = 47.3 in (the robot faces the wall, heading 180 deg).
 */
public class FlowerAssistTest {
    private static final double DT = 0.02;
    private static final double FLOWER_Y = 47.281;

    private final AllianceField field = new AllianceField(new FieldModel(), Alliance.RED);

    /** A tiny robot that does what the assist says. */
    private final class Bot {
        Pose2 pose;
        double speed;
        double t;
        int next;
        List<double[]> route;
        final FlowerAssist assist = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        FlowerAssist.Outputs last;
        boolean trusted = true;
        double stick;
        boolean other;

        Bot(Pose2 start) {
            pose = start;
            step(false);              // the button is seen up once first
        }

        FlowerAssist.Outputs step(boolean held) {
            FlowerAssist.Inputs in = new FlowerAssist.Inputs();
            in.nowSec = t;
            in.held = held;
            in.otherFeatureActive = other;
            in.pose = pose;
            in.speedInS = speed;
            in.poseTrusted = trusted;
            in.stickMagnitude = stick;
            last = assist.update(in);
            move(last);
            t += DT;
            return last;
        }

        void move(FlowerAssist.Outputs o) {
            double x = pose.x;
            double y = pose.y;
            double h = pose.heading;
            if (o.driveMode == AutoShootController.DriveMode.FOLLOW) {
                if (o.waypoints != route) {
                    route = o.waypoints;
                    next = 0;
                }
                if (next < route.size()) {
                    double[] p = route.get(next);
                    double d = Math.hypot(p[0] - x, p[1] - y);
                    double s = Math.min(d, 20.0 * DT);
                    if (d > 1e-9) {
                        x += (p[0] - x) / d * s;
                        y += (p[1] - y) / d * s;
                    }
                    speed = s / DT;
                    if (d <= 0.3) {
                        next++;
                    }
                } else {
                    speed = 0.0;
                }
                double e = Angles.error(h, o.holdPose.heading);
                h += Math.max(-3.0 * DT, Math.min(3.0 * DT, e));
            } else if (o.driveMode == AutoShootController.DriveMode.ROBOT) {
                double vf = o.cmdForward * 40.0;
                double vl = o.cmdStrafe * 40.0;
                x += (vf * Math.cos(h) - vl * Math.sin(h)) * DT;
                y += (vf * Math.sin(h) + vl * Math.cos(h)) * DT;
                h += o.cmdTurn * 4.0 * DT;
                speed = Math.hypot(vf, vl);
            } else {
                speed = 0.0;
            }
            pose = new Pose2(x, y, Angles.normalize(h));
        }

        /** Holds the button up to {@code sec} seconds or until the state is {@code until}; true if it got there. */
        boolean holdUntil(FlowerAssist.State until, double sec) {
            double end = t + sec;
            while (t < end) {
                if (step(true).state == until) {
                    return true;
                }
            }
            return false;
        }
    }

    /** Situation: robot 20 in out from FLOWER 0, a little toward the audience. Expected: it picks FLOWER 0 and the wheel on that side. */
    @Test
    public void itPicksTheNearestFlowerAndTheCloserWheel() {
        FlowerAssist a = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        Pose2 below = Pose2.ofDegrees(22.0, FLOWER_Y - 8.0, 180.0);
        Pose2 above = Pose2.ofDegrees(22.0, FLOWER_Y + 8.0, 180.0);
        assertEquals(0, a.nearestFlower(below));
        FlowerPress pb = a.choose(below, 0);
        FlowerPress pa = a.choose(above, 0);
        assertNotNull(pb);
        assertNotNull(pa);
        assertTrue("the two sides use different wheels", pb.wheel != pa.wheel);
        for (IntakeWheel w : new IntakeWheel[]{IntakeWheel.LEFT, IntakeWheel.RIGHT}) {
            FlowerPress p = FlowerPress.plan(field, 0, w, 4);
            if (p.wheel == pb.wheel) {
                assertTrue("below: the closer line-up", below.distanceTo(p.lineUp) <= below.distanceTo(FlowerPress.plan(field, 0,
                        w == IntakeWheel.LEFT ? IntakeWheel.RIGHT : IntakeWheel.LEFT, 4).lineUp));
            }
        }
    }

    /** Situation: hold the button 20 in from FLOWER 0. Expected: line up, drive in, wiggle again and again with the intake on; let go = stop. */
    @Test
    public void holdingItLinesUpAndWigglesUntilLetGo() {
        Bot b = new Bot(Pose2.ofDegrees(24.0, FLOWER_Y - 6.0, 150.0));
        assertTrue("lines up", b.holdUntil(FlowerAssist.State.LINE_UP, 0.1));
        assertEquals(AutoShootController.DriveMode.FOLLOW, b.last.driveMode);
        assertFalse("lining up is not the press (the camera may still correct the pose)", b.assist.pressing());
        assertTrue("drives in: " + b.last.message, b.holdUntil(FlowerAssist.State.APPROACH, 4.0));
        assertTrue("the drive in is the press (the TeleOp freezes the camera correction)", b.assist.pressing());
        assertTrue("wiggles: " + b.last.message, b.holdUntil(FlowerAssist.State.WIGGLE, 4.0));
        assertTrue("the wiggle is the press", b.assist.pressing());
        boolean intake = false;
        boolean rumble = false;
        for (int i = 0; i < 20.0 / DT && b.last.wiggles < 2; i++) {
            FlowerAssist.Outputs o = b.step(true);
            assertEquals("still wiggling: " + o.message, FlowerAssist.State.WIGGLE, o.state);
            assertEquals(AutoShootController.DriveMode.ROBOT, o.driveMode);
            intake |= o.intakeOn;
            rumble |= o.cue == AutoShootController.Cue.DONE;
        }
        assertTrue("two wiggles in a row while held", b.last.wiggles >= 2);
        assertTrue("the intake runs in the wiggle", intake);
        assertTrue("one rumble after the first wiggle", rumble);
        assertEquals(0, b.last.flower);
        FlowerAssist.Outputs o = b.step(false);
        assertEquals(FlowerAssist.State.IDLE, o.state);
        assertEquals(AutoShootController.DriveMode.MANUAL, o.driveMode);
        assertFalse(o.intakeOn);
        assertFalse("let go: no press", b.assist.pressing());
    }

    /** Situation: no trusted field pose, or no FLOWER near. Expected: refused (the driver keeps the sticks) until let go. */
    @Test
    public void itRefusesWithoutAPoseOrFarFromAFlower() {
        Bot lost = new Bot(Pose2.ofDegrees(24.0, FLOWER_Y, 180.0));
        lost.trusted = false;
        FlowerAssist.Outputs o = lost.step(true);
        assertEquals(FlowerAssist.Fault.NO_POSE, o.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, o.driveMode);
        assertEquals(AutoShootController.Cue.FAULT, o.cue);

        Bot far = new Bot(Pose2.ofDegrees(72.0, 72.0, 0.0));
        o = far.step(true);
        assertEquals(FlowerAssist.Fault.TOO_FAR, o.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, far.step(true).driveMode);
        assertEquals(FlowerAssist.State.IDLE, far.step(false).state);
    }

    /** Situation: shoot or park is active, or the button was already held at the start. Expected: no start until a fresh press. */
    @Test
    public void itNeedsAFreshPressAndYieldsToOtherFeatures() {
        FlowerAssist a = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.held = true;
        in.pose = Pose2.ofDegrees(24.0, FLOWER_Y, 180.0);
        in.poseTrusted = true;
        assertEquals("held from the start: nothing", FlowerAssist.State.IDLE, a.update(in).state);

        Bot b = new Bot(Pose2.ofDegrees(24.0, FLOWER_Y - 6.0, 180.0));
        assertTrue(b.holdUntil(FlowerAssist.State.LINE_UP, 0.1));
        b.other = true;
        FlowerAssist.Outputs o = b.step(true);
        assertEquals(FlowerAssist.State.IDLE, o.state);
        assertTrue(o.message.contains("priority"));
        b.other = false;
        assertEquals("still held: waits for a fresh press", FlowerAssist.State.IDLE, b.step(true).state);
        b.step(false);
        assertEquals(FlowerAssist.State.LINE_UP, b.step(true).state);
    }

    /** Situation: the driver pushes the stick hard while it lines up. Expected: cancelled, the driver drives. */
    @Test
    public void aHardStickPushCancelsIt() {
        Bot b = new Bot(Pose2.ofDegrees(24.0, FLOWER_Y - 6.0, 180.0));
        assertTrue(b.holdUntil(FlowerAssist.State.LINE_UP, 0.1));
        b.stick = 1.0;
        assertTrue(b.holdUntil(FlowerAssist.State.FAULT, 1.0));
        assertEquals(FlowerAssist.Fault.DRIVER_OVERRIDE, b.last.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, b.last.driveMode);
    }

    /** Situation: the robot stands closer to the wall than the line-up spot, beside the FLOWER. Expected: the road first goes straight out. */
    @Test
    public void besideTheFlowerItBacksOutBeforeItLinesUp() {
        FlowerAssist a = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        Pose2 beside = Pose2.ofDegrees(10.0, FLOWER_Y - 14.0, 180.0);
        FlowerPress p = a.choose(beside, 0);
        List<double[]> road = a.roadTo(beside, p);
        assertEquals(2, road.size());
        assertEquals("straight out: same y", beside.y, road.get(0)[1], 1e-9);
        assertEquals("out to the line-up depth", p.lineUp.x, road.get(0)[0], 1e-6);
    }
}
