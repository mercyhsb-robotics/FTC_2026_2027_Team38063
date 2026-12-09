package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayDeque;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;

/**
 * The FLOWER wiggle on a drive that acts like a real one: the robot speeds up and slows down (it does not jump to a speed), the
 * odometry pose is a few loops old, small wheel powers do not move, and a strafe drifts it toward or away from the wall and turns it.
 * Robot reports: a figure 8 (2026-12-04); then (2026-12-09) a circle or square instead of side to side, and a release that was off
 * front, back, left or right, different each run. Causes: the old slide rule (at least 0.25 power until inside 0.4 in) overshot each
 * slide about 1.4 in, and its forward hold (at most 0.15) let a strafe drift the robot 2 in and turn it 4 deg. The wiggle now uses
 * {@link FlowerSeat#wiggle()}: it brakes near each end and holds the wall line firmly. Checked at all 4 FLOWERS, both wheels, both
 * alliances, so the motion is the same on every wall.
 */
public class FlowerSlideLoopSimTest {
    /** Loop time (s), and how many loops old the pose is (Pinpoint plus the loop: 60 ms). */
    private static final double DT = 0.02;
    private static final int LAG_LOOPS = 3;
    /** Time (s) the robot takes to reach about 2/3 of a new speed. */
    private static final double TAU_SEC = 0.15;
    /** Speed at full power: forward and sideways (in/s), turning (rad/s). */
    private static final double TOP_FORWARD_IN_S = 50.0;
    private static final double TOP_STRAFE_IN_S = 40.0;
    private static final double TOP_TURN_RAD_S = 5.0;
    /** A wheel power under this (0-1) does not turn the wheel. */
    private static final double WHEEL_DEADZONE = 0.06;
    /** The wiggle may start up to 1.0 in off its start pose: here short of or past the wall line (in). */
    private static final double SHORT_OF_LINE_IN = 0.7;
    private static final double PAST_LINE_IN = 0.5;
    /** Speed (in/s) still driving in when the wiggle starts short of the line. */
    private static final double APPROACH_SPEED_IN_S = 8.0;

    /** A slide rule: power {forward, strafe, turn} toward {@code target} at time {@code t} (s). */
    private interface Law {
        double[] power(double t, Pose2 pose, Pose2 target, double toleranceIn);
    }

    /** What one wiggle did. */
    private static final class Run {
        int cycles;
        boolean failed;
        boolean finished;
        /** Inches moved toward/away from the wall, and along it (the slides), by the turn center. */
        double forwardTravelIn;
        double sidewaysTravelIn;
        /** Lowest and highest distance (in) off the wall line after the first second (the start error is fixed by then). */
        double lowIn = Double.POSITIVE_INFINITY;
        double highIn = Double.NEGATIVE_INFINITY;
        /** Farthest (in) past the start pose away from the ball, and past the pushed pose into it (overshoot). */
        double pastStartIn;
        double pastPushedIn;
        /** Largest turn away from the start heading (deg). */
        double turnDeg;

        double spreadIn() {
            return highIn - lowIn;
        }

        String text() {
            return String.format(Locale.ROOT, "%d cycles, forward/back %.1f in for %.1f in sideways, %.2f in spread off the wall line, "
                            + "overshoot %.2f in past the start and %.2f in past the push, turned %.1f deg",
                    cycles, forwardTravelIn, sidewaysTravelIn, spreadIn(), pastStartIn, pastPushedIn, turnDeg);
        }
    }

    private static FlowerPress press(Alliance a, int flower, IntakeWheel w) {
        return FlowerPress.plan(new AllianceField(new FieldModel(), a), flower, w, 4);
    }

    /** The new rule: a fresh {@link FlowerSeat#wiggle()} for one wiggle. */
    private static Law newLaw() {
        final FlowerSeat s = FlowerSeat.wiggle();
        return s::power;
    }

    /** Runs one whole wiggle from {@code startOffIn} short of the wall line (negative = past it); a strafe drifts it forward {@code drift} and turns it {@code yaw}. */
    private static Run wiggle(FlowerPress p, Law law, double startOffIn, double drift, double yaw) {
        Pose2 start = p.start;
        double c = Math.cos(start.heading);
        double s = Math.sin(start.heading);
        double x = start.x - startOffIn * c;
        double y = start.y - startOffIn * s;
        double h = start.heading;
        double vf = startOffIn > 0.0 ? APPROACH_SPEED_IN_S : 0.0;   // robot frame speeds (in/s, rad/s)
        double vl = 0.0;
        double w = 0.0;
        ArrayDeque<Pose2> seen = new ArrayDeque<Pose2>();
        for (int i = 0; i <= LAG_LOOPS; i++) {   // the oldest of these is LAG_LOOPS loops older than the newest
            seen.add(new Pose2(x, y, h));
        }
        FlowerWiggleSequence seq = new FlowerWiggleSequence(p, 0.0);
        Run r = new Run();
        // along the slide: + toward the pushed pose
        double slideLen = start.distanceTo(p.pushed);
        double ux = (p.pushed.x - start.x) / slideLen;
        double uy = (p.pushed.y - start.y) / slideLen;
        double lastDepth = start.forwardOf(x, y);
        double lastSide = start.leftOf(x, y);
        for (double t = 0.0; t < 30.0 && !seq.finished(); t += DT) {
            Pose2 odo = seen.peekFirst();
            FlowerWiggleSequence.Command cmd = seq.update(t, odo);
            if (seq.finished()) {
                break;
            }
            double[] pw = law.power(t, odo, cmd.hold, BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN);
            // Mecanum wheel powers, scaled into -1..1, small ones do nothing; then back to forward, strafe, turn.
            double f = pw[0];
            double l = pw[1];
            double tn = pw[2];
            double[] wheel = {f - l - tn, f + l - tn, f + l + tn, f - l + tn};
            double most = 1.0;
            for (double v : wheel) {
                most = Math.max(most, Math.abs(v));
            }
            for (int k = 0; k < wheel.length; k++) {
                wheel[k] = Math.abs(wheel[k] / most) < WHEEL_DEADZONE ? 0.0 : wheel[k] / most;
            }
            double fe = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) / 4.0;
            double le = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) / 4.0;
            double te = (-wheel[0] - wheel[1] + wheel[2] + wheel[3]) / 4.0;
            double vfWant = fe * TOP_FORWARD_IN_S + drift * vl;
            double vlWant = le * TOP_STRAFE_IN_S;
            double wWant = te * TOP_TURN_RAD_S + yaw * vl;
            vf += (vfWant - vf) * DT / TAU_SEC;
            vl += (vlWant - vl) * DT / TAU_SEC;
            w += (wWant - w) * DT / TAU_SEC;
            x += (vf * Math.cos(h) - vl * Math.sin(h)) * DT;
            y += (vf * Math.sin(h) + vl * Math.cos(h)) * DT;
            h = Angles.normalize(h + w * DT);
            seen.addLast(new Pose2(x, y, h));
            seen.pollFirst();
            double depth = start.forwardOf(x, y);
            double side = start.leftOf(x, y);
            r.forwardTravelIn += Math.abs(depth - lastDepth);
            r.sidewaysTravelIn += Math.abs(side - lastSide);
            lastDepth = depth;
            lastSide = side;
            double along = (x - start.x) * ux + (y - start.y) * uy;
            r.pastStartIn = Math.max(r.pastStartIn, -along);
            r.pastPushedIn = Math.max(r.pastPushedIn, along - slideLen);
            r.turnDeg = Math.max(r.turnDeg, Math.abs(Math.toDegrees(Angles.error(start.heading, h))));
            if (t > 1.0) {
                r.lowIn = Math.min(r.lowIn, depth);
                r.highIn = Math.max(r.highIn, depth);
            }
        }
        r.cycles = seq.cyclesDone();
        r.failed = seq.failed();
        r.finished = seq.finished();
        return r;
    }

    /**
     * Situation: whole wiggles at EVERY FLOWER (all 4 walls), both wheels, both alliances, starting on the wall line, 0.7 in short of it
     * (still driving in) or 0.5 in past it, with a strafe that drifts the robot 0, 0.1 or 0.3 in/s per in/s toward the wall (or away)
     * and turns it.
     * Expected: every cycle is done; each slide stops within 0.5 in past its ends (no overshoot); after the first second the robot stays
     * within 0.8 in of one line along the wall (plus the drift share: 1.1 in at the strongest) and turns under 3.5 deg; forward/back is a small part of the move (a little more against a
     * strong drift: the corrections). The same on every wall.
     */
    @Test
    public void eachSlideIsTheSameStraightSideToSideMoveAtEveryFlower() {
        int runs = 0;
        for (Alliance a : Alliance.values()) {
            for (int flower = 0; flower < 4; flower++) {
                for (IntakeWheel wh : new IntakeWheel[] {IntakeWheel.LEFT, IntakeWheel.RIGHT}) {
                    FlowerPress p = press(a, flower, wh);
                    if (!p.reaches()) {
                        continue;
                    }
                    for (double off : new double[] {0.0, SHORT_OF_LINE_IN, -PAST_LINE_IN}) {
                        for (double drift : new double[] {0.0, 0.1, 0.3, -0.3}) {
                            double yaw = drift * 0.1;
                            Run r = wiggle(p, newLaw(), off, drift, yaw);
                            String what = String.format(Locale.ROOT, "%s FLOWER %d %s wheel, %.1f in off the line, drift %.1f: %s",
                                    a, flower + 1, wh, off, drift, r.text());
                            assertTrue(what + ": finished", r.finished);
                            assertFalse(what + ": no slide gave up", r.failed);
                            assertEquals(what, p.cycles, r.cycles);
                            assertTrue(what + ": overshoot past the start", r.pastStartIn <= 0.5);
                            assertTrue(what + ": overshoot past the push", r.pastPushedIn <= 0.5);
                            // a strong strafe drift pushes the robot a little off the line before the hold pulls it back
                            assertTrue(what + ": stays on one line along the wall", r.spreadIn() <= 0.8 + Math.abs(drift));
                            assertTrue(what + ": stays square to the wall", r.turnDeg <= 3.5);
                            // holding the line against a strong drift takes small forward/back corrections: allow more for a stronger drift
                            double share = 0.25 + 0.5 * Math.abs(drift);
                            assertTrue(what + ": forward/back is a small part of the move", r.forwardTravelIn <= share * r.sidewaysTravelIn);
                            runs++;
                        }
                    }
                }
            }
        }
        assertTrue("every FLOWER has a wheel that reaches: " + runs, runs >= 2 * 4 * 3 * 4);
    }

    /**
     * Situation: the same drive with the OLD slide rule ({@link FlowerSlide#power}: at least 0.25 sideways until inside 0.4 in), with a
     * 0.3 strafe drift.
     * Expected: it overshoots a slide end by more than 1 in: the circle or square the robot showed. This proves this drive can show it.
     */
    @Test
    public void theOldSlideRuleOvershootsOnTheSameDrive() {
        FlowerPress p = press(Alliance.RED, 0, IntakeWheel.RIGHT);
        if (!p.reaches()) {
            p = press(Alliance.RED, 0, IntakeWheel.LEFT);
        }
        Run r = wiggle(p, (t, pose, target, tol) -> FlowerSlide.power(pose, target, tol), 0.0, 0.3, 0.03);
        assertTrue(r.text(), Math.max(r.pastStartIn, r.pastPushedIn) > 1.0);
    }

    /**
     * Situation: the same drive, but the slides use forward power with a least value past the tolerance (the drive-in rule,
     * {@link FlowerSlide#approachPower}, which is what the wiggle used before 2026-12-04), starting 0.7 in short of the wall line.
     * Expected: the robot swings toward and away from the wall about half as far as it slides, more than 1.5 in each way:
     * the figure 8 the robot showed. This proves the drive in this test can show the problem.
     */
    @Test
    public void aForwardPushAsStrongAsTheSlideLoopsOnTheSameDrive() {
        FlowerPress p = press(Alliance.RED, 0, IntakeWheel.RIGHT);
        if (!p.reaches()) {
            p = press(Alliance.RED, 0, IntakeWheel.LEFT);
        }
        Run r = wiggle(p, (t, pose, target, tol) -> FlowerSlide.approachPower(pose, target, tol), SHORT_OF_LINE_IN, 0.0, 0.01);
        assertTrue(r.text(), r.forwardTravelIn > 0.4 * r.sidewaysTravelIn);
        assertTrue(r.text(), r.spreadIn() > 1.5);
    }
}
