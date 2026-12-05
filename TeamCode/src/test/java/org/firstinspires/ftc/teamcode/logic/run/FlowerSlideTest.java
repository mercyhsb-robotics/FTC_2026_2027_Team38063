package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;

/**
 * {@link FlowerSlide}: the power of one wiggle slide. It must agree with {@link FlowerWiggleSequence}: where the slide stops pushing
 * sideways, the sequence calls the slide done, and every error the sequence still waits on gets enough power to move the robot.
 */
public class FlowerSlideTest {
    private static final double TOL = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
    private static final double MIN = BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER;

    private static FlowerPress press() {
        return FlowerPress.plan(new AllianceField(new FieldModel(), Alliance.RED), 0, IntakeWheel.RIGHT, 1);
    }

    /** Pose offset from {@code target} by {@code ahead} in along its front and {@code left} in to its left, turned {@code turnDeg}. */
    private static Pose2 off(Pose2 target, double ahead, double left, double turnDeg) {
        double c = Math.cos(target.heading);
        double s = Math.sin(target.heading);
        return new Pose2(target.x + ahead * c - left * s, target.y + ahead * s + left * c, target.heading + Math.toRadians(turnDeg));
    }

    /**
     * Situation: poses around the pushed pose, off sideways, along the front and turned (the old 2D check could wait forever here).
     * Expected: whenever the sideways power is zero the sequence has arrived; whenever it has not, the sideways power is at least the
     * least slide power.
     */
    @Test
    public void theSlideStopsPushingSidewaysExactlyWhereTheSequenceCallsItDone() {
        FlowerPress p = press();
        for (double left = -1.0; left <= 1.0; left += 0.05) {
            for (double ahead = -1.0; ahead <= 1.0; ahead += 0.25) {
                for (double turn = -4.0; turn <= 4.0; turn += 2.0) {
                    Pose2 pose = off(p.pushed, -ahead, -left, -turn);
                    FlowerWiggleSequence seq = new FlowerWiggleSequence(p, 0.0);
                    boolean arrived = seq.update(0.0, pose).phase == FlowerWiggleSequence.Phase.HOLD_PUSH;
                    double strafe = FlowerSlide.power(pose, p.pushed, TOL)[1];
                    String where = String.format("left %.2f ahead %.2f turn %.0f", left, ahead, turn);
                    assertEquals(where, arrived, strafe == 0.0);
                    if (!arrived) {
                        assertTrue(where + " strafe " + strafe, Math.abs(strafe) >= MIN - 1e-12);
                    }
                }
            }
        }
    }

    /**
     * Situation: the robot is on the slide line sideways, but 0.6 in short of (then past) its line along the front, or turned 3 degrees.
     * Expected: at least the least slide power forward (back), and at least some turn: a small error still moves a real robot
     * (the approach may stop up to {@code AutoPlanning.Run.FLOWER_START_TOL_IN} off).
     */
    @Test
    public void smallErrorsAlongTheFrontOrInHeadingStillGetPowerThatMovesTheRobot() {
        Pose2 target = press().start;
        double[] shortOf = FlowerSlide.power(off(target, -0.6, 0.0, 0.0), target, TOL);
        assertTrue("forward " + shortOf[0], shortOf[0] >= MIN - 1e-12);
        double[] past = FlowerSlide.power(off(target, 0.6, 0.0, 0.0), target, TOL);
        assertTrue("back " + past[0], past[0] <= -MIN + 1e-12);
        double[] inside = FlowerSlide.power(off(target, -0.3, 0.0, 0.0), target, TOL);
        assertTrue("inside the tolerance only a small nudge: " + inside[0], inside[0] > 0.0 && inside[0] < MIN);
        double[] turned = FlowerSlide.power(off(target, 0.0, 0.0, -3.0), target, TOL);
        assertTrue("turn back toward the target heading: " + turned[2], turned[2] >= 0.1 - 1e-12);
        assertEquals("no sideways power when only the heading is off", 0.0, turned[1], 0.0);
    }
}
