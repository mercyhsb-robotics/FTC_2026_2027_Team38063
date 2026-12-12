package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence.Phase;

/**
 * Runs the {@link FlowerWiggleSequence} script against a simulated drive ({@link WiggleSim}, 10 ms steps), checking the footprint each step.
 * Every push is a sideways SLIDE (the robot never turns). Drives: critically damped, underdamped (about 5% overshoot), dead, blocked.
 * The wiggle RELEASES the FLOWER POLLEN onto the field: the script counts what it knocks out, the robot takes none.
 */
public class FlowerWiggleSequenceTest {

    // These tests check the derived release spot (smallest safe standoff); the measured spot is tested in FlowerWiggleTest.
    private double savedTip;

    @org.junit.Before
    public void derivedSpot() {
        savedTip = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto.FLOWER_WHEEL_TIP_FROM_WALL_IN;
        org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto.FLOWER_WHEEL_TIP_FROM_WALL_IN = Double.NaN;
    }

    @org.junit.After
    public void measuredSpotBack() {
        org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto.FLOWER_WHEEL_TIP_FROM_WALL_IN = savedTip;
    }
    private static final double DT = WiggleSim.DT;
    private static final AllianceField RED = new AllianceField(new FieldModel(), Alliance.RED);
    /** The real robot (ball outboard) and the long-wheel test robot (ball inboard): both slide. */
    private static final FlowerWiggle.Spec[] SPECS = {FlowerWiggle.Spec.fromConstants().withRelease(Double.NaN, 0.0), WiggleTestRobot.spec()};

    private static FlowerPress press(FlowerWiggle.Spec spec, IntakeWheel wheel, int count) {
        return FlowerPress.plan(RED, spec, 0, wheel, wheel, count, BioBuzzConstants.Auto.FLOWER_RETREAT_LENGTH_IN);
    }

    private static FlowerPress press(IntakeWheel wheel, int count) {
        return press(FlowerWiggle.Spec.fromConstants().withRelease(Double.NaN, 0.0), wheel, count);
    }

    /** What happened in one simulated run. */
    private static final class Run {
        double seconds;
        double worstChassisGapToPlate = Double.POSITIVE_INFINITY;
        double worstWheelGapToStopLine = Double.POSITIVE_INFINITY;
        double worstOtherWheelGap = Double.POSITIVE_INFINITY;
        double worstWallGap = Double.POSITIVE_INFINITY;
        /** Most heading change from the start pose (rad): a slide never turns. */
        double maxHeadingChange;
        /** Most distance (in) off the straight slide line (the robot's depth from the wall must not change). */
        double maxOffLine;
        /** Signed travel along the slide, in, from the start toward the pushed pose: least and most. */
        double minTravel = Double.POSITIVE_INFINITY;
        double maxTravel = Double.NEGATIVE_INFINITY;
        boolean intakeOffDuringAPush;
        boolean timedOut;
        FlowerWiggleSequence sequence;
    }

    private static Run run(FlowerPress p, WiggleSim drive) {
        FlowerWiggleSequence seq = new FlowerWiggleSequence(p, 0.0);
        Run r = new Run();
        r.sequence = seq;
        Rect plate = RED.flowerPlate(p.flower);
        Rect stopZone = RED.flowerPressZone(p.flower);
        Rect plateKeepOut = RED.flowerKeepOut(p.flower);
        double slideLen = p.start.distanceTo(p.pushed);
        double ux = (p.pushed.x - p.start.x) / slideLen;
        double uy = (p.pushed.y - p.start.y) / slideLen;
        double t = 0.0;
        while (!seq.finished() && t < 30.0) {
            FlowerWiggleSequence.Command c = seq.update(t, drive.pose);
            if (c.phase == Phase.RETREAT) {
                break;
            }
            assertEquals("the heading of every command is the start heading", 0.0, Angles.error(p.start.heading, c.hold.heading), 1e-12);
            r.intakeOffDuringAPush |= !c.intakeOn && !seq.failed();
            drive.step(c.hold);
            Pose2 now = drive.pose;
            r.worstChassisGapToPlate = Math.min(r.worstChassisGapToPlate, Footprint.chassis(now, p.spec.intakeReachIn).signedGap(plate));
            r.worstWheelGapToStopLine = Math.min(r.worstWheelGapToStopLine, Footprint.wheelDiscGap(now, p.wheel, stopZone));
            r.worstOtherWheelGap = Math.min(r.worstOtherWheelGap, Footprint.wheelDiscGap(now, p.wheel.other(), plateKeepOut));
            r.worstWallGap = Math.min(r.worstWallGap, -Footprint.of(now).signedOvershoot(RED.fieldRect()));
            r.maxHeadingChange = Math.max(r.maxHeadingChange, Math.abs(Angles.error(p.start.heading, now.heading)));
            double dx = now.x - p.start.x;
            double dy = now.y - p.start.y;
            double travel = dx * ux + dy * uy;
            r.maxOffLine = Math.max(r.maxOffLine, Math.abs(-dx * uy + dy * ux));
            r.minTravel = Math.min(r.minTravel, travel);
            r.maxTravel = Math.max(r.maxTravel, travel);
            t += DT;
        }
        r.seconds = t;
        r.timedOut = !seq.finished();
        return r;
    }

    /**
     * Situation: a good drive, both wheels, the real robot and the long-wheel test robot, 3 POLLEN.
     * Expected: every cycle done and 3 POLLEN released; the robot only slides (no turn, same depth); no rule broken at any step.
     */
    @Test
    public void aCriticallyDampedDriveRunsEveryCycleWithoutBreakingARule() {
        for (FlowerWiggle.Spec spec : SPECS) {
            for (IntakeWheel w : IntakeWheel.physical()) {
                FlowerPress p = press(spec, w, 3);
                Run r = run(p, new WiggleSim(p.start, 1.0, false));
                String where = w + (spec.ballInboard ? " inboard" : " outboard");
                assertFalse(where, r.timedOut);
                assertFalse(where, r.sequence.failed());
                assertEquals(where + " every cycle done", 3, r.sequence.cyclesDone());
                assertEquals(where + " every POLLEN released", 3, r.sequence.pollenReleased());
                assertEquals(where, Phase.RETREAT, r.sequence.phase());
                assertFalse(where + " the intake runs during the whole wiggle", r.intakeOffDuringAPush);
                // the real footprint at every step: off the plate, not nearer the wall than the ball's center line, not through the wall
                assertTrue(where + " chassis off the plate itself: " + r.worstChassisGapToPlate,
                        r.worstChassisGapToPlate >= BioBuzzConstants.Auto.FLOWER_CHASSIS_CLEARANCE_IN - 1e-6);
                assertTrue(where + " wheel short of the stop line: " + r.worstWheelGapToStopLine, r.worstWheelGapToStopLine >= -1e-3);
                assertTrue(where + " the other wheel off the plate: " + r.worstOtherWheelGap, r.worstOtherWheelGap >= 0.0);
                assertTrue(where + " clear of the wall: " + r.worstWallGap, r.worstWallGap >= 0.0);
                // a slide: no turn, the same distance from the wall, between the start and the pushed pose
                assertTrue(where + " never turns: " + Math.toDegrees(r.maxHeadingChange), r.maxHeadingChange < 1e-9);
                assertTrue(where + " stays on the slide line: " + r.maxOffLine, r.maxOffLine < 1e-6);
                double slideLen = p.start.distanceTo(p.pushed);
                assertTrue(where + " never back past the start: " + r.minTravel, r.minTravel >= -1e-3);
                assertTrue(where + " never past the pushed pose: " + r.maxTravel, r.maxTravel <= slideLen + 1e-3);
                assertTrue(where + " gets within the slide tolerance of the pushed pose: " + r.maxTravel,
                        r.maxTravel >= slideLen - BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN - 1e-9);
            }
        }
    }

    /** Situation: a good drive, 4 POLLEN. Expected: the simulated wiggle is no longer than the time the route is planned with. */
    @Test
    public void theSimulatedTimeIsNoLongerThanTheEstimateTheRouteIsPlannedWith() {
        FlowerPress p = press(IntakeWheel.LEFT, 4);
        Run r = run(p, new WiggleSim(p.start, 1.0, false));
        double estimate = new TimingModel().wiggleSeconds(p);
        assertEquals(4, r.sequence.pollenReleased());
        assertTrue("simulated " + r.seconds + " s against the estimate " + estimate + " s", r.seconds <= estimate + 1e-9);
        // the holds alone are a floor: the slides take time too
        double holds = 4 * (BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC + BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC);
        assertTrue(r.seconds + " vs " + holds, r.seconds > holds);
    }

    /**
     * Situation: an underdamped drive (damping ratio 0.7, about 5% overshoot along the wall).
     * Expected: every cycle still done; the chassis never touches the plate and nothing goes through the wall.
     */
    @Test
    public void anOvershootingDriveStillKeepsTheChassisOffThePlateItself() {
        for (IntakeWheel w : IntakeWheel.physical()) {
            FlowerPress p = press(w, 3);
            Run r = run(p, new WiggleSim(p.start, 0.7, false));
            assertFalse(w.toString(), r.timedOut);
            assertEquals(3, r.sequence.cyclesDone());
            assertTrue(w + " the chassis never touches the plate: " + r.worstChassisGapToPlate, r.worstChassisGapToPlate > 0.0);
            assertTrue(w + " the pressing wheel never crosses the stop line: " + r.worstWheelGapToStopLine, r.worstWheelGapToStopLine >= -1e-3);
            assertTrue(w + " nothing through the wall: " + r.worstWallGap, r.worstWallGap >= 0.0);
            // the overshoot is real: the robot slides a little past the pushed pose, but not far
            double slideLen = p.start.distanceTo(p.pushed);
            assertTrue(w + " it overshoots: " + r.maxTravel, r.maxTravel > slideLen + 0.01);
            assertTrue(w + " " + r.maxTravel, r.maxTravel < slideLen * 1.15);
        }
    }

    /**
     * Situation: decision 17 (2026-12-04): a FLOWER is only RELEASED. The sequence does not know or care how many POLLEN the robot holds.
     * Expected: all asked cycles run with the intake on, then the intake stops for the retreat.
     */
    @Test
    public void theWiggleRunsEveryCycleWithTheIntakeOnAndStopsItForTheRetreat() {
        FlowerPress p = press(IntakeWheel.LEFT, 4);
        Run r = run(p, new WiggleSim(p.start, 1.0, false));
        assertEquals("all 5 cycles (4 + the spare), no early stop", 4 + BioBuzzConstants.Auto.FLOWER_WIGGLE_SPARE_CYCLES, r.sequence.cyclesDone());
        assertEquals(4, r.sequence.pollenReleased());
        assertFalse("the intake is on for the whole wiggle", r.intakeOffDuringAPush);
        assertFalse("the intake is off for the retreat", r.sequence.command().intakeOn);
        assertEquals(Phase.RETREAT, r.sequence.command().phase);
    }

    /** Situation: a release of 2 POLLEN. Expected: 2 cycles, 2 POLLEN counted. */
    @Test
    public void theCountNeverExceedsWhatWasAskedFor() {
        FlowerPress p = press(IntakeWheel.LEFT, 2);
        Run r = run(p, new WiggleSim(p.start, 1.0, false));
        assertEquals(2, r.sequence.cyclesDone());
        assertEquals(2, r.sequence.pollenReleased());
    }

    /** Situation: the drive does nothing. Expected: the first slide gives up after the time-out; the robot retreats with nothing released. */
    @Test
    public void aDriveThatDoesNothingGivesUpAfterTheTimeoutAndRetreatsWithNoPollenCounted() {
        FlowerPress p = press(IntakeWheel.LEFT, 3);
        Run r = run(p, new WiggleSim(p.start, 1.0, true));
        assertFalse(r.timedOut);
        assertTrue("it gave up", r.sequence.failed());
        assertEquals(Phase.RETREAT, r.sequence.phase());
        assertEquals("no cycle was completed", 0, r.sequence.cyclesDone());
        assertEquals(0, r.sequence.pollenReleased());
        assertEquals("it gave up after the timeout and not before", BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC, r.seconds, 0.05);
        assertFalse("the intake is off once it has given up", r.sequence.command().intakeOn);
        assertEquals("and the command is the retreat pose", 0.0, p.retreat.distanceTo(r.sequence.command().hold), 1e-12);
    }

    /**
     * Situation: the robot is blocked at once, then (second run) half way into the slide.
     * Expected: it gives up after the time-out, slides back to the start pose and retreats; it never goes past where it was blocked.
     */
    @Test
    public void aRobotBlockedWhileSlidingInGivesUpSlidesBackAndRetreats() {
        FlowerPress p = press(IntakeWheel.LEFT, 3);
        WiggleSim stuck = new WiggleSim(p.start, 1.0, false);
        stuck.blockedAfterIn = 0.0;  // blocked at once: it cannot slide at all
        Run r = run(p, stuck);
        assertTrue(r.sequence.failed());
        assertEquals(0, r.sequence.pollenReleased());
        assertTrue("two timeouts at most (slide in, slide back)", r.seconds <= 2.0 * BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC + 0.1);
        // blocked half way in: it gives up after the timeout, slides back and retreats
        double slideLen = p.start.distanceTo(p.pushed);
        WiggleSim half = new WiggleSim(p.start, 1.0, false);
        half.blockedAfterIn = slideLen / 2.0;
        Run r2 = run(p, half);
        assertTrue(r2.sequence.failed());
        assertEquals(Phase.RETREAT, r2.sequence.phase());
        assertTrue(r2.seconds > BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC);
        assertEquals(0, r2.sequence.pollenReleased());
        assertTrue("it never slid farther than where it was blocked", r2.maxTravel <= slideLen / 2.0 + 1e-6);
    }

    /**
     * Situation: the script fed poses by hand, one cycle.
     * Expected: PUSH_IN to the pushed pose, HOLD_PUSH for the push hold time, PUSH_BACK to the start pose, HOLD_RELEASE, RETREAT.
     * A pose just outside the slide tolerance (sideways) has not arrived. Only the SIDEWAYS error counts (the same test FlowerSlide
     * uses to stop the sideways power): a pose inside it but a little off along the robot's front, or a little turned, has arrived.
     */
    @Test
    public void theCommandsAlternateBetweenStartAndPushedAndEndWithTheRetreat() {
        FlowerPress p = press(IntakeWheel.RIGHT, 1);
        FlowerWiggleSequence seq = new FlowerWiggleSequence(p, 0.0);
        double tol = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
        // at the start the robot stands at the start pose: the first command is to slide in
        FlowerWiggleSequence.Command c = seq.update(0.0, p.start);
        assertEquals(Phase.PUSH_IN, c.phase);
        assertEquals(0.0, p.pushed.distanceTo(c.hold), 1e-12);
        assertTrue(c.intakeOn);
        // just outside the tolerance of the pushed pose: not there yet
        c = seq.update(0.1, toward(p.pushed, p.start, tol + 0.05));
        assertEquals(Phase.PUSH_IN, c.phase);
        // inside the sideways tolerance, but 0.8 in off along the robot's front and 3 degrees turned: it has arrived
        Pose2 side = toward(p.pushed, p.start, tol - 0.05);
        Pose2 offLine = new Pose2(side.x + 0.8 * Math.cos(side.heading), side.y + 0.8 * Math.sin(side.heading), side.heading + Math.toRadians(3.0));
        assertEquals(0.0, FlowerWiggleSequence.sidewaysErrorIn(offLine, side), 0.05);
        c = seq.update(0.2, offLine);
        assertEquals(Phase.HOLD_PUSH, c.phase);
        assertEquals(0.0, p.pushed.distanceTo(c.hold), 1e-12);
        c = seq.update(0.2 + BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC - 0.01, p.pushed);
        assertEquals("still holding", Phase.HOLD_PUSH, c.phase);
        c = seq.update(0.2 + BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC + 1e-9, p.pushed);
        assertEquals(Phase.PUSH_BACK, c.phase);
        assertEquals("back to the start pose, the same heading", 0.0, p.start.distanceTo(c.hold), 1e-12);
        assertEquals(p.start.heading, c.hold.heading, 1e-12);
        assertEquals(Phase.PUSH_BACK, seq.update(1.0, toward(p.start, p.pushed, tol + 0.05)).phase);
        c = seq.update(1.1, p.start);
        assertEquals(Phase.HOLD_RELEASE, c.phase);
        assertEquals("one cycle releases one POLLEN", 1, seq.pollenReleased());
        c = seq.update(1.1 + BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC + 1e-9, p.start);
        assertEquals("that was the only cycle asked for: retreat", Phase.RETREAT, c.phase);
        assertTrue(seq.finished());
        assertEquals(p.retreat.x, c.hold.x, 1e-12);
        assertEquals(p.retreat.y, c.hold.y, 1e-12);
        assertFalse(c.intakeOn);
        assertFalse(seq.failed());
    }

    /**
     * Situation: the ball does not give: the robot is blocked with the wheel ON the ball, 0.8 in short of the pushed pose
     * (closer than where the wheel first touches the ball).
     * Expected: no give-up: each push counts as pressed once the robot stops moving, it slides back and runs every cycle.
     */
    @Test
    public void aPushThatStopsWithTheWheelOnTheBallCountsAsPressedAndTheWiggleGoesOn() {
        FlowerPress p = press(IntakeWheel.LEFT, 3);
        double slideLen = p.start.distanceTo(p.pushed);
        assertTrue("the wheel touches the ball before the pushed pose: " + p.touchBeforePushedIn(), p.touchBeforePushedIn() > 0.8);
        WiggleSim onBall = new WiggleSim(p.start, 1.0, false);
        onBall.blockedAfterIn = slideLen - 0.8;
        Run r = run(p, onBall);
        assertFalse(r.timedOut);
        assertFalse("it did not give up", r.sequence.failed());
        assertEquals("every cycle done", 3, r.sequence.cyclesDone());
        assertTrue("faster than a time-out per push: " + r.seconds, r.seconds < 3 * BioBuzzConstants.Auto.FLOWER_WIGGLE_TURN_TIMEOUT_SEC);
    }

    /**
     * Situation: the real robot's release plans. Expected: the wheel touches the ball between the start and the pushed pose, so a slide
     * really presses the ball, and the arrival tolerance ends the slide with the wheel already on the ball.
     */
    @Test
    public void theWheelTouchesTheBallInsideTheSlideAndBeforeTheArrivalTolerance() {
        for (IntakeWheel w : IntakeWheel.physical()) {
            FlowerPress p = press(w, 4);
            double slideLen = p.start.distanceTo(p.pushed);
            double touch = p.touchBeforePushedIn();
            assertTrue(w + " touches inside the slide: " + touch + " of " + slideLen, touch < slideLen);
            assertTrue(w + " touches before the slide counts as done: " + touch, touch > BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN);
        }
    }

    /** A pose {@code inches} from {@code target}, on the way from {@code from}; same heading as {@code target}. */
    private static Pose2 toward(Pose2 target, Pose2 from, double inches) {
        double d = target.distanceTo(from);
        return new Pose2(target.x + (from.x - target.x) / d * inches, target.y + (from.y - target.y) / d * inches, target.heading);
    }
}
