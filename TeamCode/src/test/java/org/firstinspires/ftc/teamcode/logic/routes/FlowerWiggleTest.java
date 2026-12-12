package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Tests the FLOWER WIGGLE geometry ({@link FlowerWiggle}: sideways slide, standoff, reach) against a brute-force search in tiny slide steps.
 * Wall at x = 0 (y along it), POLLEN at (2.634, 0), heading 180 deg faces it. The robot never turns: every push is a slide.
 * {@link #REAL}: the shipped robot (ball outboard). {@link #LONG}: 4 in wheels, ball inboard ({@link WiggleTestRobot}).
 */
public class FlowerWiggleTest {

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
    private static final double EPS = 1e-6;
    private static final FlowerWiggle.Spec LONG = WiggleTestRobot.spec();
    private static final FlowerWiggle.Spec REAL = FlowerWiggle.Spec.fromConstants().withRelease(Double.NaN, 0.0);
    private static final FlowerWiggle.Spec INBOARD = REAL.withBallInboard(true);
    /** Wheels that stick out only 2.0 in (ball outboard): the chassis keeps the wheel too far from the ball. */
    private static final FlowerWiggle.Spec SHORT = REAL.withIntakeReach(2.0);
    private static final Point2 BALL = new Point2(FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN, 0.0);
    private static final double HALF_PLATE = FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
    private static final double PRESS = BioBuzzConstants.Auto.FLOWER_WHEEL_PRESS_OFFSET_IN;
    private static final double START = BioBuzzConstants.Auto.FLOWER_WHEEL_START_OFFSET_IN;

    /** The wall-frame pose of the robot after sliding {@code inches} (signed, wall frame y) from the start of the push. */
    private static Pose2 slid(FlowerWiggle.Solution s, double inches) {
        return new Pose2(s.standoffIn, s.lateralIn + inches, Math.PI);
    }

    private static double wheelToBall(FlowerWiggle.Solution s, double inches) {
        return Footprint.wheelCenter(slid(s, inches), s.wheel).distanceTo(BALL);
    }

    private static Rect chassisKeepOut(FlowerWiggle.Spec spec) {
        double c = spec.chassisClearanceIn;
        return new Rect(-c, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + c, -HALF_PLATE - c, HALF_PLATE + c);
    }

    private static Rect stopZone() {
        return new Rect(0.0, BALL.x, -HALF_PLATE, HALF_PLATE);
    }

    /**
     * Situation: the derived slide of each wheel, the real robot and the long-wheel test robot.
     * Expected: at its end the wheel is exactly the press offset from the ball, and it is the FIRST such point (searched in 0.001 in steps).
     */
    @Test
    public void theSlideEndsWhereTheWheelFirstMeetsThePressDistanceFoundByBruteForce() {
        for (FlowerWiggle.Spec spec : new FlowerWiggle.Spec[] {REAL, LONG}) {
            for (IntakeWheel w : IntakeWheel.physical()) {
                FlowerWiggle.Solution s = FlowerWiggle.solve(w, spec);
                assertTrue(w + " reaches", s.reaches);
                assertEquals(w + " distance at the end of the slide", PRESS, wheelToBall(s, s.slideIn), 1e-9);
                double dir = Math.signum(s.slideIn);
                double first = Double.NaN;
                for (int k = 0; k <= 10000; k++) {
                    double y = dir * k * 0.001;
                    if (wheelToBall(s, y) <= PRESS) {
                        first = y;
                        break;
                    }
                }
                assertEquals(w + " first meeting", s.slideIn, first, 0.0011);
                for (double y = 0.0; Math.abs(y) < Math.abs(s.slideIn) - 0.002; y += dir * 0.001) {
                    assertTrue(w + " " + y, wheelToBall(s, y) > PRESS - 1e-9);
                }
            }
        }
    }

    /** Situation: both wheels. Expected: each slide brings the wheel closer at every step; LEFT and RIGHT are mirror images. */
    @Test
    public void theSlideCarriesTheWheelTowardTheBallAndMirrorsForTheOtherWheel() {
        for (FlowerWiggle.Spec spec : new FlowerWiggle.Spec[] {REAL, LONG}) {
            FlowerWiggle.Solution left = FlowerWiggle.solve(IntakeWheel.LEFT, spec);
            FlowerWiggle.Solution right = FlowerWiggle.solve(IntakeWheel.RIGHT, spec);
            for (FlowerWiggle.Solution s : new FlowerWiggle.Solution[] {left, right}) {
                double last = Double.POSITIVE_INFINITY;
                for (int i = 0; i <= 20; i++) {
                    double d = wheelToBall(s, s.slideIn * i / 20.0);
                    assertTrue(s.wheel + " gets closer at every step, " + d + " after " + last, d < last);
                    last = d;
                }
            }
            assertEquals(left.standoffIn, right.standoffIn, EPS);
            assertEquals(left.lateralIn, -right.lateralIn, EPS);
            assertEquals(left.slideIn, -right.slideIn, EPS);
            assertEquals(left.missingReachIn, right.missingReachIn, 1e-4);
        }
    }

    /** Situation: the start and pushed poses of every solution. Expected: same heading (facing the wall), same depth: only a sideways slide. */
    @Test
    public void theRobotNeverTurnsDuringTheWiggle() {
        for (FlowerWiggle.Spec spec : new FlowerWiggle.Spec[] {REAL, LONG, INBOARD, SHORT}) {
            for (IntakeWheel w : IntakeWheel.physical()) {
                FlowerWiggle.Solution s = FlowerWiggle.solve(w, spec);
                Pose2 start = s.startPose();
                Pose2 pushed = s.pushedPose();
                assertEquals(Math.PI, start.heading, 0.0);
                assertEquals("no turn", start.heading, pushed.heading, 0.0);
                assertEquals("same distance from the wall", start.x, pushed.x, 0.0);
                assertEquals("slid by the derived slide", s.slideIn, pushed.y - start.y, 1e-12);
                assertTrue(s.pushText(), s.pushText().endsWith(" in slide"));
            }
        }
    }

    @Test
    public void theWheelStartsBesideTheBallAtTheStartOffsetWithTheBallBetweenTheWheelAndTheCenterLine() {
        for (IntakeWheel w : IntakeWheel.physical()) {
            FlowerWiggle.Solution s = FlowerWiggle.solve(w, LONG);
            Point2 wheel = Footprint.wheelCenter(s.startPose(), w);
            // along the wall the wheel is the start offset from the ball's middle line
            assertEquals(w + " start offset", START, Math.abs(wheel.y - BALL.y), 1e-9);
            // the ball is INBOARD: between the wheel and the robot's center line (the pose point's y)
            double wheelToBallY = BALL.y - wheel.y;
            double ballToCenterLineY = s.lateralIn - BALL.y;
            assertTrue(w + " the ball is between the wheel and the center line", wheelToBallY * ballToCenterLineY > 0.0);
            assertEquals(w + " the wheel and the center line are one wheel offset apart", BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN,
                    Math.abs(wheel.y - s.lateralIn), 1e-9);
            // no contact: the discs are farther apart than the two radii
            assertTrue(w + " no contact at the start", wheel.distanceTo(BALL) > BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0
                    + FieldGeometry.POLLEN_DIAMETER_IN / 2.0);
            assertEquals(Math.PI, Math.abs(s.startPose().heading), EPS);
        }
    }

    @Test
    public void withTheBallOutboardOfTheWheelTheStartMovesToTheOtherSideAndTheSlideStillGoesTowardTheBall() {
        FlowerWiggle.Spec outboard = LONG.withBallInboard(false);
        for (IntakeWheel w : IntakeWheel.physical()) {
            FlowerWiggle.Solution in = FlowerWiggle.solve(w, LONG);
            FlowerWiggle.Solution out = FlowerWiggle.solve(w, outboard);
            Point2 wheel = Footprint.wheelCenter(out.startPose(), w);
            // the ball is now on the far side: the wheel is between the ball and the center line
            double ballToWheel = wheel.y - BALL.y;
            double wheelToCenter = out.lateralIn - wheel.y;
            assertTrue(w + " the wheel is between the ball and the center line", ballToWheel * wheelToCenter > 0.0);
            assertEquals(START, Math.abs(ballToWheel), 1e-9);
            assertTrue(w + " the slide moves the wheel toward the ball", out.slideIn * ballToWheel < 0.0);
            assertEquals("the two slides are mirror images", in.slideIn, -out.slideIn, 1e-9);
            assertTrue("the pose point is farther along the wall from the ball", Math.abs(out.lateralIn) > Math.abs(in.lateralIn));
        }
    }

    /**
     * Situation: the shipped robot (ball outboard), 2026-12-04 numbers (start offset 4.3 in, press offset 1.8 in).
     * Expected: the slide presses at the offset, never past the ball's line, from a straight press-in pose; it is the start offset
     * minus the last bit the press offset leaves, so a bigger start offset gives a longer slide.
     */
    @Test
    public void theRealRobotSlidesItsWheelIntoTheBall() {
        for (IntakeWheel w : IntakeWheel.physical()) {
            FlowerWiggle.Solution slide = FlowerWiggle.solve(w, REAL);
            assertTrue(w + " the slide reaches", slide.reaches);
            assertEquals("", slide.shortfallText());
            Point2 start = Footprint.wheelCenter(slide.startPose(), w);
            Point2 end = Footprint.wheelCenter(slide.pushedPose(), w);
            assertEquals(PRESS, end.distanceTo(BALL), 1e-9);
            assertEquals(start.x, end.x, 1e-9);
            assertTrue(w + " stays on its own side of the ball", (start.y - BALL.y) * (end.y - BALL.y) > 0.0);
            // the slide is a straight press-in: the chassis front sits on its clearance line, no extra standoff
            assertEquals(slide.noSwingStandoffIn, slide.standoffIn, 1e-6);
            assertEquals(0.0, slide.swingExtraStandoffIn(), 1e-6);
            // slide length = start offset - what the press offset leaves along the wall
            double dx = start.x - BALL.x;
            assertEquals(START - Math.sqrt(PRESS * PRESS - dx * dx), Math.abs(slide.slideIn), 1e-9);
            assertTrue("a slide of more than 3.5 in (0.5 in more than with the old 3.8 in start): " + slide.slideIn, Math.abs(slide.slideIn) > 3.5);
        }
    }

    /** Smallest signed gaps (in; negative = rule broken) over a whole slide: {chassis, stop zone, other wheel, wall}. */
    private static double[] slideGaps(FlowerWiggle.Solution s) {
        double chassis = Double.POSITIVE_INFINITY;
        double stop = Double.POSITIVE_INFINITY;
        double other = Double.POSITIVE_INFINITY;
        double wall = Double.POSITIVE_INFINITY;
        double plateKeepOut = AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN;
        Rect plateMargin = new Rect(0.0, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN, -HALF_PLATE, HALF_PLATE).inflate(plateKeepOut);
        int steps = (int) Math.ceil(Math.abs(s.slideIn) / 0.001);
        for (int k = 0; k <= steps; k++) {  // a thousandth of an inch at a time, including the end
            Pose2 p = slid(s, s.slideIn * k / steps);
            chassis = Math.min(chassis, Footprint.chassis(p, s.spec.intakeReachIn).signedGap(chassisKeepOut(s.spec)));
            stop = Math.min(stop, Footprint.wheelDiscGap(p, s.wheel, stopZone()));
            other = Math.min(other, Footprint.wheelDiscGap(p, s.wheel.other(), plateMargin));
            wall = Math.min(wall, -Footprint.of(p).signedOvershoot(new Rect(0.0, 100.0, -100.0, 100.0)));
        }
        return new double[] {chassis, stop, other, wall};
    }

    @Test
    public void theChassisNeverComesWithinTheClearanceOfThePlateAtAnyPoseOfTheSlideAndTheOtherRulesHoldToo() {
        for (FlowerWiggle.Spec spec : new FlowerWiggle.Spec[] {REAL, LONG, INBOARD}) {
            for (IntakeWheel w : IntakeWheel.physical()) {
                FlowerWiggle.Solution s = FlowerWiggle.solve(w, spec);
                assertTrue(w + " reaches with a wheel reach of " + spec.intakeReachIn, s.reaches);
                double[] g = slideGaps(s);
                assertTrue(w + " chassis gap to the clearance line " + g[0], g[0] >= -1e-9);
                assertTrue(w + " pressing wheel short of the stop line " + g[1], g[1] >= -1e-9);
                assertTrue(w + " other wheel off the plate " + g[2], g[2] >= -1e-9);
                assertTrue(w + " nothing through the wall " + g[3], g[3] >= -1e-9);
                // the approach and retreat go straight back along the wall's normal, only AWAY from the plate
                for (double extra = 0.0; extra <= 12.0; extra += 0.5) {
                    Pose2 p = new Pose2(s.standoffIn + extra, s.lateralIn, Math.PI);
                    assertTrue(Footprint.chassis(p, spec.intakeReachIn).signedGap(chassisKeepOut(spec)) >= -1e-9);
                }
            }
        }
    }

    @Test
    public void theStandoffIsTheSmallestOneThatKeepsEveryRule() {
        // the real wheels (2.657 in): the CHASSIS decides; it just touches its clearance line
        FlowerWiggle.Solution s = FlowerWiggle.solve(IntakeWheel.LEFT, REAL);
        assertEquals("the chassis just touches its clearance line", 0.0, slideGaps(s)[0], 1e-4);
        // 0.01 in closer the chassis is inside its clearance line
        Pose2 closer = new Pose2(s.standoffIn - 0.01, s.lateralIn, Math.PI);
        assertTrue(Footprint.chassis(closer, REAL.intakeReachIn).signedGap(chassisKeepOut(REAL)) < -1e-4);
        // wheels reaching 4 in: the STOP LINE decides; the wheel just touches the POLLEN's center line at the end of the push
        FlowerWiggle.Solution longer = FlowerWiggle.solve(IntakeWheel.LEFT, LONG);
        assertEquals("the pressing wheel just touches the stop line", 0.0, slideGaps(longer)[1], 1e-4);
        assertTrue("and the chassis has room to spare", slideGaps(longer)[0] > 0.1);
    }

    @Test
    public void aSlideNeedsNoMoreStandoffThanAStraightPress() {
        // straight press: front on the clearance line = plate depth + clearance + (front extent - reach); decides with 2.657 in wheels
        double straight = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + BioBuzzConstants.Auto.FLOWER_CHASSIS_CLEARANCE_IN
                + BioBuzzConstants.Robot.FRONT_EXTENT_IN - REAL.intakeReachIn;
        assertEquals(12.620, straight, 1e-9);
        FlowerWiggle.Solution real = FlowerWiggle.solve(IntakeWheel.LEFT, REAL);
        assertEquals(straight, real.noSwingStandoffIn, 1e-9);
        assertEquals(straight, real.standoffIn, 1e-6);
        // wheels reaching 4 in: the stop line (12.378 in) limits the press; the slide stands exactly there
        FlowerWiggle.Solution s = FlowerWiggle.solve(IntakeWheel.LEFT, LONG);
        assertEquals(FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN + BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0
                + BioBuzzConstants.Robot.FRONT_EXTENT_IN - BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0, s.noSwingStandoffIn, 1e-9);
        assertEquals(s.noSwingStandoffIn, s.standoffIn, 1e-6);
        assertEquals(s.standoffIn - s.noSwingStandoffIn, s.swingExtraStandoffIn(), 1e-12);
    }

    @Test
    public void shortWheelsFallShortAndTheSolutionSaysByHowManyInches() {
        for (IntakeWheel w : IntakeWheel.physical()) {
            // the shipped robot reaches, with the ball outboard and with it inboard
            assertTrue(w + " reaches with the ball outboard", FlowerWiggle.solve(w, REAL).reaches);
            assertTrue(w + " reaches with the ball inboard", FlowerWiggle.solve(w, INBOARD).reaches);
            // 2.0 in wheels fall short by a figure
            FlowerWiggle.Solution s = FlowerWiggle.solve(w, SHORT);
            assertFalse(w + " cannot reach with 2.0 in", s.reaches);
            assertTrue("it gets no closer than " + s.closestIn, s.closestIn > PRESS + 0.4);
            assertEquals("the missing reach is about 0.53 in", 0.533, s.missingReachIn, 0.01);
            // the figure is right: that much more reach works, a hair less does not
            assertTrue(w + " works with the missing reach added",
                    FlowerWiggle.solve(w, SHORT.withIntakeReach(SHORT.intakeReachIn + s.missingReachIn + 0.002)).reaches);
            assertFalse(w + " does not work with a hair less",
                    FlowerWiggle.solve(w, SHORT.withIntakeReach(SHORT.intakeReachIn + s.missingReachIn - 0.002)).reaches);
            String text = s.shortfallText();
            assertTrue(text, text.contains("0.5 in more than they do"));
            assertTrue(text, text.contains("2.5 in in front of the chassis"));
            assertTrue(text, text.contains("sideways slide"));
            // the closest legal pose keeps the chassis off the plate
            assertTrue(slideGaps(s)[0] >= -1e-9);
        }
    }

    @Test
    public void longerWheelsOrLessClearanceBothBringTheBallWithinReach() {
        assertTrue(FlowerWiggle.solve(IntakeWheel.LEFT, REAL.withIntakeReach(2.6)).reaches);
        assertFalse(FlowerWiggle.solve(IntakeWheel.LEFT, REAL.withIntakeReach(2.4)).reaches);
        // less clearance (0.1 in) lets the chassis stand closer, so shorter wheels reach
        assertTrue(FlowerWiggle.solve(IntakeWheel.LEFT, REAL.withChassisClearance(0.1).withIntakeReach(2.3)).reaches);
        // more clearance costs reach: the real wheels no longer do it with 1.5 in of clearance
        assertFalse(FlowerWiggle.solve(IntakeWheel.LEFT, REAL.withChassisClearance(1.5)).reaches);
    }

    @Test
    public void wheelsThatAreLongerThanNeededChangeNothingOnceTheStopLineDecides() {
        FlowerWiggle.Solution a = FlowerWiggle.solve(IntakeWheel.LEFT, REAL.withIntakeReach(4.0));
        FlowerWiggle.Solution b = FlowerWiggle.solve(IntakeWheel.LEFT, REAL.withIntakeReach(6.0));
        assertEquals(a.standoffIn, b.standoffIn, 1e-6);
        assertEquals(a.slideIn, b.slideIn, 1e-9);
    }

    /**
     * Situation: cycles turned back into POLLEN.
     * Expected: one POLLEN per cyclesPerPollen cycles, whole POLLEN only (4 POLLEN at 2 per POLLEN with cap 6 releases 3).
     */
    @Test
    public void cyclesAreTurnedBackIntoWholePollen() {
        assertEquals(4, FlowerWiggle.pollenFor(LONG.withCycles(1, 6), 4));
        assertEquals(3, FlowerWiggle.pollenFor(LONG.withCycles(2, 6), FlowerWiggle.cyclesFor(LONG.withCycles(2, 6), 4)));
        assertEquals("one cycle of two is not a POLLEN yet", 0, FlowerWiggle.pollenFor(LONG.withCycles(2, 6), 1));
        assertEquals(4, FlowerWiggle.pollenFor(LONG.withCycles(2, 8), FlowerWiggle.cyclesFor(LONG.withCycles(2, 8), 4)));
    }

    @Test
    public void theCyclesComeFromTheCountAndAreCapped() {
        assertEquals(1, FlowerWiggle.cyclesFor(REAL, 1));
        assertEquals("a whole FLOWER gets the spare wiggle", 4 + REAL.spareCycles, FlowerWiggle.cyclesFor(REAL, 4));
        assertEquals("none spare", 4, FlowerWiggle.cyclesFor(REAL.withSpareCycles(0), 4));
        assertEquals("a part release gets none", 3, FlowerWiggle.cyclesFor(REAL, 3));
        assertEquals("a bad count cannot swallow the match", BioBuzzConstants.Auto.FLOWER_WIGGLE_MAX_CYCLES, FlowerWiggle.cyclesFor(REAL, 40));
        FlowerWiggle.Spec twoEach = REAL.withCycles(2, 6);
        assertEquals(2, FlowerWiggle.cyclesFor(twoEach, 1));
        assertEquals(6, FlowerWiggle.cyclesFor(twoEach, 3));
        assertEquals("capped", 6, FlowerWiggle.cyclesFor(twoEach, 4));
    }

    @Test
    public void aSolutionIsOnlyAskedForARealWheel() {
        try {
            FlowerWiggle.solve(IntakeWheel.AUTO, LONG);
            fail("AUTO is not a wheel");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("WheelChoice"));
        }
    }

    /**
     * Situation: the measured release spot (drive team, 2026-12-11), both wheels. Expected: the flat wheels' front 2 in from the wall;
     * at the end of the slide the pressing wheel's outer edge on the FLOWER's middle line; the start the same distance from the wall,
     * with the wheel FLOWER_WHEEL_START_OFFSET_IN from the middle line.
     */
    @Test
    public void theMeasuredReleaseSpotPutsTheWheelEdgeOnTheMiddleLine() {
        FlowerWiggle.Spec spec = FlowerWiggle.Spec.fromConstants().withRelease(2.0, 0.0);
        double radius = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0;
        double offset = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN;
        for (IntakeWheel w : IntakeWheel.physical()) {
            FlowerWiggle.Solution s = FlowerWiggle.solve(w, spec);
            assertTrue(s.reaches);
            assertEquals(w + " wheel front from the wall", 2.0, s.standoffIn - Footprint.frontExtentIn(), 1e-9);
            double wheelStart = s.lateralIn - w.sign() * offset;
            double wheelEnd = s.lateralIn + s.slideIn - w.sign() * offset;
            assertEquals(w + " wheel start from the middle line", org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto.FLOWER_WHEEL_START_OFFSET_IN,
                    Math.abs(wheelStart), 1e-9);
            assertEquals(w + " outer edge on the middle line", 0.0, Math.abs(wheelEnd) - radius, 1e-9);
            assertTrue(w + " slides toward the middle line", Math.abs(wheelEnd) < Math.abs(wheelStart));
        }
    }
}
