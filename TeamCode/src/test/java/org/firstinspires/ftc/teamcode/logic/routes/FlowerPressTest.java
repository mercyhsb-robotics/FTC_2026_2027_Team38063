package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Tests the FLOWER release (WIGGLE): drive in off center, slide toward the ball and back once per POLLEN, back out; BLUE gives the same.
 * Rules: no wall hit, chassis clear of the plate, only one wheel over it, unreachable ball = ERROR. {@link WiggleTestRobot}: 4 in wheels.
 */
public class FlowerPressTest {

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
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double EPS = 1e-6;
    private static final AllianceField RED = new AllianceField(new FieldModel(), Alliance.RED);
    private static final FlowerWiggle.Spec LONG = WiggleTestRobot.spec();
    private static final double APPROACH = BioBuzzConstants.Auto.FLOWER_APPROACH_LENGTH_IN;
    private static final double RETREAT = BioBuzzConstants.Auto.FLOWER_RETREAT_LENGTH_IN;
    private static final int INTAKE = 3;
    private static final double[] FLOWER_1 = {FieldGeometry.FLOWER_CENTERS_IN[0][0], FieldGeometry.FLOWER_CENTERS_IN[0][1]};
    private static final double[] FLOWER_2 = {FieldGeometry.FLOWER_CENTERS_IN[1][0], FieldGeometry.FLOWER_CENTERS_IN[1][1]};

    /**
     * Fires the 4 pre-loads (the robot keeps the 4th), then waits 5 s (G409: out of the landing band while the POLLEN fall).
     * INTAKE is step 3.
     */
    private static AutoRoute.Builder base() {
        return AutoRoute.builder("press").start(35, FRONT, -90).shootUp(4).waitSeconds(5);
    }

    /** The way to the rear-wall FLOWER 2 along the left corridor, clear of the HIVE; its INTAKE is step index 4. */
    private static AutoRoute.Builder toRearFlower() {
        return AutoRoute.builder("rear").start(35, FRONT, -90).shootUp(4)
                .driveConstant(30.0, 45.0, -90.0).via(30.0, 24.0)
                .driveReverseTangent(30.0, 100.0);
    }

    /** Findings of one step for RED and for BLUE, which must agree (this robot has wheels that reach). */
    private static List<Issue> stepIssues(AutoRoute red, int step) {
        List<Issue> r = onStep(WiggleTestRobot.check(red), step);
        List<Issue> b = onStep(WiggleTestRobot.check(red.forAlliance(Alliance.BLUE)), step);
        assertEquals("red and blue findings differ:\n" + r + "\n" + b, signature(r), signature(b));
        return r;
    }

    private static List<Issue> onStep(List<Issue> all, int step) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : all) {
            if (i.stepIndex == step) {
                out.add(i);
            }
        }
        return out;
    }

    private static List<String> signature(List<Issue> issues) {
        List<String> out = new ArrayList<String>();
        for (Issue i : issues) {
            out.add(i.severity + "/" + i.rule + "/" + i.stepIndex);
        }
        return out;
    }

    private static int count(List<Issue> issues, Rule rule, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    private static Issue first(List<Issue> issues, Rule rule, Severity severity) {
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                return i;
            }
        }
        fail("no " + severity + " for " + rule + " in " + issues);
        return null;
    }

    @Test
    public void thePosesOfAPickUpAreDerivedForEveryFlowerAndEitherWheel() {
        for (int f = 0; f < RED.flowerPlates().size(); f++) {
            for (IntakeWheel w : IntakeWheel.physical()) {
                FlowerPress p = FlowerPress.plan(RED, LONG, f, w, w, 3, RETREAT);
                FlowerWiggle.Solution s = p.solution;
                String where = "FLOWER " + (f + 1) + " " + w;
                assertEquals(where, f, p.flower);
                assertEquals(where, w, p.wheel);
                double facing = RED.flowerFacingHeading(f);
                assertEquals(where + " line-up heading", 0.0, Angles.distance(p.lineUp.heading, facing), EPS);
                assertEquals(where + " start heading", 0.0, Angles.distance(p.start.heading, facing), EPS);
                assertEquals(where + " retreat heading", 0.0, Angles.distance(p.retreat.heading, facing), EPS);
                assertEquals(where + " standoff", s.standoffIn, RED.flowerWallDistance(f, new Point2(p.start.x, p.start.y)), EPS);
                assertEquals(where + " line-up distance", s.standoffIn + APPROACH, RED.flowerWallDistance(f, new Point2(p.lineUp.x, p.lineUp.y)), EPS);
                assertEquals(where + " retreat distance", s.standoffIn + RETREAT, RED.flowerWallDistance(f, new Point2(p.retreat.x, p.retreat.y)), EPS);
                // all three stand on one line along the wall's normal
                assertEquals(where, s.lateralIn, RED.flowerLateral(f, new Point2(p.lineUp.x, p.lineUp.y)), EPS);
                assertEquals(where, s.lateralIn, RED.flowerLateral(f, new Point2(p.start.x, p.start.y)), EPS);
                assertEquals(where, s.lateralIn, RED.flowerLateral(f, new Point2(p.retreat.x, p.retreat.y)), EPS);
                assertEquals(where + " approach length", APPROACH, p.approach.length(), EPS);
                assertEquals(where + " retreat length", RETREAT, p.retreatPath.length(), EPS);
                // the wheel starts 4.3 in beside the ball and ends 1.8 in from it; the robot slides along the wall, never turning
                assertEquals(where + " start offset", BioBuzzConstants.Auto.FLOWER_WHEEL_START_OFFSET_IN, Math.abs(RED.flowerLateral(f, p.wheelAtStart())), EPS);
                assertEquals(where + " pressed", BioBuzzConstants.Auto.FLOWER_WHEEL_PRESS_OFFSET_IN, p.wheelPushed().distanceTo(p.ball(RED)), 1e-9);
                assertEquals(where + " no turn", 0.0, Angles.distance(p.start.heading, p.pushed.heading), EPS);
                assertEquals(where + " the same distance from the wall", s.standoffIn, RED.flowerWallDistance(f, new Point2(p.pushed.x, p.pushed.y)), EPS);
                assertEquals(where + " slid by the derived slide", Math.abs(s.slideIn), p.start.distanceTo(p.pushed), EPS);
                assertEquals(where + " the swing is a straight slide", Math.abs(s.slideIn), p.swing.length(), EPS);
                assertEquals(where + " with no turn", 0.0, p.swing.totalTurnRadians(), EPS);
                assertEquals(where + " cycles", 3, p.cycles);
                assertTrue(where, p.reaches());
            }
        }
    }

    /**
     * Situation: a robot already on the straight line in, 2.7 in past the line-up (a shooting spot on the line), facing the FLOWER.
     * Expected: it counts as on the line; the release then starts there: the approach is 2.7 in shorter, it ends at the same start pose,
     * and never goes back to the line-up. A robot 3 in beside the line, or turned 20 deg, is not on the line.
     */
    @Test
    public void aRobotOnTheLineInStartsTheReleaseWhereItStands() {
        FlowerPress p = FlowerPress.plan(RED, 1, IntakeWheel.LEFT, 4);
        double h = p.start.heading;
        org.firstinspires.ftc.teamcode.logic.geometry.Pose2 on = new org.firstinspires.ftc.teamcode.logic.geometry.Pose2(
                p.lineUp.x + 2.7 * Math.cos(h), p.lineUp.y + 2.7 * Math.sin(h), h);
        assertTrue(p.onLine(on, 0.1, 0.01));
        FlowerPress q = p.startingAt(on);
        assertEquals(p.approachLengthIn - 2.7, q.approachLengthIn, 1e-9);
        assertEquals(p.approach.length() - 2.7, q.approach.length(), 1e-9);
        assertEquals(0.0, q.approach.end().distanceTo(p.start), 1e-9);
        assertEquals(0.0, q.lineUp.distanceTo(on), 1e-9);
        org.firstinspires.ftc.teamcode.logic.geometry.Pose2 beside = new org.firstinspires.ftc.teamcode.logic.geometry.Pose2(
                on.x + 3.0 * Math.sin(h), on.y - 3.0 * Math.cos(h), h);
        assertFalse(p.onLine(beside, 1.5, 0.05));
        assertFalse(p.onLine(new org.firstinspires.ftc.teamcode.logic.geometry.Pose2(on.x, on.y, h + Math.toRadians(20.0)), 1.5, 0.05));
    }

    @Test
    public void theTwoWheelsStandOnOppositeSidesOfTheFlowerAndSlideOppositeWays() {
        FlowerPress left = FlowerPress.plan(RED, LONG, 0, IntakeWheel.LEFT, IntakeWheel.LEFT, 3, RETREAT);
        FlowerPress right = FlowerPress.plan(RED, LONG, 0, IntakeWheel.RIGHT, IntakeWheel.RIGHT, 3, RETREAT);
        double along = RED.flowerCenter(0).y;
        // facing the left wall (heading 180) the robot's left is -y: the LEFT wheel works from the +y side of the ball's line,
        // the RIGHT wheel from -y
        double lateral = BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN - BioBuzzConstants.Auto.FLOWER_WHEEL_START_OFFSET_IN;   // 1.842 in
        assertEquals(along + lateral, left.start.y, 1e-9);
        assertEquals(along - lateral, right.start.y, 1e-9);
        assertEquals(left.start.x, right.start.x, EPS);
        assertEquals(-left.solution.slideIn, right.solution.slideIn, EPS);
        assertEquals("the slides go opposite ways along the wall", -(left.pushed.y - left.start.y), right.pushed.y - right.start.y, EPS);
        for (FlowerPress p : new FlowerPress[] {left, right}) {
            assertTrue(p.wheel + " slides toward the ball", Math.abs(p.wheelPushed().y - along) < Math.abs(p.wheelAtStart().y - along));
        }
    }

    @Test
    public void aFlowerIntakeHasNoAuthoredPoseAndItsWheelIsAutoUnlessTheRouteSaysOtherwise() {
        AutoRoute r = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], 3).intakeFlower(FLOWER_1[0], FLOWER_1[1], IntakeWheel.RIGHT, 1).build();
        Step.Intake auto = (Step.Intake) r.step(INTAKE);
        Step.Intake right = (Step.Intake) r.step(INTAKE + 1);
        assertEquals(IntakeWheel.AUTO, auto.wheel());
        assertEquals(IntakeWheel.RIGHT, right.wheel());
        assertNull("the poses are derived, never authored", auto.robotPose());
        assertEquals("no dwell: the time comes from the wiggle", 0.0, auto.dwellSec(), 0.0);
        assertTrue(auto.describe(), auto.describe().contains("the cheaper flat wheel"));
        assertTrue(right.describe(), right.describe().contains("RIGHT wheel"));
        // a missing wheel means AUTO
        assertEquals(IntakeWheel.AUTO, Step.Intake.flower(new Point2(2.634, 47.281), 2, 6.0, null, "").wheel());
        // the wheel stays the robot's own wheel for BLUE
        Step.Intake blue = (Step.Intake) r.forAlliance(Alliance.BLUE).step(INTAKE + 1);
        assertEquals(IntakeWheel.RIGHT, blue.wheel());
        assertNull(blue.robotPose());
        assertEquals(FieldGeometry.SIZE_IN - FLOWER_1[0], blue.target().x, 1e-9);
    }

    @Test
    public void aGardenOrFloorIntakeHasNoWheelAndIsNotAPickUpAndNeedsItsPose() {
        AutoRoute garden = base().intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4).build();
        assertNull(((Step.Intake) garden.step(INTAKE)).wheel());
        assertNull(WiggleTestRobot.analyze(garden).step(INTAKE).press);
        try {
            new Step.Intake(IntakeSource.GARDEN, new Point2(5.9, 1.4), null, 2.0, 4, "");
            fail("a GARDEN INTAKE needs its robot pose");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("robot pose"));
        }
    }

    @Test
    public void aWorkingPickUpIsCleanForEveryOwnFlowerEitherWheelAndAuto() {
        for (IntakeWheel w : new IntakeWheel[] {IntakeWheel.AUTO, IntakeWheel.LEFT, IntakeWheel.RIGHT}) {
            List<Issue> one = stepIssues(base().intakeFlower(FLOWER_1[0], FLOWER_1[1], w, 3).build(), INTAKE);
            assertTrue("FLOWER 1 with " + w + ": " + one, one.isEmpty());
            List<Issue> two = stepIssues(toRearFlower().intakeFlower(FLOWER_2[0], FLOWER_2[1], w, 3).build(), 4);
            assertTrue("FLOWER 2 with " + w + ": " + two, two.isEmpty());
        }
    }

    @Test
    public void theBluePickUpIsTheHalfTurnOfTheRedOneWithTheSameWheelAndTheSameTime() {
        AutoRoute red = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], IntakeWheel.RIGHT, 3).build();
        RouteAnalysis r = WiggleTestRobot.analyze(red);
        RouteAnalysis b = WiggleTestRobot.analyze(red.forAlliance(Alliance.BLUE));
        assertEquals(IntakeWheel.RIGHT, b.step(INTAKE).press.wheel);
        assertEquals(r.step(INTAKE).durationSec, b.step(INTAKE).durationSec, 1e-9);
        // the blue poses are the red poses turned half a turn about the field center; the slide is the same
        assertEquals(FieldGeometry.SIZE_IN - r.step(INTAKE).press.start.x, b.step(INTAKE).press.start.x, 1e-9);
        assertEquals(FieldGeometry.SIZE_IN - r.step(INTAKE).press.start.y, b.step(INTAKE).press.start.y, 1e-9);
        assertEquals(FieldGeometry.SIZE_IN - r.step(INTAKE).press.pushed.x, b.step(INTAKE).press.pushed.x, 1e-9);
        assertEquals(FieldGeometry.SIZE_IN - r.step(INTAKE).press.pushed.y, b.step(INTAKE).press.pushed.y, 1e-9);
        assertEquals(r.step(INTAKE).press.solution.slideIn, b.step(INTAKE).press.solution.slideIn, 1e-12);
        assertEquals(2, b.step(INTAKE).press.flower);
    }

    @Test
    public void withShortWheelsTheSlideFallsShortAndTheErrorSaysByHowManyInches() {
        AutoRoute forced = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], IntakeWheel.LEFT, 3).build();
        // the shipped robot (ball outboard): the slide reaches, so there is no press ERROR
        List<Issue> l = onStep(RouteValidator.check(forced), INTAKE);
        assertEquals(l.toString(), 0, count(l, Rule.FLOWER_PRESS, Severity.ERROR));
        // wheels that stick out only 2.0 in: the error gives the missing reach
        double shortReach = 2.0;
        TimingModel shortWheels = new TimingModel().withFlowerSpec(FlowerWiggle.Spec.fromConstants().withRelease(Double.NaN, 0.0).withIntakeReach(shortReach));
        RouteValidator shortRobot = new RouteValidator(new FieldModel(), shortWheels);
        Issue shortReachIssue = first(onStep(shortRobot.validate(forced), INTAKE), Rule.FLOWER_PRESS, Severity.ERROR);
        assertTrue(shortReachIssue.message, shortReachIssue.message.contains("0.5 in more than they do"));
        assertTrue(shortReachIssue.message, shortReachIssue.message.contains("2.5 in in front of the chassis"));
        // with AUTO neither wheel is legal: one finding, same figure
        AutoRoute auto = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], 3).build();
        List<Issue> a = onStep(shortRobot.validate(auto), INTAKE);
        Issue neither = first(a, Rule.FLOWER_PRESS, Severity.ERROR);
        assertTrue(neither.message, neither.message.contains("neither wheel is legal"));
        assertTrue(neither.message, neither.message.contains("0.5 in more than they do"));
        assertEquals(a.toString(), 1, count(a, Rule.FLOWER_PRESS, Severity.ERROR));
        // a robot whose wheels reach 4 in has no finding: the ERROR is the wheels, not the route
        assertTrue(onStep(WiggleTestRobot.check(auto), INTAKE).isEmpty());
        // a validator told the wheels reach exactly what is missing agrees
        double need = FlowerWiggle.solve(IntakeWheel.LEFT, shortWheels.flowerSpec()).missingReachIn;
        RouteValidator justEnough = new RouteValidator(new FieldModel(), shortWheels, shortReach + need + 0.002);
        assertTrue(onStep(justEnough.validate(auto), INTAKE).isEmpty());
        RouteValidator aHairShort = new RouteValidator(new FieldModel(), shortWheels, shortReach + need - 0.002);
        assertEquals(1, count(onStep(aHairShort.validate(auto), INTAKE), Rule.FLOWER_PRESS, Severity.ERROR));
    }

    @Test
    public void aShortRetreatIsOnlyAWarning() {
        AutoRoute r = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], IntakeWheel.LEFT, 3).retreat(2.0).build();
        List<Issue> issues = stepIssues(r, INTAKE);
        assertEquals(issues.toString(), 1, issues.size());
        assertEquals(Severity.WARN, issues.get(0).severity);
        assertEquals(Rule.FLOWER_PRESS, issues.get(0).rule);
        assertTrue(issues.get(0).message.contains("retreat is only 2.0 in"));
        assertEquals(2.0, WiggleTestRobot.analyze(r).step(INTAKE).press.retreatLengthIn, EPS);
        assertTrue(stepIssues(base().intakeFlower(FLOWER_1[0], FLOWER_1[1], IntakeWheel.LEFT, 3).build(), INTAKE).isEmpty());
    }

    /** A wiggle with a given standoff and slide (not derived), to test the rules on a faulty plan. */
    private static FlowerPress handMade(IntakeWheel wheel, double standoff, double lateral, double slideIn) {
        FlowerWiggle.Solution s = new FlowerWiggle.Solution(wheel, LONG, standoff, lateral, slideIn, true, 1.8, 0.0, standoff);
        return FlowerPress.plan(RED, LONG, 0, s, wheel, 3, RETREAT);
    }

    /**
     * Situation: the real robot's derived slide, and a hand-made one 4 times as long (the robot's other wheel then reaches the plate).
     * Expected: the derived one breaks nothing; the bad slide is fine on the approach and caught only on the SWING leg.
     */
    @Test
    public void aSlideThatGoesTooFarIsCaughtOnTheSwingLegAndTheDerivedOneIsNot() {
        FlowerWiggle.Spec real = FlowerWiggle.Spec.fromConstants().withRelease(Double.NaN, 0.0);
        FlowerWiggle.Solution derived = FlowerWiggle.solve(IntakeWheel.LEFT, real);
        FlowerPress good = FlowerPress.plan(RED, real, 0, IntakeWheel.LEFT, IntakeWheel.LEFT, 3, RETREAT);
        LegSweeps clean = LegSweeps.run(RED, good.swing, good, false);
        assertFalse("the derived wiggle breaks nothing during the slide: " + clean.firstProblem(), clean.broken());
        FlowerWiggle.Solution tooFar = new FlowerWiggle.Solution(IntakeWheel.LEFT, real, derived.standoffIn, derived.lateralIn, 4.0 * derived.slideIn,
                true, 1.8, 0.0, derived.noSwingStandoffIn);
        FlowerPress bad = FlowerPress.plan(RED, real, 0, tooFar, IntakeWheel.LEFT, 3, RETREAT);
        assertFalse("fine before the slide", LegSweeps.run(RED, bad.approach, bad, false).broken());
        LegSweeps sweep = LegSweeps.run(RED, bad.swing, bad, false);
        assertTrue("the swing leg sees the other wheel reach the plate", sweep.otherWheel.broken());
    }

    @Test
    public void aWheelNearerTheWallThanThePollensCenterLineBreaksTheStopLineRule() {
        // the working wheel straight over the ball with its tip 1.2 in from the wall: well past the center line (2.634 in)
        FlowerPress deep = handMade(IntakeWheel.LEFT, FRONT - BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0 + 3.0, BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN,
                0.5);
        LegSweeps s = LegSweeps.run(RED, deep.swing, deep, false);
        assertTrue(s.pressing.broken());
        assertTrue(s.firstProblem(), s.firstProblem().contains("stop line") || s.firstProblem().contains("chassis") || s.firstProblem().contains("plate"));
        FlowerPress ok = FlowerPress.plan(RED, LONG, 0, IntakeWheel.LEFT, IntakeWheel.LEFT, 3, RETREAT);
        assertFalse(LegSweeps.run(RED, ok.swing, ok, false).pressing.broken());
    }

    @Test
    public void theOtherWheelMayNotBeOverThePlate() {
        // the working wheel is LEFT but the pose point puts the RIGHT wheel (6.1 in off the pose point) on the ball's line
        FlowerPress bad = handMade(IntakeWheel.LEFT, 14.0, -BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN, 0.5);
        LegSweeps s = LegSweeps.run(RED, bad.approach, bad, false);
        assertTrue("the wheel that does not work enters the plate", s.otherWheel.broken());
        assertTrue(s.firstProblem(), s.firstProblem().contains("other wheel"));
    }

    @Test
    public void nothingMayGoThroughTheWallEvenWhileSliding() {
        // a standoff of 9 in puts the wheel tips (9.744 in in front of the pose point) 0.74 in into the wall
        FlowerPress through = handMade(IntakeWheel.LEFT, 9.0, 2.3, 2.0);
        LegSweeps s = LegSweeps.run(RED, through.swing, through, false);
        assertTrue(s.bounds.broken());
        assertTrue(s.firstProblem(), s.firstProblem().contains("leave the field"));
    }

    @Test
    public void aMoveToTheLineUpPoseThatRunsIntoTheHiveIsAnErrorOnBothWheels() {
        // straight from the shooting pose below the HIVE to the rear wall: through the HIVE keep-out
        AutoRoute r = base().intakeFlower(FLOWER_2[0], FLOWER_2[1], 3).build();
        List<Issue> l = onStep(WiggleTestRobot.check(r), INTAKE);
        assertTrue(l.toString(), count(l, Rule.HIVE_KEEPOUT, Severity.ERROR) >= 1);
        Issue neither = first(l, Rule.FLOWER_PRESS, Severity.ERROR);
        assertTrue(neither.message, neither.message.contains("neither wheel is legal"));
        assertTrue(neither.message, neither.message.contains("HIVE"));
        // the same pick-up reached by the corridor is clean
        assertTrue(onStep(WiggleTestRobot.check(toRearFlower().intakeFlower(FLOWER_2[0], FLOWER_2[1], 3).build()), 4).isEmpty());
    }

    @Test
    public void aFlowerIntakeOnTheOtherAlliancesWallIsStillAG402Error() {
        List<Issue> l = onStep(WiggleTestRobot.check(base().intakeFlower(FieldGeometry.FLOWER_CENTERS_IN[2][0],
                FieldGeometry.FLOWER_CENTERS_IN[2][1], 1).build()), INTAKE);
        assertTrue(l.toString(), count(l, Rule.SOURCE, Severity.ERROR) >= 1);
        assertTrue(first(l, Rule.SOURCE, Severity.ERROR).message.contains("opposing side"));
    }

    @Test
    public void theIntakeStepEndsAtTheRetreatPoseAndCostsTheMoveInTheApproachTheWiggleAndTheRetreat() {
        AutoRoute r = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], 3).build();
        RouteAnalysis a = WiggleTestRobot.analyze(r);
        RouteAnalysis.StepInfo info = a.step(INTAKE);
        FlowerPress p = info.press;
        assertNotNull(p);
        assertEquals("the step ends backed out of the FLOWER", p.retreat.x, info.to.x, EPS);
        assertEquals(p.retreat.y, info.to.y, EPS);
        TimingModel t = WiggleTestRobot.timing();
        double slow = BioBuzzConstants.Auto.FLOWER_APPROACH_SPEED_FRACTION;
        double approach = t.legSeconds(p.approach, slow);
        double retreat = t.legSeconds(p.retreatPath, slow);
        double wiggle = t.wiggleSeconds(p);
        assertTrue("the slow legs take time", approach > 0.0 && retreat > 0.0 && wiggle > 0.0);
        assertEquals(approach + wiggle + retreat, t.flowerSeconds(p), EPS);
        assertEquals("the release as the analysis states it", t.flowerSeconds(p), info.pickupSec, EPS);
        assertEquals("the move to the line-up pose is the rest of the step", t.moveSeconds(info.from, p.lineUp) + info.pickupSec, info.durationSec, EPS);
        assertTrue(info.pickupText(), info.pickupText().startsWith("FLOWER release: 3 POLLEN knocked out onto the field in about "));
        assertTrue(info.pickupText(), info.pickupText().endsWith(" s with the " + p.wheel + " wheel"));
        // slower than driving the same distance at full speed
        assertTrue(approach > t.legSeconds(p.approach, 1.0));
    }

    @Test
    public void theRouteAfterAFlowerStartsFromTheRetreatPose() {
        AutoRoute r = base().intakeFlower(FLOWER_1[0], FLOWER_1[1], 3).driveConstant(30, 70, 180).build();
        RouteAnalysis a = WiggleTestRobot.analyze(r);
        assertEquals(a.step(INTAKE).press.retreat.x, a.step(INTAKE + 1).from.x, EPS);
        assertEquals(a.step(INTAKE).press.retreat.y, a.step(INTAKE + 1).from.y, EPS);
    }

    @Test
    public void onlyAFlowerIntakeNearAFlowerIsAPickUp() {
        // a FLOWER intake whose target is near no FLOWER has nothing to wiggle
        AutoRoute nothing = base().intakeFlower(60, 30, IntakeWheel.LEFT, 1).build();
        RouteAnalysis a = WiggleTestRobot.analyze(nothing);
        assertNull(a.step(INTAKE).press);
        assertNull(a.step(INTAKE).choice);
        assertEquals("the robot stays where it is", a.step(INTAKE).from.x, a.step(INTAKE).to.x, EPS);
        assertEquals(0.0, a.step(INTAKE).durationSec, EPS);
        assertNull(FlowerPress.of((Step.Intake) nothing.step(INTAKE), RED));
        List<Issue> l = WiggleTestRobot.check(nothing);
        assertEquals(1, count(onStep(l, INTAKE), Rule.SOURCE, Severity.WARN));
    }
}
