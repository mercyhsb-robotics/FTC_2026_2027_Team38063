package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.List;

import org.firstinspires.ftc.teamcode.logic.field.FieldModel;

/**
 * Test robot for the FLOWER wiggle tests: the real robot, but its flat wheels stick out {@link #REACH_IN} in and the ball starts inboard.
 * The real robot (ball outboard) cannot reach at all; inboard its 2.657 in wheels fall 0.86 in short. Nothing here changes {@code BioBuzzConstants}.
 */
public final class WiggleTestRobot {
    /** How far the flat wheels stick out in front of the chassis (in); about 3.52 in is the least that works (ball inboard). */
    public static final double REACH_IN = 4.0;

    private WiggleTestRobot() {
    }

    /** The real wiggle numbers with wheels that reach {@link #REACH_IN} and the ball inboard. */
    public static FlowerWiggle.Spec spec() {
        return FlowerWiggle.Spec.fromConstants().withRelease(Double.NaN, 0.0).withIntakeReach(REACH_IN).withBallInboard(true);
    }

    /** The default timing numbers with {@link #spec()}. */
    public static TimingModel timing() {
        return new TimingModel().withFlowerSpec(spec());
    }

    /** A validator for this robot. */
    public static RouteValidator validator() {
        return new RouteValidator(new FieldModel(), timing());
    }

    /** The findings for a route, as seen by this robot. */
    public static List<Issue> check(AutoRoute route) {
        return validator().validate(route);
    }

    /** The analysis of a route, as seen by this robot. */
    public static RouteAnalysis analyze(AutoRoute route) {
        return RouteAnalysis.of(route, new FieldModel(), timing());
    }
}
