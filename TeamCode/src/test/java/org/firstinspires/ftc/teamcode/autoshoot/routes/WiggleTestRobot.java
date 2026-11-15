package org.firstinspires.ftc.teamcode.autoshoot.routes;

import java.util.List;

import org.firstinspires.ftc.teamcode.autoshoot.core.FieldModel;

/**
 * Test robot for the FLOWER wiggle tests: the real robot, but its flat wheels stick out {@link #REACH_IN} in.
 * The real wheels (2.7 in) fall 0.77 in short, as the validator reports. Nothing here changes {@code BioBuzzConstants}.
 */
public final class WiggleTestRobot {
    /** How far the flat wheels stick out in front of the chassis (in); 3.5 in is the least that works. */
    public static final double REACH_IN = 4.0;

    private WiggleTestRobot() {
    }

    /** The real wiggle numbers with wheels that reach {@link #REACH_IN}. */
    public static FlowerWiggle.Spec spec() {
        return FlowerWiggle.Spec.fromConstants().withIntakeReach(REACH_IN);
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
