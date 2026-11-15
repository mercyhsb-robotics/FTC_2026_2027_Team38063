package org.firstinspires.ftc.teamcode.autoshoot.routes;

import java.util.List;

import org.firstinspires.ftc.teamcode.autoshoot.core.FieldModel;

/**
 * Test robot whose feeder stops the INSTANT the camera sees the HIVE tip. With the real delay ({@code Auto.TIP_STOP_LATENCY_SEC}) the spare
 * POLLEN of a 4-POLLEN volley is spent and the validator warns; use this robot for a clean volley. Changes nothing in BioBuzzConstants.
 */
public final class FastFeederRobot {
    private FastFeederRobot() {
    }

    /** Default timing with a feeder that stops at once ({@code TIP_STOP_LATENCY_SEC} = 0). */
    public static TimingModel timing() {
        return new TimingModel().withTipStopLatencySec(0.0);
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
