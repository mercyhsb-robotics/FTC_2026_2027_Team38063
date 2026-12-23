package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.List;

import org.firstinspires.ftc.teamcode.logic.field.FieldModel;

/** Test robot whose feeder stops the INSTANT the camera sees the HIVE tip. */
public final class FastFeederRobot {
    private FastFeederRobot() {
    }

    /** Default timing with a feeder that stops at once ({@code TIP_STOP_LATENCY_SEC} = 0). */
    public static TimingModel timing() {
        return timing(0.0);
    }

    /** Default timing with another feeder-stop latency (s). */
    public static TimingModel timing(double tipStopLatencySec) {
        TimingModel.Params p = new TimingModel.Params();
        p.tipStopLatencySec = tipStopLatencySec;
        return new TimingModel(p);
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
