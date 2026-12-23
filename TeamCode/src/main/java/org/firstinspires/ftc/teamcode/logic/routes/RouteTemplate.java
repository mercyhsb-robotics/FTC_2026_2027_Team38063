package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** A route with the start left open (RED frame). */
public interface RouteTemplate {
    AutoRoute build(Pose2 start);

    /** The same steps from any start. */
    static RouteTemplate keeping(final AutoRoute route) {
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 start) {
                return route.withStartPose(start);
            }
        };
    }
}
