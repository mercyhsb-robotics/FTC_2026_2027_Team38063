package org.firstinspires.ftc.teamcode.autoshoot.routes;

import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;

/**
 * A route with the start left open: give it a start pose and it builds the whole route (RED frame).
 * {@link StartPoseSearch#bestStart} tries every legal start and {@link StartRobustness} tests a start placed an inch off.
 */
public interface RouteTemplate {
    /** The whole route when the robot starts at {@code start}. */
    AutoRoute build(Pose2 start);

    /** The template of a finished route: the same steps from any start, see {@link AutoRoute#withStartPose}. */
    static RouteTemplate keeping(final AutoRoute route) {
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 start) {
                return route.withStartPose(start);
            }
        };
    }
}
