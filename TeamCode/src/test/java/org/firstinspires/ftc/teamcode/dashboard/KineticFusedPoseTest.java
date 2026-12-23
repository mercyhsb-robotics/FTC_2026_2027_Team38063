package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.topic;

import com.kinetic.Kinetic;
import com.kinetic.KineticRoles;
import com.kinetic.core.Topic;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;

/**
 * Tests the vision pose {@link KineticFusedPose#addVision} publishes for the Kinetic app (brief item 7): "Field/Limelight" (role
 * visionPose) with the tag count, and "Limelight/stdDevs" from the filter's vision trust; nothing in competition mode.
 */
public class KineticFusedPoseTest {
    private static final double EPS = 1e-9;

    @After
    public void restore() {
        Kinetic.competitionMode(false);
    }

    /** One tag-solved pose (2 tags): Field/Limelight = [x, y, heading, 2] with role visionPose. */
    @Test
    public void addVisionPublishesTheTagSolvedPose() {
        KineticShadow.Config cfg = KineticShadow.Config.fromConstants();
        KineticFusedPose f = new KineticFusedPose(cfg);
        f.addVision(31.5, 47.25, 0.75, System.nanoTime(), 2, 40.0);
        Topic pose = topic("Field/Limelight");
        assertEquals(KineticRoles.VISION_POSE, pose.meta().get("role"));
        double[] v = (double[]) pose.value();
        assertEquals(4, v.length);
        assertEquals(31.5, v[0], EPS);
        assertEquals(47.25, v[1], EPS);
        assertEquals(0.75, v[2], EPS);
        assertEquals(2.0, v[3], EPS);
        double[] std = (double[]) topic("Limelight/stdDevs").value();
        assertTrue(std.length >= 3);
        assertEquals(cfg.visionStdIn, std[0], EPS);
        assertEquals(cfg.visionStdIn, std[1], EPS);
        assertEquals(Math.toRadians(cfg.visionStdDeg), std[2], EPS);
    }

    /** Competition mode on, then a new pose: Field/Limelight is not written. */
    @Test
    public void competitionModeSendsNothing() {
        KineticFusedPose f = new KineticFusedPose(KineticShadow.Config.fromConstants());
        f.addVision(10.0, 20.0, 0.5, System.nanoTime(), 1, 30.0);
        long before = topic("Field/Limelight").writeCount();
        Kinetic.competitionMode(true);
        f.addVision(11.0, 21.0, 0.6, System.nanoTime(), 1, 30.0);
        assertEquals(before, topic("Field/Limelight").writeCount());
    }
}
