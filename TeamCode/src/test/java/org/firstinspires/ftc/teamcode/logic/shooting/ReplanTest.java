package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/**
 * The TeleOp pieces BioBuzzRobot adds around the planners: {@code replan()} on auto-aim and park assist (called when the camera moved
 * the field pose under a route), and the scoring-arc planner settings.
 */
public class ReplanTest {
    /** A fused-mode world with the arc planner (as BioBuzzRobot builds it), trusted field pose, primed. */
    private static ShootWorld fused(Pose2 start) {
        ShootWorld s = new ShootWorld(Alliance.RED, start, false);
        s.ctrlCfg.fused = true;
        s.ctrlCfg.cameraOnly = false;
        s.ctrlCfg.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
        s.ctrlCfg.servoLeashMoveIn = Double.POSITIVE_INFINITY;
        s.ctrlCfg.visionTrim = false;      // as BioBuzzRobot: the camera servo owns the aim
        ScoringPlanner.Config arc = ScoringPlanner.Config.scoringArc(s.table);
        s.plannerCfg.rangeMinIn = arc.rangeMinIn;
        s.plannerCfg.rangeMaxIn = arc.rangeMaxIn;
        s.plannerCfg.rangeStepIn = arc.rangeStepIn;
        s.plannerCfg.rangeCostPerIn = arc.rangeCostPerIn;
        s.plannerCfg.preferredRangeIn = arc.preferredRangeIn;
        s.plannerCfg.coneHalfAngleDeg = arc.coneHalfAngleDeg;
        s.plannerCfg.azimuthCostPerDeg = arc.azimuthCostPerDeg;
        s.poseTrusted = true;
        s.step();
        return s;
    }

    /**
     * Situation: auto-aim drives a route around the HIVE (far side, no tags); replan() is called mid-route.
     * Expected: on the next loop it plans again from where the robot is (a NEW route list, still APPROACH), then still scores 4.
     */
    @Test
    public void autoAimPlansTheRouteAgainFromWhereTheRobotIs() {
        double c = FieldGeometry.CENTER_IN;
        Pose2 start = Pose2.ofDegrees(c + 42.0, c + 30.0, 180.0);
        ShootWorld s = fused(start);
        s.held = true;
        s.step();
        assertEquals(s.last.message, AutoShootController.State.APPROACH, s.controller.state());
        List<double[]> before = s.last.waypoints;
        double firstLength = PathPlanner.length(start.x, start.y, before);
        s.run(1.0, AutoShootController.State.DONE, AutoShootController.State.FAULT);
        assertEquals(s.last.message, AutoShootController.State.APPROACH, s.controller.state());
        assertSame("the same route is kept while nothing changes", before, s.last.waypoints);
        s.controller.replan();
        s.step();
        assertEquals(AutoShootController.State.APPROACH, s.controller.state());
        assertNotSame("a new route from here", before, s.last.waypoints);
        double newLength = PathPlanner.length(s.x, s.y, s.last.waypoints);
        assertTrue("the new route starts where the robot is (" + newLength + " < " + firstLength + " in)", newLength < firstLength - 5.0);
        s.run(40.0, AutoShootController.State.DONE, AutoShootController.State.FAULT);
        assertEquals(s.last.message, AutoShootController.State.DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
    }

    /** Situation: replan() while idle, aligning (camera steering) or done. Expected: nothing changes. */
    @Test
    public void autoAimReplanDoesNothingOutsideARoute() {
        ShootWorld s = fused(Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 5.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0));
        s.controller.replan();
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        s.held = true;
        s.step();
        s.step();
        assertEquals(AutoShootController.State.ALIGN, s.controller.state());
        s.controller.replan();
        assertEquals(AutoShootController.State.ALIGN, s.controller.state());
        s.run(25.0, AutoShootController.State.DONE, AutoShootController.State.FAULT);
        assertEquals(AutoShootController.State.DONE, s.controller.state());
        s.controller.replan();
        assertEquals(AutoShootController.State.DONE, s.controller.state());
    }

    /** One park-assist loop at {@code pose} (standing still), button {@code held}. */
    private static ParkAssist.Outputs park(ParkAssist p, double t, Pose2 pose, boolean held) {
        ParkAssist.Inputs in = new ParkAssist.Inputs();
        in.nowSec = t;
        in.parkHeld = held;
        in.pose = pose;
        in.poseTrusted = true;
        in.speedInS = 0.0;
        return p.update(in);
    }

    /**
     * Situation: park assist drives its road from the far side; replan() is called; the robot has moved a little.
     * Expected: the next loop plans again (a new road list, DRIVING); replan() while PARKED or IDLE does nothing.
     */
    @Test
    public void parkAssistPlansTheRoadAgain() {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        ParkAssist p = new ParkAssist(Alliance.RED, field, planner, ParkAssist.Config.fromConstants());
        Pose2 start = Pose2.ofDegrees(110.0, 30.0, 90.0);
        p.replan();
        assertEquals(ParkAssist.State.IDLE, p.state());
        park(p, 0.00, start, false);
        ParkAssist.Outputs a = park(p, 0.02, start, true);
        assertEquals(ParkAssist.State.DRIVING, a.state);
        assertEquals(AutoShootController.DriveMode.FOLLOW, a.driveMode);
        ParkAssist.Outputs b = park(p, 0.04, start, true);
        assertSame(a.waypoints, b.waypoints);
        p.replan();
        ParkAssist.Outputs c = park(p, 0.06, new Pose2(start.x - 3.0, start.y + 4.0, start.heading), true);
        assertEquals(ParkAssist.State.DRIVING, c.state);
        assertNotSame("a new road from here", a.waypoints, c.waypoints);
        assertNotNull(p.plan());

        // Parked: replan() does nothing.
        Pose2 spot = p.plan().pose;
        ParkAssist.Outputs d = park(p, 0.08, spot, true);
        assertEquals(ParkAssist.State.PARKED, d.state);
        p.replan();
        assertEquals(ParkAssist.State.PARKED, p.state());
    }

    /**
     * Situation: the scoring-arc planner settings (BioBuzzRobot's auto-aim), planned from several places on the scoring side.
     * Expected: one range (the preferred range kept in the shot table band), cone Positioning.ARC_HALF_ANGLE_DEG, no azimuth cost, the
     * rest as the normal settings; every plan stands exactly on the arc.
     */
    @Test
    public void theScoringArcIsOneRangeInsideTheTable() {
        ShotTable table = ShotTable.fromConstants();
        ScoringPlanner.Config base = ScoringPlanner.Config.fromConstants(table);
        ScoringPlanner.Config arc = ScoringPlanner.Config.scoringArc(table);
        double margin = BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
        double want = Math.max(table.minRange() + margin, Math.min(table.maxRange() - margin, AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN));
        assertEquals(want, arc.preferredRangeIn, 0.0);
        assertTrue(arc.rangeMinIn >= table.minRange() + margin - 1e-9 && arc.rangeMinIn <= want);
        assertTrue(arc.rangeMaxIn <= table.maxRange() - margin + 1e-9 && arc.rangeMaxIn >= want);
        assertEquals(AutoAimSettings.Positioning.ARC_HALF_ANGLE_DEG, arc.coneHalfAngleDeg, 0.0);
        assertEquals(0.0, arc.azimuthCostPerDeg, 0.0);
        assertEquals(base.rotationCostPerDeg, arc.rotationCostPerDeg, 0.0);
        assertEquals(base.keepOutMarginIn, arc.keepOutMarginIn, 0.0);

        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, arc);
        CellSpec up = field.cell(Alliance.RED, field.initialUpSide(Alliance.RED));
        for (double[] p : new double[][]{{40.0, 20.0, 0.0}, {80.0, 25.0, 90.0}, {60.0, 45.0, -90.0}}) {
            ScoringPlanner.Solution sol = planner.solve(Pose2.ofDegrees(p[0], p[1], p[2]), up);
            assertTrue(sol.ok());
            assertTrue("range " + sol.rangeIn, sol.rangeIn >= arc.rangeMinIn - 1e-6 && sol.rangeIn <= arc.rangeMaxIn + 1e-6);
        }
    }
}
