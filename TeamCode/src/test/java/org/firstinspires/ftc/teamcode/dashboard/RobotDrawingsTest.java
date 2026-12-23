package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.topic;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.value;

import com.kinetic.Kinetic;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/** The drawings are sent only on a change, only with a laptop connected, and never in competition mode. */
public class RobotDrawingsTest {
    private final FieldModel field = new FieldModel();
    private final CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
    private final ScoringPlanner.Config cfg = ScoringPlanner.Config.scoringArc(ShotTable.fromConstants());

    @Before
    public void connect() {
        RobotDrawings.connected = () -> true;
    }

    @After
    public void restore() {
        Kinetic.competitionMode(false);
        RobotDrawings.clearShot();
        RobotDrawings.connected = Kinetic::isDashboardConnected;
    }

    private void shot(Pose2 hold) {
        RobotDrawings.shot(hold, cell, cfg, field.hiveFrame());
    }

    @Test
    public void theShotIsDrawnOnChangesAndCleared() {
        Pose2 hold = RouteShotGeometry.nominalPose(cell);
        shot(hold);
        String drawn = String.valueOf(value("Field/Shot"));
        assertTrue(drawn, drawn.contains("\"line\"") && drawn.contains("\"poly\"") && drawn.contains("\"rect\""));
        long writes = topic("Field/Shot").writeCount();
        shot(new Pose2(hold.x + 0.1, hold.y, hold.heading));
        shot(null);
        assertEquals("nothing new to draw", writes, topic("Field/Shot").writeCount());
        shot(new Pose2(hold.x + 3.0, hold.y, hold.heading));
        assertEquals(writes + 1, topic("Field/Shot").writeCount());
        RobotDrawings.clearShot();
        RobotDrawings.clearShot();
        assertEquals("cleared once", writes + 2, topic("Field/Shot").writeCount());
        assertFalse(String.valueOf(value("Field/Shot")).contains("\"line\""));

        RobotDrawings.connected = () -> false;
        shot(hold);
        RobotDrawings.connected = () -> true;
        Kinetic.competitionMode(true);
        shot(hold);
        assertEquals("no laptop, or competition mode", writes + 2, topic("Field/Shot").writeCount());
        Kinetic.competitionMode(false);
        shot(hold);
        assertEquals("drawn once the laptop is there", writes + 3, topic("Field/Shot").writeCount());
    }

    /** Every corner of the band is at the smallest or largest range, on the open side of the cell. */
    @Test
    public void theRangeBandIsWhereThePlannerMayShoot() {
        double[] xy = RobotDrawings.rangeBand(cell, cfg);
        for (int i = 0; i < xy.length; i += 2) {
            double range = Math.hypot(xy[i] - cell.originX, xy[i + 1] - cell.originY);
            assertEquals(i < xy.length / 2 ? cfg.rangeMaxIn : cfg.rangeMinIn, range, 1e-6);
            assertTrue((xy[i + 1] - cell.originY) * cell.side.ySign() > 0.0);
        }
    }

    @Test
    public void theGateAndShovelFollowTheirCommands() {
        RobotDrawings.mechanisms(true, true, false);
        double[] out = ((double[]) value("Gate and shovel/State")).clone();
        assertEquals(90.0 + BioBuzzConstants.Gate.OPEN_FROM_MIDDLE_DEG, out[1], 1e-9);
        assertTrue("out: forward and a little down: " + out[5], out[5] < 0.0 && out[5] > -45.0);
        RobotDrawings.mechanisms(false, false, false);
        double[] in = (double[]) value("Gate and shovel/State");
        assertEquals(90.0 + BioBuzzConstants.Gate.CLOSED_FROM_MIDDLE_DEG, in[1], 1e-9);
        assertEquals("the servo's swing", BioBuzzConstants.Shovel.EXTENDED_DEG - BioBuzzConstants.Shovel.STOWED_DEG, in[5] - out[5], 1e-9);

        long writes = topic("Gate and shovel/State").writeCount();
        RobotDrawings.mechanisms(false, false, false);
        RobotDrawings.connected = () -> false;
        RobotDrawings.mechanisms(true, false, false);
        assertEquals(writes, topic("Gate and shovel/State").writeCount());
    }
}
