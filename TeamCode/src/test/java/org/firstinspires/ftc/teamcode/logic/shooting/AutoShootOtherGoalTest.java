package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * AUTO's first volley trusts the start belief when the camera sees none of our tags, but not while it sees the OTHER alliance's tags:
 * the robot then runs the wrong route, says so and does not shoot.
 */
public class AutoShootOtherGoalTest {
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;

    private static final Pose2 C1 = Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);

    /** A RED robot at the C1 start whose camera sees none of our tags, but (if {@code otherGoal}) two BLUE HIVE tags in every frame. */
    private static ShootWorld world(final boolean otherGoal) {
        Pose2 c1 = C1;
        ShootWorld s = new ShootWorld(Alliance.RED, c1, false) {
            @Override
            public VisionFrame makeFrame() {
                VisionFrame f = super.makeFrame();
                if (!otherGoal || !f.usable()) {
                    return f;
                }
                CellSpec blue = field.cell(Alliance.BLUE, Side.AUDIENCE);
                List<TagObservation> tags = new ArrayList<TagObservation>(f.tags);
                tags.add(TagObservation.bearingOnly(blue.baseTagId, -3.0, 5.0, 0.3, Math.PI));
                tags.add(TagObservation.bearingOnly(blue.baseTagId + 1, 3.0, 5.0, 0.3, Math.PI));
                return new VisionFrame(f.status, f.newFrame, f.ageSec, f.nowSec, tags);
            }
        };
        s.ctrlCfg.trustStartBeliefIfBlind = true;     // AUTO's first volley
        s.ctrlCfg.maxUnseenFlips = 0;
        s.dropoutRate = 1.0;                           // none of our tags
        return s;
    }

    /** AUTO first volley, our tags never seen, the BLUE HIVE's tags in view. */
    @Test
    public void theOtherAlliancesTagsStopTheBlindTrust() {
        ShootWorld s = world(true);
        s.step();
        s.held = true;
        boolean sawTheNote = false;
        while (s.t < 40 && s.controller.state() != FAULT && s.controller.state() != DONE) {
            s.step();
            sawTheNote |= s.last.message.contains("camera sees the OTHER goal");
        }
        s.assertFault(AutoShootController.Fault.HIVE_NOT_VISIBLE);
        assertEquals("nothing fired", 0, s.shotsFired);
        assertTrue("the waiting line names the other goal", sawTheNote);
        assertEquals("Stopped: camera sees the OTHER goal", s.last.message);
        assertTrue(s.controller.faultText(), s.controller.faultText().contains("HIVE_NOT_VISIBLE (camera sees the OTHER goal)"));
    }

    /** AUTO first volley, our tags hidden, one tag of the BLUE cell NEXT to ours seen off to the side of the aim, as from C1. */
    @Test
    public void theNeighbouringOtherCellOffToTheSideKeepsTheBlindTrust() {
        Pose2 c1 = C1;
        final CellSpec blue = new FieldModel().cell(Alliance.BLUE, Side.AUDIENCE);
        final double az = Angles.error(c1.heading,
                Math.atan2(blue.tagRowY - c1.y, blue.tagFieldX(0) - c1.x));
        assertTrue("the neighbouring cell is off to the side: " + Math.toDegrees(az),
                Math.abs(Math.abs(Math.toDegrees(az)) - 180.0) > 15.0);
        ShootWorld s = new ShootWorld(Alliance.RED, c1, false) {
            @Override
            public VisionFrame makeFrame() {
                VisionFrame f = super.makeFrame();
                if (!f.usable()) {
                    return f;
                }
                Pose2 p = pose();             // where the neighbouring tag really is as the robot turns to aim
                double now = Angles.error(p.heading, Math.atan2(blue.tagRowY - p.y, blue.tagFieldX(0) - p.x));
                List<TagObservation> tags = new ArrayList<TagObservation>(f.tags);
                tags.add(TagObservation.bearingOnly(blue.baseTagId, -Math.toDegrees(now), 5.0, 0.2, now));
                return new VisionFrame(f.status, f.newFrame, f.ageSec, f.nowSec, tags);
            }
        };
        s.ctrlCfg.trustStartBeliefIfBlind = true;
        s.ctrlCfg.maxUnseenFlips = 0;
        s.dropoutRate = 1.0;
        s.step();
        s.shoot(40);
        s.assertDone();
        assertEquals(4, s.shotsIntoUpCell);
    }

    /** The same without the other alliance's tags (a camera that sees nothing). Expected: the blind trust still shoots all 4. */
    @Test
    public void withoutTheOtherAlliancesTagsTheBlindTrustStillShoots() {
        ShootWorld s = world(false);
        s.step();
        s.shoot(40);
        s.assertDone();
        assertEquals(4, s.shotsIntoUpCell);
    }
}
