package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.light.LightColor;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * ADD 2026-12-18 (field log 12-18 12:17:50: the menu said RED, the robot stood on the BLUE start and ran the RED route): the INIT
 * check of the camera's pose against the picked start. A warning and an orange light, never a refusal.
 */
public class StartAllianceCheckTest {
    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private final StartAllianceCheck check = new StartAllianceCheck(new TagPoseSolver(field, TagPoseSolver.Config.fromConstants()));

    /** The picked route's start, in the frame of {@code menu}. */
    private static Pose2 startOf(String id, Alliance menu) {
        return RouteCatalog.byId(id).forAlliance(menu).startPose();
    }

    /** The half-turn image of a pose (the other alliance's frame). */
    private static Pose2 turned(Pose2 p) {
        return Alliance.BLUE.fromRed(p, FieldGeometry.SIZE_IN);
    }

    /** The frame the Limelight gives a robot at {@code robot}: every tag of {@code cell}, with 3D positions (robot frame). */
    private VisionFrame frameFrom(Pose2 robot, CellSpec cell) {
        List<TagObservation> tags = new ArrayList<TagObservation>();
        for (int i = 0; i < cell.tagCount(); i++) {
            double f = robot.forwardOf(cell.tagFieldX(i), cell.tagRowY);
            double l = robot.leftOf(cell.tagFieldX(i), cell.tagRowY);
            double u = cell.tagRowZ;
            double[] tt = camera.txTyOf(f, l, u);
            tags.add(TagObservation.withPosition(cell.baseTagId + i, tt[0], tt[1], 0.4, camera.azimuthOf(tt[0], tt[1]), f, l, u));
        }
        return new VisionFrame(VisionFrame.Status.OK, true, 0.05, 1.0, tags);
    }

    /**
     * Situation: every catalog route's start, both alliances; the camera puts the robot exactly on the start the menu picked, or on its
     * half-turn image (the other alliance's start, as on 12-18).
     * Expected: on the picked start no warning; on the other alliance's start "CAMERA SAYS BLUE START, MENU SAYS RED" (or the reverse).
     */
    @Test
    public void theOtherAlliancesStartWarnsAndThePickedStartDoesNot() {
        for (Alliance menu : Alliance.values()) {
            Pose2 picked = startOf(FlowerRoutes.FLOWER_COLLECT_PARK, menu);
            assertNull(StartAllianceCheck.mismatch(picked, picked, menu));
            String w = StartAllianceCheck.mismatch(turned(picked), picked, menu);
            assertNotNull(menu + ": the other alliance's start", w);
            assertTrue(w, w.startsWith("CAMERA SAYS " + menu.opposite() + " START, MENU SAYS " + menu));
        }
    }

    /**
     * Situation: the camera near the other alliance's start, but turned too far (more than MIRROR_HEADING_DEG), or too far away
     * (more than MIRROR_POS_IN), or somewhere between the two starts.
     * Expected: no warning: only a pose that is clearly the other start warns. Within the limits (20 in, 40 deg off) it still warns.
     */
    @Test
    public void onlyAPoseClearlyAtTheOtherStartWarns() {
        Pose2 picked = startOf(FlowerRoutes.FLOWER_COLLECT_PARK, Alliance.RED);
        Pose2 mirror = turned(picked);
        double tooFarTurn = Math.toRadians(StartAllianceCheck.MIRROR_HEADING_DEG + 5.0);
        assertNull(StartAllianceCheck.mismatch(mirror.withHeading(mirror.heading + tooFarTurn), picked, Alliance.RED));
        double away = StartAllianceCheck.MIRROR_POS_IN + 2.0;
        Pose2 toCenter = towardCenter(mirror, away);
        assertNull(StartAllianceCheck.mismatch(toCenter, picked, Alliance.RED));
        Pose2 between = new Pose2((picked.x + mirror.x) / 2.0, (picked.y + mirror.y) / 2.0, mirror.heading);
        assertNull(StartAllianceCheck.mismatch(between, picked, Alliance.RED));
        Pose2 near = towardCenter(mirror, 20.0).withHeading(mirror.heading + Math.toRadians(40.0));
        assertNotNull(StartAllianceCheck.mismatch(near, picked, Alliance.RED));
    }

    /** {@code p} moved {@code in} inches toward the field center. */
    private static Pose2 towardCenter(Pose2 p, double in) {
        double dx = FieldGeometry.CENTER_IN - p.x;
        double dy = FieldGeometry.CENTER_IN - p.y;
        double d = Math.hypot(dx, dy);
        return new Pose2(p.x + dx / d * in, p.y + dy / d * in, p.heading);
    }

    /**
     * Situation: a RED robot near its HIVE sees the red audience cell's tags; the menu says BLUE with a start that is the half-turn image
     * of where the robot really is. Then the menu changes to RED with that real pose as its start. Then the camera loses the tags.
     * Expected: the camera's 2-tag pose gives "CAMERA SAYS RED START, MENU SAYS BLUE"; the menu change clears it; a frame with no tags
     * keeps the last verdict (no flicker), and one tag alone gives no pose.
     */
    @Test
    public void theCamerasTwoTagPoseDrivesTheWarning() {
        Pose2 robot = Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        VisionFrame frame = frameFrom(robot, cell);
        Pose2 seen = check.cameraPose(frame);
        assertNotNull("2+ tags give a pose", seen);
        assertTrue(seen + " vs " + robot, seen.distanceTo(robot) < 1.0);

        String w = check.update(frame, turned(robot), Alliance.BLUE);
        assertNotNull(w);
        assertTrue(w, w.startsWith("CAMERA SAYS RED START, MENU SAYS BLUE"));
        VisionFrame none = new VisionFrame(VisionFrame.Status.OK, true, 0.05, 1.1, new ArrayList<TagObservation>());
        assertEquals("kept while no new pose comes", w, check.update(none, turned(robot), Alliance.BLUE));
        assertNull("the menu changed: cleared", check.update(none, robot, Alliance.RED));
        assertNull("the camera agrees with the menu", check.update(frame, robot, Alliance.RED));
        assertNotNull("the warning again", check.update(frame, turned(robot), Alliance.BLUE));
        assertNotNull("kept within KEEP_SEC", check.update(atTime(none, 1.0 + StartAllianceCheck.KEEP_SEC - 0.1), turned(robot), Alliance.BLUE));

        List<TagObservation> one = new ArrayList<TagObservation>();
        one.add(frame.tags.get(0));
        assertNull("one tag gives no heading", check.cameraPose(new VisionFrame(VisionFrame.Status.OK, true, 0.05, 1.2, one)));
        assertNull("a camera that is down gives no pose", check.cameraPose(VisionFrame.unavailable(VisionFrame.Status.STALE, 1.3)));
    }

    /**
     * Situation: the robot stood on the other alliance's start (warning), then is moved to the right start, where the camera sees fewer
     * than 2 tags (or the frame goes STALE, or only old frames repeat) for longer than KEEP_SEC.
     * Expected: the warning is dropped after KEEP_SEC: it never keeps pushing the team to switch the menu on an old view.
     */
    @Test
    public void anOldWarningExpiresWithoutANewTwoTagPose() {
        Pose2 robot = Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
        VisionFrame frame = frameFrom(robot, field.cell(Alliance.RED, Side.AUDIENCE));
        assertNotNull(check.update(frame, turned(robot), Alliance.BLUE));
        List<TagObservation> one = new ArrayList<TagObservation>();
        one.add(frame.tags.get(0));
        double t = 1.0;
        for (; t < 1.0 + StartAllianceCheck.KEEP_SEC - 0.05; t += 0.05) {
            assertNotNull("t=" + t, check.update(new VisionFrame(VisionFrame.Status.OK, true, 0.05, t, one), turned(robot), Alliance.BLUE));
        }
        assertNull("one tag only, past KEEP_SEC", check.update(new VisionFrame(VisionFrame.Status.OK, true, 0.05, 1.0 + StartAllianceCheck.KEEP_SEC + 0.05, one),
                turned(robot), Alliance.BLUE));
        assertNotNull(check.update(atTime(frame, 5.0), turned(robot), Alliance.BLUE));
        assertNull("STALE past KEEP_SEC", check.update(VisionFrame.unavailable(VisionFrame.Status.STALE, 5.0 + StartAllianceCheck.KEEP_SEC + 0.05),
                turned(robot), Alliance.BLUE));
        assertNotNull(check.update(atTime(frame, 10.0), turned(robot), Alliance.BLUE));
        VisionFrame repeat = new VisionFrame(VisionFrame.Status.OK, false, 0.05, 10.0 + StartAllianceCheck.KEEP_SEC + 0.05, frame.tags);
        assertNull("an old frame repeated does not renew it", check.update(repeat, turned(robot), Alliance.BLUE));
    }

    /** {@code f} with its clock set to {@code nowSec}. */
    private static VisionFrame atTime(VisionFrame f, double nowSec) {
        return new VisionFrame(f.status, f.newFrame, f.ageSec, nowSec, f.tags);
    }

    /** Situation: the INIT light with and without the warning. Expected: orange (slow flash) with it, the normal light without it. */
    @Test
    public void theLightTurnsOrangeOnlyWithTheWarning() {
        LightPattern ready = LightPattern.init(Alliance.RED, true);
        assertSame(ready, StartAllianceCheck.light(ready, null));
        LightPattern warn = StartAllianceCheck.light(ready, "CAMERA SAYS BLUE START, MENU SAYS RED");
        assertEquals(LightColor.ORANGE, warn.color);
        assertEquals(LightPattern.Flash.SLOW, warn.flash);
    }
}
