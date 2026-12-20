package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

import com.kinetic.KineticRobot;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;

/**
 * Checks the robot points of interest placed on the CAD model in Kinetic's 3D Field page (robot3d.json, Kinetic 1.9.8) against
 * our camera settings. The robot never reads the file: the camera numbers stay in BioBuzzConstants. Skipped until the file exists.
 * The tilt is not compared: 42.4 deg was fit on the robot (the CAD says 40, which left 3.5 in of error).
 */
public class Robot3dCameraTest {
    private static final String FILE = "src/main/assets/kinetic/robot/" + KineticRobot.FILE_NAME;
    /** Most the CAD lens point may differ from our settings (in). */
    private static final double POSITION_TOL_IN = 0.5;
    /** Most the CAD camera direction may differ from ours (deg). */
    private static final double YAW_TOL_DEG = 5.0;

    private static KineticRobot.Parsed load() throws Exception {
        File f = new File(FILE);
        if (!f.isFile()) {
            f = new File("TeamCode/" + FILE);   // run from the repo root (IDE)
        }
        assumeTrue("no " + FILE + " yet (Kinetic 3D Field page: Points of interest, then Align and save)", f.isFile());
        KineticRobot.Parsed robot = KineticRobot.parse(new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8));
        assertTrue(robot.error(), robot.ok());
        return robot;
    }

    /** Situation: robot3d.json in the project. Expected: Kinetic can read it. */
    @Test
    public void theFileIsReadable() throws Exception {
        load();
    }

    /** Situation: a "Camera" point in robot3d.json. Expected: the lens within 0.5 in and facing within 5 deg of our settings. */
    @Test
    public void theCadCameraMatchesOurCameraSettings() throws Exception {
        KineticRobot.Poi cam = load().poi("Camera");
        assumeTrue("robot3d.json has no point named Camera", cam != null);
        assertNotNull(cam);
        assertEquals("CAMERA_FORWARD_IN", BioBuzzConstants.Vision.CAMERA_FORWARD_IN, cam.xIn, POSITION_TOL_IN);
        assertEquals("CAMERA_LEFT_IN", BioBuzzConstants.Vision.CAMERA_LEFT_IN, cam.yIn, POSITION_TOL_IN);
        assertEquals("CAMERA_HEIGHT_IN", BioBuzzConstants.Vision.CAMERA_HEIGHT_IN, cam.zIn, POSITION_TOL_IN);
        double yawErr = Math.toDegrees(Angles.distance(Math.toRadians(cam.yawDeg), Math.toRadians(BioBuzzConstants.Vision.CAMERA_YAW_DEG)));
        assertTrue("CAMERA_YAW_DEG " + BioBuzzConstants.Vision.CAMERA_YAW_DEG + ", CAD " + cam.yawDeg, yawErr <= YAW_TOL_DEG);
    }
}
