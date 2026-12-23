package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.meta;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.number;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.source;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.topic;
import static org.firstinspires.ftc.teamcode.dashboard.KineticTopics.value;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Map;

import com.kinetic.Kinetic;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Tests {@link DashboardHooks}: each hook publishes its topic with the Kinetic role, group and units the app's cards look
 * for, never throws, and does nothing in competition mode. Kinetic is one shared object, so each test checks values it
 * wrote itself.
 */
public class DashboardHooksTest {
    private static final double EPS = 1e-9;
    private static final double BELOW = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;

    @After
    public void restore() {
        Kinetic.competitionMode(false);
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = BELOW;
        DashboardHooks.resetAtSpeedWindow();
    }

    /** Checks role, group and units of a topic (null = must not be set). */
    private static void assertMeta(String name, String role, String group, String units) {
        assertEquals(name + " role", role, meta(name, "role"));
        assertEquals(name + " group", group, meta(name, "group"));
        assertEquals(name + " units", units, meta(name, "units"));
    }

    // ---- loop time

    /** Writes to Robot/LoopMs so far (0 if the topic does not exist). */
    private static long loopMsWrites() {
        Topic t = KineticCore.get().topics().get("Robot/LoopMs");
        return t == null ? 0L : t.writeCount();
    }

    /** Body of DashboardHooks.loopTick() from the main source (tests may start in TeamCode or the repo root). */
    private static String loopTickBody() throws IOException {
        String src = source("dashboard/DashboardHooks.java");
        int start = src.indexOf("public static void loopTick()");
        assertTrue("loopTick() not found", start >= 0);
        int end = src.indexOf("\n    }\n", start);
        assertTrue("end of loopTick() not found", end > start);
        return src.substring(start, end);
    }

    /** loopTick 5 times, then once in competition mode: no throw, and our code never writes Robot/LoopMs. */
    @Test
    public void loopTickLeavesLoopTimeToKinetic() throws IOException {
        long before = loopMsWrites();
        for (int i = 0; i < 5; i++) {
            DashboardHooks.loopTick();
        }
        Kinetic.competitionMode(true);
        DashboardHooks.loopTick();
        // the shared core is not started in unit tests, so Kinetic.loop() sends nothing here
        assertEquals(before, loopMsWrites());

        String body = loopTickBody();
        assertTrue("loopTick() must call Kinetic.loop()", body.contains("Kinetic.loop();"));
        assertFalse("loopTick() must not put Robot/LoopMs", body.contains("Robot/LoopMs"));
    }

    // ---- drive target

    /** The hold target (Kinetic 1.8.2). */
    @Test
    public void targetIsSentAsTheKineticTargetPose() {
        Kinetic.setFieldFrame("pedro");          // as DashboardSetup does
        DashboardHooks.target(new Pose2(12.5, 30.25, 0.75));
        assertArrayEquals(new double[] {12.5, 30.25, 0.75}, (double[]) value("Field/Target"), EPS);
        assertEquals("targetPose", meta("Field/Target", "role"));
        assertEquals("pedro", meta("Field/Target", "frame"));
        assertEquals("Target", Kinetic.TARGET_POSE_NAME);
    }

    /** The same robot outline call as DashboardSetup, then a Target. */
    @Test
    public void theRobotExtentsReachTheFieldTopics() {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        double rear = BioBuzzConstants.Robot.REAR_EXTENT_IN;
        double left = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        double right = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
        Kinetic.setFieldFrame("pedro");
        Kinetic.setRobotExtents(front, rear, left, right);
        DashboardHooks.target(new Pose2(20.0, 40.0, 1.0));
        @SuppressWarnings("unchecked")
        Map<String, Object> robot = (Map<String, Object>) meta("Field/Target", "robot");
        assertNotNull("meta.robot was sent", robot);
        assertEquals(front, ((Number) robot.get("front")).doubleValue(), EPS);
        assertEquals(rear, ((Number) robot.get("rear")).doubleValue(), EPS);
        assertEquals(left, ((Number) robot.get("left")).doubleValue(), EPS);
        assertEquals(right, ((Number) robot.get("right")).doubleValue(), EPS);
        assertEquals(left + right, ((Number) robot.get("w")).doubleValue(), EPS);
        assertEquals(front + rear, ((Number) robot.get("l")).doubleValue(), EPS);

        // Kinetic 1.8.3: the size also goes out on its own, before any pose
        assertArrayEquals(new double[] {left + right, front + rear, front, rear, left, right},
                (double[]) value(Kinetic.ROBOT_SIZE_TOPIC), EPS);
        assertEquals("robotSize", meta(Kinetic.ROBOT_SIZE_TOPIC, "role"));
        assertEquals("in", meta(Kinetic.ROBOT_SIZE_TOPIC, "units"));
    }

    /** DashboardSetup sends the four distances from the center of rotation (Robot.*_EXTENT_IN), not a box centered on the pose. */
    @Test
    public void setupSendsTheRobotExtents() throws IOException {
        String src = source("dashboard/DashboardSetup.java").replaceAll("\\s+", " ");
        assertTrue(src.contains("Kinetic.setRobotExtents(BioBuzzConstants.Robot.FRONT_EXTENT_IN, BioBuzzConstants.Robot.REAR_EXTENT_IN, "
                + "BioBuzzConstants.Robot.LEFT_EXTENT_IN, BioBuzzConstants.Robot.RIGHT_EXTENT_IN);"));
        assertFalse("not the centered box any more", src.contains("Kinetic.setRobotSize("));
    }

    // ---- status

    /** The same status twice, then new levels: the repeat is skipped. */
    @Test
    public void statusSendsOnlyChanges() {
        DashboardHooks.status("ok", "Ready (status test)");
        assertEquals("Ready (status test)", value("Robot/Status"));
        assertEquals("ok", value("Robot/StatusLevel"));
        assertMeta("Robot/Status", "status", null, null);
        assertMeta("Robot/StatusLevel", "statusLevel", null, null);

        // something else writes the topic; the same pair again must not overwrite it
        Kinetic.put("Robot/Status", "written elsewhere");
        DashboardHooks.status("ok", "Ready (status test)");
        assertEquals("written elsewhere", value("Robot/Status"));

        DashboardHooks.status("warning", "Ready (status test)");
        assertEquals("warn", value("Robot/StatusLevel"));
        assertEquals("Ready (status test)", value("Robot/Status"));
        DashboardHooks.status("err", "Broken (status test)");
        assertEquals("error", value("Robot/StatusLevel"));
        assertEquals("Broken (status test)", value("Robot/Status"));

        Kinetic.competitionMode(true);
        DashboardHooks.status("ok", "Competition (status test)");
        assertEquals("Broken (status test)", value("Robot/Status"));
    }

    // ---- shooter

    /** Mechanism roles on the old names. */
    @Test
    public void shooterIsAKineticMechanism() {
        DashboardHooks.resetAtSpeedWindow();
        DashboardHooks.shooter(1300.0, 1250.0, false);
        assertMeta("Shooter/TargetTps", "setpoint", "Shooter", "ticks/s");
        assertMeta("Shooter/VelocityTps", "measured", "Shooter", "ticks/s");
        assertMeta("Shooter/AtSpeed", "atTarget", "Shooter", null);
        assertEquals(1300.0, number("Shooter/TargetTps"), EPS);
        assertEquals(1250.0, number("Shooter/VelocityTps"), EPS);
        assertEquals(Boolean.TRUE, value("Shooter/AtSpeed"));

        DashboardHooks.shooter(1300.0, 900.0, false);
        assertEquals(Boolean.FALSE, value("Shooter/AtSpeed"));

        // a live edit does NOT apply: the robot's own at-speed logic copied the window at INIT, so the flag must too
        BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC = 0.5;
        DashboardHooks.shooter(1300.0, 900.0, false);
        assertEquals(Boolean.FALSE, value("Shooter/AtSpeed"));
        // the next INIT (Launcher setup) takes it: 50% below the target lets 900 count
        DashboardHooks.resetAtSpeedWindow();
        DashboardHooks.shooter(1300.0, 900.0, false);
        assertEquals(Boolean.TRUE, value("Shooter/AtSpeed"));

        DashboardHooks.shooter(1300.0, Double.NaN, false);   // must not throw
        assertEquals(Boolean.FALSE, value("Shooter/AtSpeed"));

        Kinetic.competitionMode(true);
        DashboardHooks.shooter(1500.0, 1500.0, false);
        assertEquals(1300.0, number("Shooter/TargetTps"), EPS);
        assertEquals(Boolean.FALSE, value("Shooter/AtSpeed"));
    }

    /** Shooter/Shots (role launchCount, element pollen) goes 0, 1, 2, stays 2, then starts at 0 again. */
    @Test
    public void shotsCountDipsWhileFeedingAndRestartAtInit() throws InterruptedException {
        long refractoryMs = (long) Math.ceil(BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC * 1000.0) + 20L;
        DashboardHooks.resetAtSpeedWindow();
        DashboardHooks.shooter(1300.0, 1300.0, false);            // at speed: arms the counter
        assertEquals(0.0, number("Shooter/Shots"), EPS);
        assertEquals("launchCount", meta("Shooter/Shots", "role"));
        assertEquals("pollen", meta("Shooter/Shots", "element"));

        DashboardHooks.shooter(1300.0, 1000.0, true);             // dip while feeding = 1 POLLEN
        assertEquals(1.0, number("Shooter/Shots"), EPS);
        Thread.sleep(refractoryMs);
        DashboardHooks.shooter(1300.0, 1300.0, true);             // back at speed
        DashboardHooks.shooter(1300.0, 1000.0, true);             // second POLLEN
        assertEquals(2.0, number("Shooter/Shots"), EPS);
        Thread.sleep(refractoryMs);
        DashboardHooks.shooter(1300.0, 1300.0, false);
        Thread.sleep(320L);                                         // past the 0.3 s grace: a dip just after feeding still counts
        DashboardHooks.shooter(1300.0, 1000.0, false);            // dip without feeding: not a shot
        DashboardHooks.shooter(1300.0, Double.NaN, true);         // must not throw or count
        assertEquals(2.0, number("Shooter/Shots"), EPS);

        DashboardHooks.resetAtSpeedWindow();                      // next OpMode INIT
        DashboardHooks.shooter(0.0, 0.0, false);
        assertEquals(0.0, number("Shooter/Shots"), EPS);
    }

    /** Shooter/RangeIn = 40 with role targetRange, group Shooter, units in. */
    @Test
    public void rangeHasTargetRangeRole() {
        DashboardHooks.range(40.0);
        assertMeta("Shooter/RangeIn", "targetRange", "Shooter", "in");
        assertEquals(40.0, number("Shooter/RangeIn"), EPS);
        Kinetic.competitionMode(true);
        DashboardHooks.range(50.0);
        assertEquals(40.0, number("Shooter/RangeIn"), EPS);
    }

    // ---- field and drive

    /** A pose with speed, then without: Field/Robot with the tags used, heading in deg, velocity or NaN. */
    @Test
    public void poseSendsHeadingAndVelocity() {
        DashboardHooks.pose(new Pose2(10.0, 20.0, 0.5), 3.0, 4.0, 0.1, 2);
        double[] p = (double[]) value("Field/Robot");
        assertEquals(4, p.length);
        assertEquals(10.0, p[0], EPS);
        assertEquals(20.0, p[1], EPS);
        assertEquals(0.5, p[2], EPS);
        assertEquals(2.0, p[3], EPS);
        assertEquals("pose", topic("Field/Robot").kind());
        assertMeta("Robot/HeadingDeg", "heading", "Robot", "deg");
        assertEquals(Math.toDegrees(0.5), number("Robot/HeadingDeg"), EPS);
        assertMeta("Robot/Velocity", "chassisSpeeds", "Robot", "in/s, in/s, rad/s");
        assertArrayEquals(new double[]{3.0, 4.0, 0.1}, (double[]) value("Robot/Velocity"), EPS);

        DashboardHooks.pose(new Pose2(11.0, 20.0, 0.5), Double.NaN, Double.NaN, Double.NaN, 0);
        assertEquals(11.0, ((double[]) value("Field/Robot"))[0], EPS);
        double[] v = (double[]) value("Robot/Velocity");
        assertTrue(Arrays.toString(v), Double.isNaN(v[0]) && Double.isNaN(v[1]) && Double.isNaN(v[2]));

        DashboardHooks.pose(new Pose2(Double.NaN, Double.NaN, Double.NaN), Double.NaN, 0.0, 0.0, -1);   // must not throw
        assertEquals(0.0, ((double[]) value("Field/Robot"))[3], EPS);
        DashboardHooks.pose(null, 0.0, 0.0, 0.0, 0);
        DashboardHooks.target(null);
        DashboardHooks.start(null);

        Kinetic.competitionMode(true);
        DashboardHooks.pose(new Pose2(99.0, 99.0, 0.0), 1.0, 1.0, 1.0, 0);
        assertTrue(((double[]) value("Field/Robot"))[0] != 99.0);
    }

    /** Field/Robot says 0 tags, so a wrong odometry pose is never drawn as a green "tag fix". */
    @Test
    public void tagsInViewAreNotATagFix() {
        TagObservation a = TagObservation.withPosition(31, 2.0, 1.0, 0.8, 0.0, 30.0, 40.0, 12.0);
        TagObservation b = TagObservation.withPosition(32, -2.0, 1.0, 0.8, 0.0, 30.0, 30.0, 12.0);
        DashboardHooks.vision(frame(true, a, b), 20);
        assertEquals(2.0, number("Limelight/tagCount"), EPS);   // the raw count stays on its own topic
        DashboardHooks.pose(new Pose2(5.0, 6.0, 0.0), 0.0, 0.0, 0.0, 0);
        assertEquals(0.0, ((double[]) value("Field/Robot"))[3], EPS);
    }

    /** Tags used 0.1 s ago, 0.3 s ago, never, NaN, a negative age or count: the count only when fresh. */
    @Test
    public void tagsUsedOnlyWhenTheCameraJustCorrectedThePose() {
        assertEquals(3, DashboardHooks.tagsUsed(3, 0.1));
        assertEquals(3, DashboardHooks.tagsUsed(3, DashboardHooks.TAG_FIX_MAX_AGE_SEC));
        assertEquals(0, DashboardHooks.tagsUsed(3, 0.3));
        assertEquals(0, DashboardHooks.tagsUsed(3, Double.POSITIVE_INFINITY));
        assertEquals(0, DashboardHooks.tagsUsed(3, Double.NaN));
        assertEquals(0, DashboardHooks.tagsUsed(3, -1.0));
        assertEquals(0, DashboardHooks.tagsUsed(-2, 0.0));
    }

    /** The camera never corrected the pose, so the dashboard gets 0 tags, not the tags in view. */
    @Test
    public void estimatorSkippingTheCameraSendsNoTagFix() {
        FieldModel field = new FieldModel();
        FieldPoseEstimator est = new FieldPoseEstimator(field, null, FieldPoseEstimator.Config.fromConstants());
        TagObservation a = TagObservation.withPosition(31, 2.0, 1.0, 0.8, 0.0, 30.0, 40.0, 12.0);
        TagObservation b = TagObservation.withPosition(32, -2.0, 1.0, 0.8, 0.0, 30.0, 30.0, 12.0);
        Pose2 odom = new Pose2(0.0, 0.0, 0.0);
        double t = 0.0;
        for (int i = 0; i < 20; i++) {
            t += 0.02;
            VisionFrame f = new VisionFrame(VisionFrame.Status.OK, true, 0.02, t, Arrays.asList(a, b));
            est.update(t, odom, 200.0, 0.0, Double.NaN, f);   // far too fast for the camera
            assertEquals(0, DashboardHooks.tagsUsed(est.lastTagCount(), est.secondsSinceCamera(t)));
        }
        t += 0.02;
        est.update(t, odom, 0.0, 0.0, Double.NaN,
                new VisionFrame(VisionFrame.Status.OK, true, 0.02, t, Collections.<TagObservation>emptyList()));
        assertEquals(0, DashboardHooks.tagsUsed(est.lastTagCount(), est.secondsSinceCamera(t)));
    }

    /** As Manual TeleOp sends it: Robot/HeadingDeg = 90 with the odometry's meta. */
    @Test
    public void headingInDegrees() {
        DashboardHooks.heading(Math.PI / 2.0);
        assertMeta("Robot/HeadingDeg", "heading", "Robot", "deg");
        assertEquals(90.0, number("Robot/HeadingDeg"), EPS);
        Kinetic.competitionMode(true);
        DashboardHooks.heading(0.0);
        assertEquals(90.0, number("Robot/HeadingDeg"), EPS);
    }

    /** 4 wheel powers: Drive/&lt;wheel&gt;/power with role wheelPower and meta.wheel fl, fr, bl, br. */
    @Test
    public void wheelsForTheMecanumCard() {
        DashboardHooks.wheels(0.1, -0.2, 0.3, -0.4);
        String[] leaves = {"frontLeft", "frontRight", "backLeft", "backRight"};
        String[] ids = {"fl", "fr", "bl", "br"};
        double[] powers = {0.1, -0.2, 0.3, -0.4};
        for (int i = 0; i < 4; i++) {
            String name = "Drive/" + leaves[i] + "/power";
            assertMeta(name, "wheelPower", "Drive", "power");
            assertEquals(name, ids[i], meta(name, "wheel"));
            assertEquals(name, powers[i], number(name), EPS);
        }
        Kinetic.competitionMode(true);
        DashboardHooks.wheels(1.0, 1.0, 1.0, 1.0);
        assertEquals(0.1, number("Drive/frontLeft/power"), EPS);
    }

    // ---- vision

    private static VisionFrame frame(boolean newFrame, TagObservation... tags) {
        return new VisionFrame(VisionFrame.Status.OK, newFrame, 0.05, 1.0, Arrays.asList(tags));
    }

    /** Roles and units on each Limelight topic. */
    @Test
    public void visionTopicsHaveRoles() {
        TagObservation near = TagObservation.withPosition(31, 2.0, 1.0, 0.8, 0.0, 30.0, 40.0, 12.0);
        TagObservation side = TagObservation.bearingOnly(32, -5.0, 0.5, 0.3, 0.1);
        DashboardHooks.vision(frame(true, near, side), 10);
        assertMeta("Limelight/valid", "visionValid", "Limelight", null);
        assertEquals(Boolean.TRUE, value("Limelight/valid"));
        assertMeta("Limelight/tags", "tagIds", "Limelight", null);
        assertArrayEquals(new double[]{31.0, 32.0}, (double[]) value("Limelight/tags"), EPS);
        assertMeta("Limelight/tagCount", "tagCount", "Limelight", null);
        assertEquals(2.0, number("Limelight/tagCount"), EPS);
        assertMeta("Limelight/tagId", "tagId", "Limelight", null);
        assertEquals(31.0, number("Limelight/tagId"), EPS);
        assertMeta("Limelight/tx", "tx", "Limelight", "deg");
        assertEquals(2.0, number("Limelight/tx"), EPS);
        assertMeta("Limelight/ty", "ty", "Limelight", "deg");
        assertMeta("Limelight/ta", "ta", "Limelight", "%");
        assertMeta("Limelight/rangeIn", "targetRange", "Limelight", "in");
        assertEquals(50.0, number("Limelight/rangeIn"), EPS);   // floor range: hypot(30, 40)
        assertMeta("Limelight/ageMs", "latencyMs", "Limelight", "ms");
        assertEquals(50.0, number("Limelight/ageMs"), EPS);
        assertMeta("Limelight/status", "visionStatus", "Limelight", null);
        assertEquals("OK", value("Limelight/status"));
        assertEquals("in", meta("Limelight/forwardIn", "units"));
        assertEquals(30.0, number("Limelight/forwardIn"), EPS);

        // same count, no new frame: the IDs are not rebuilt
        TagObservation a = TagObservation.bearingOnly(33, 0.0, 0.0, 0.1, 0.0);
        TagObservation b = TagObservation.bearingOnly(34, 0.0, 0.0, 0.1, 0.0);
        DashboardHooks.vision(frame(false, a, b), 10);
        assertArrayEquals(new double[]{31.0, 32.0}, (double[]) value("Limelight/tags"), EPS);

        DashboardHooks.vision(VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 2.0), 10);
        assertEquals(Boolean.FALSE, value("Limelight/valid"));
        assertEquals(0, ((double[]) value("Limelight/tags")).length);
        assertEquals(0.0, number("Limelight/tagCount"), EPS);
        assertEquals("NOT_CONNECTED", value("Limelight/status"));

        Kinetic.competitionMode(true);
        DashboardHooks.vision(frame(true, near), 11);
        assertEquals(Boolean.FALSE, value("Limelight/valid"));
    }

    // ---- two-way inputs

    /** A ranged number, a dashboard edit, a robot value outside the range: slider meta. */
    @Test
    public void rangedSyncNumber() {
        String name = "Test/Ranged speed";
        assertEquals(50.0, DashboardHooks.syncNumber(name, 50.0, 0.0, 100.0, 5.0), EPS);
        Topic t = topic(name);
        assertTrue(t.writable());
        assertEquals(0.0, ((Number) meta(name, "min")).doubleValue(), EPS);
        assertEquals(100.0, ((Number) meta(name, "max")).doubleValue(), EPS);
        assertEquals(5.0, ((Number) meta(name, "step")).doubleValue(), EPS);

        // the gamepad changed it; the dashboard did not
        assertEquals(60.0, DashboardHooks.syncNumber(name, 60.0, 0.0, 100.0, 5.0), EPS);
        assertEquals(60.0, number(name), EPS);

        // the dashboard changed it
        KineticCore.get().topics().setValue(t, 80.0, KineticCore.now());
        assertEquals(80.0, DashboardHooks.syncNumber(name, 60.0, 0.0, 100.0, 5.0), EPS);
        assertEquals(80.0, DashboardHooks.syncNumber(name, 80.0, 0.0, 100.0, 5.0), EPS);

        // a robot value above the range is kept, not pulled down to the max
        String high = "Test/Ranged high";
        assertEquals(150.0, DashboardHooks.syncNumber(high, 150.0, 0.0, 100.0, 1.0), EPS);
        assertEquals(150.0, DashboardHooks.syncNumber(high, 150.0, 0.0, 100.0, 1.0), EPS);

        Kinetic.competitionMode(true);
        assertEquals(42.0, DashboardHooks.syncNumber(name, 42.0, 0.0, 100.0, 5.0), EPS);
    }

    /** Competition mode: toggle returns the robot value and the button never fires. */
    @Test
    public void inputsInCompetitionMode() {
        Kinetic.competitionMode(true);
        assertTrue(DashboardHooks.syncToggle("Test/Toggle", true));
        assertFalse(DashboardHooks.syncToggle("Test/Toggle", false));
        assertFalse(DashboardHooks.button("Test/Button"));
    }

    // ---- Reset heading button

    /** The Drive mode card shows the button; each click counts once; a click from before INIT, or in competition mode, does not. */
    @Test
    public void headingResetClicksCountOnce() {
        Kinetic.driveMode(Kinetic.DriveMode.FIELD);
        DashboardHooks.offerHeadingReset();
        assertNotNull("the card shows the button", meta(Kinetic.DRIVE_MODE_TOPIC, "reset"));
        assertFalse(DashboardHooks.headingResetClicked());
        clickResetHeading();
        assertTrue(DashboardHooks.headingResetClicked());
        assertFalse(DashboardHooks.headingResetClicked());
        clickResetHeading();
        DashboardHooks.offerHeadingReset();
        assertFalse("a click from before this run", DashboardHooks.headingResetClicked());
        clickResetHeading();
        Kinetic.competitionMode(true);
        assertFalse(DashboardHooks.headingResetClicked());
    }

    private static void clickResetHeading() {
        KineticCore.get().topics().setValue(topic(Kinetic.RESET_HEADING_TOPIC), Boolean.TRUE, KineticCore.now());
    }

    // ---- marks (Kinetic 1.8)

    /** Mark labels Kinetic logs while {@code r} runs (source "mark"). */
    private static List<String> marks(Runnable r) {
        final List<String> out = new ArrayList<String>();
        KineticCore.get().setLogSink((level, src, msg) -> {
            if ("mark".equals(src)) {
                out.add(msg);
            }
        });
        try {
            r.run();
        } finally {
            KineticCore.get().setLogSink(null);
        }
        return out;
    }

    /** One mark per change ("Auto step 1", "Auto step 2", "Auto done"), none in competition mode. */
    @Test
    public void routeStepsAreMarkedOncePerChange() {
        DashboardHooks.markRouteStep(5, RouteExecutor.Phase.MOVING);
        List<String> got = marks(() -> {
            RouteExecutor.Phase moving = RouteExecutor.Phase.MOVING;
            RouteExecutor.Phase done = RouteExecutor.Phase.FINISHED;
            DashboardHooks.markRouteStep(0, moving);
            DashboardHooks.markRouteStep(0, RouteExecutor.Phase.SHOOTING);
            DashboardHooks.markRouteStep(1, moving);
            DashboardHooks.markRouteStep(1, done);
            DashboardHooks.markRouteStep(1, done);
            Kinetic.competitionMode(true);
            DashboardHooks.markRouteStep(2, moving);
        });
        assertEquals(Arrays.asList("Auto step 1", "Auto step 2", "Auto done"), got);
    }

    /** At speed, then a dip while feeding: the mark "Shot 1". */
    @Test
    public void eachCountedShotIsMarked() {
        DashboardHooks.resetAtSpeedWindow();
        DashboardHooks.shooter(1300.0, 1300.0, false);
        List<String> got = marks(() -> {
            DashboardHooks.shooter(1300.0, 1000.0, true);
        });
        assertEquals(Collections.singletonList("Shot 1"), got);
    }
}
