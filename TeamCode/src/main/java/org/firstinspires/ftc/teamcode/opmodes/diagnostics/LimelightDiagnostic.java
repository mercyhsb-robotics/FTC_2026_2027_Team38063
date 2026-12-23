package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import java.util.List;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * What the Limelight sees and what auto-shoot makes of it, with the robot standing on the stated pose.
 * Checks: tag IDs 30-45; tx + = right, ty + = up; UP/DOWN correct; implied position = stated pose.
 */
@TeleOp(name = "Limelight Diagnostic", group = "5 Tuning")
public class LimelightDiagnostic extends OpMode {
    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private ClusterAnalyzer analyzer;
    private LimelightVision vision;          // null = no camera ("problem" says why)
    private Alliance alliance = Alliance.RED;
    private long startNanos;
    private String problem = "";

    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_VISION);
        analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        try {
            vision = new LimelightVision(hardwareMap, camera);
            vision.start();
        } catch (RuntimeException e) {
            com.qualcomm.robotcore.util.RobotLog.ww("LimelightDiagnostic", "No Limelight: " + e.getMessage());
            problem = "NO LIMELIGHT: in Configure Robot scan for devices (Ethernet), name it '" + HardwareNames.LIMELIGHT + "'";
        }
    }

    @Override
    public void init_loop() {
        DashboardHooks.loopTick();
        if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON)) {
            alliance = Alliance.RED;
        } else if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON)) {
            alliance = Alliance.BLUE;
        }
        if (vision != null) {
            vision.maintainPipeline();
            addLines("Limelight: " + vision.statusText() + (vision.pipelineSelected() ? "" : "  starting"));
        } else {
            addLines(problem);
        }
        Alliance other = alliance.opposite();
        telemetry.addLine(alliance + " alliance; "
                + (other == Alliance.RED ? Controls.ALLIANCE_RED_BUTTON : Controls.ALLIANCE_BLUE_BUTTON).label() + ": " + other);
    }

    private void addLines(String text) {
        for (String line : ScreenText.wrap(text)) {
            telemetry.addLine(line);
        }
    }

    @Override
    public void start() {
        startNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();
        double now = (System.nanoTime() - startNanos) / 1.0e9;
        // the robot must really stand here
        Pose2 stated = alliance.fromRed(Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG),
                field.size());
        telemetry.addLine(String.format(java.util.Locale.US, "Place robot at %s %.0f, %.0f, %.0f deg", alliance, stated.x, stated.y,
                stated.headingDegrees()));
        if (vision == null) {
            addLines(problem);
            return;
        }

        VisionFrame frame = vision.read(now);
        telemetry.addData("Frame", frame.status + String.format("  %.0f ms  tags %d", frame.ageSec * 1000, frame.tags.size()));
        if (!vision.lastProblem().isEmpty()) {
            telemetry.addLine(ScreenText.fit("Problem: " + vision.lastProblem()));
        }
        if (vision.wrongTagFamily()) {
            telemetry.addLine("WRONG TAG FAMILY: pipeline needs " + HardwareNames.EXPECTED_TAG_FAMILY);
        }
        for (TagObservation t : frame.tags) {
            if (!t.hasPosition) {
                telemetry.addLine("tag " + t.id + ": no 3D (turn on Full 3D)");
            }
        }

        // no odometry here: the stated heading
        List<ClusterView> views = analyzer.analyze(alliance, stated.heading, frame.tags);
        if (views.isEmpty()) {
            telemetry.addLine("No HIVE cell in view");
        }
        for (ClusterView v : views) {
            telemetry.addData("Cell " + v.cell.side, v.orientation + "  " + v.tagCount + " tags");
            if (v.hasGeometry) {
                telemetry.addData("  range / aim", String.format("%.1f in / %.1f deg", v.rangeIn, Math.toDegrees(v.aimErrorRad)));
                // small = the camera mount constants are right
                telemetry.addData("  dx / dy", String.format("%.1f / %.1f in", v.impliedX - stated.x, v.impliedY - stated.y));
            }
        }
    }

    @Override
    public void stop() {
        if (vision != null) {
            vision.stop();
        }
    }
}
