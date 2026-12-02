package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.CameraModel;
import org.firstinspires.ftc.teamcode.autoshoot.core.ConstantsCheck;
import org.firstinspires.ftc.teamcode.autoshoot.core.VisionFrame;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.RouteRunnerHardware;
import org.firstinspires.ftc.teamcode.autoshoot.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.autoshoot.run.RoutePicker;
import org.firstinspires.ftc.teamcode.autoshoot.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.autoshoot.run.RunSettingsCheck;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.RouteMenuSync;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Autonomous OpMode. In INIT, gamepad 1 picks the route (D-pad up/down) and alliance (left = RED, right = BLUE); PLAY runs it.
 * A route with a checker ERROR, or one that waits for the HIVE tip while the Limelight is down, is REFUSED (the robot stays still).
 */
@Autonomous(name = "Auto Route Picker", group = "2 Autonomous", preselectTeleOp = "Manual TeleOp")
public class AutoRoutePicker extends OpMode {
    private Launcher launcher;
    private Intake intake;
    private CRServo servoLeft;
    private CRServo servoRight;
    private PedroDrive drive;
    private String driveNote = "";
    private LimelightVision vision;
    private String visionNote = "";
    private RouteRunnerHardware hardware;

    private RoutePicker picker;
    private RouteMenuSync menuSync;
    private ConstantsCheck.Report constantsReport;
    private Alliance shownAlliance;
    private RouteExecutor executor;
    private boolean running;
    private boolean savedAtEnd;
    private String refusedBecause = "";

    // Clock start times, in nanoseconds (System.nanoTime()).
    private long initNanos;
    private long startNanos;

    /** INIT: checks the constants, finds the hardware and builds the menu. */
    @Override
    public void init() {
        constantsReport = ConstantsCheck.run();
        ConstantsCheck.Report runReport = RunSettingsCheck.run();
        if (!constantsReport.ok() || !runReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors + " " + runReport.errors);
        }
        constantsReport.warnings.addAll(runReport.warnings);
        initNanos = System.nanoTime();

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        launcher = new Launcher();
        launcher.init(hardwareMap, telemetry);
        intake = new Intake();
        intake.init(hardwareMap);
        servoLeft = hardwareMap.get(CRServo.class, BioBuzzConstants.Hardware.LEFT_INTAKE_SERVO);
        servoRight = hardwareMap.get(CRServo.class, BioBuzzConstants.Hardware.RIGHT_INTAKE_SERVO);

        // Odometry is required: no route can run without it.
        try {
            drive = new PedroDrive(Constants.create(hardwareMap)).withPathSpeedLimit(Constants.foresightConfig.maxPathSpeed);
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            driveNote = "NO DRIVE (Pedro/Pinpoint failed: " + e.getMessage() + ")";
        }
        try {
            vision = new LimelightVision(hardwareMap, CameraModel.fromConstants());
            vision.start();
            visionNote = "Limelight started";
        } catch (RuntimeException e) {
            vision = null;
            visionNote = "NO Limelight (" + e.getMessage() + ")";
        }
        if (drive != null) {
            hardware = new RouteRunnerHardware(drive, launcher, intake, servoLeft, servoRight, vision);
        }
        picker = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        menuSync = new RouteMenuSync(RouteCatalog.all());
        DashboardHooks.routeStep(-1);         // the route plan on the dashboard is not running yet
        showAllianceColor();
    }

    /** INIT loop: reads the menu buttons and shows the choice on the screen. */
    @Override
    public void init_loop() {
        picker.buttons(
                GamepadButtons.pressed(gamepad1, BioBuzzConstants.Run.MENU_PREVIOUS_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, BioBuzzConstants.Run.MENU_NEXT_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, BioBuzzConstants.Run.MENU_RED_BUTTON),
                GamepadButtons.pressed(gamepad1, BioBuzzConstants.Run.MENU_BLUE_BUTTON));
        // The laptop dashboard can pick the route and alliance too (whichever changed last wins).
        menuSync.sync(picker);
        if (picker.alliance() != shownAlliance) {
            showAllianceColor();
        }
        if (vision != null) {
            vision.maintainPipeline();        // re-send pipeline 0 if the camera was still booting
        }
        VisionFrame.Status camera = visionStatus();
        // The READY/REFUSED verdict is the first line (with no odometry it says every route is refused); the drive and vision notes come after it.
        for (String line : picker.screen(camera, constantsReport.placeholders, drive == null ? driveNote : null)) {
            telemetry.addLine(line);
        }
        telemetry.addData("Drive", driveNote);
        telemetry.addData("Vision", visionNote);
        for (String w : constantsReport.warnings) {
            telemetry.addLine("Constants WARNING: " + w);
        }
        telemetry.update();
    }

    /** PLAY: if the choice is allowed, builds the runner and starts the clock. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        RoutePicker.Readiness ready = picker.readiness(visionStatus());
        if (drive == null) {
            refusedBecause = "there is no odometry: " + driveNote;
        } else if (!ready.canStart()) {
            refusedBecause = ready.refusal;
        }
        // The plan the robot runs (or refuses), on the dashboard's field once more at PLAY.
        DashboardHooks.plan(picker.choice(), picker.alliance());
        if (!refusedBecause.isEmpty()) {
            running = false;
            DashboardHooks.routeStep(-1);
            return;
        }
        executor = new RouteExecutor(picker.choice().analysis);
        running = true;
    }

    /** The loop: sense, decide, act, report. */
    @Override
    public void loop() {
        if (!running) {
            telemetry.addLine(">>> REFUSED, THE ROBOT STAYS STILL: " + refusedBecause);
            telemetry.update();
            return;
        }
        RouteExecutor.Inputs in = hardware.sense(secondsSince(startNanos), secondsSince(initNanos));
        RouteExecutor.Outputs out = executor.update(in);
        hardware.act(out);
        DashboardHooks.routeProgress(executor);   // the plan step running now (sent only when it changes)

        if (out.finished && !savedAtEnd) {
            executor.saveForTeleOp(in.pose, System.nanoTime());
            savedAtEnd = true;
        }
        telemetry.addData("Route", picker.choice().route.title() + " (" + picker.alliance() + ")");
        telemetry.addLine(out.status.line());
        telemetry.addData("Doing", out.status.doing);
        telemetry.addData("Pose", in.pose);
        telemetry.addData("HIVE up side", executor.tracker().upSide() + (executor.tracker().confirmed() ? " (seen)" : " (not confirmed)")
                + "   camera: " + in.frame.status);
        if (!out.status.stoppedBy.isEmpty()) {
            telemetry.addData("STOPPED", out.status.stoppedBy);
        }
        for (String problem : out.status.problems) {
            telemetry.addLine("PROBLEM: " + problem);
        }
        telemetry.update();
    }

    /** STOP: everything off, and the pose saved for the TeleOp. */
    @Override
    public void stop() {
        DashboardHooks.routeStep(-1);         // the route is not running any more
        if (hardware != null) {
            hardware.stopAll();
        }
        if (vision != null) {
            vision.stop();                    // stop the camera thread even without a drive
        }
        if (running && executor != null && drive != null) {
            executor.saveForTeleOp(drive.pose(), System.nanoTime());
        }
    }

    /** What the Limelight reports right now (a missing camera reports NOT_CONNECTED). */
    private VisionFrame.Status visionStatus() {
        VisionFrame frame = hardware != null ? hardware.camera(secondsSince(initNanos))
                : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, secondsSince(initNanos));
        return frame.status;
    }

    private static double secondsSince(long nanos) {
        return (System.nanoTime() - nanos) / 1.0e9;
    }

    /** Lights the gamepad light bar in the alliance color. */
    private void showAllianceColor() {
        shownAlliance = picker.alliance();
        double[] c = shownAlliance == Alliance.RED ? BioBuzzConstants.Controls.RED_LED : BioBuzzConstants.Controls.BLUE_LED;
        try {
            gamepad1.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }
}
