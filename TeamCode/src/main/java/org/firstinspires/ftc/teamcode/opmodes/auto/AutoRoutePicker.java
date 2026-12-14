package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.RouteMenuSync;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.GuardedPinpointLocalizer;
import org.firstinspires.ftc.teamcode.hardware.HubImu;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.hardware.PinpointInit;
import org.firstinspires.ftc.teamcode.hardware.RouteRunnerHardware;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.run.RunSettingsCheck;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Autonomous OpMode. In INIT, gamepad 1 picks the set of routes (LB / RB), the route in it (D-pad up/down) and the alliance
 * (left = RED, right = BLUE); PLAY runs it.
 * A route with a checker ERROR, or one that waits for the HIVE tip while the Limelight is down, is REFUSED (the robot stays still).
 * So is every route while the Pinpoint is not READY (a loose cable still builds the drive, but the pose would freeze).
 */
@Autonomous(name = "Auto Route Picker", group = "2 Autonomous", preselectTeleOp = "BioBuzzRobot")
public class AutoRoutePicker extends OpMode {
    private PedroDrive drive;
    private String driveNote = "";
    private GoBildaPinpointDriver pinpoint;
    /** Gyro zero check and restart check of the Pinpoint in INIT (null without a drive). */
    private PinpointInit pinpointInit;
    /** Pedro's localizer: refuses a bad Pinpoint reading before Pedro drives on it (null without a drive). */
    private GuardedPinpointLocalizer localizer;
    /** The Control Hub IMU: a second gyro the route runner compares the Pinpoint heading with. */
    private HubImu hubImu;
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
    /** Loops in a row that threw (a library glitch is skipped; this many in a row stops the robot). */
    private static final int MAX_FAILED_LOOPS = 5;
    private int failedLoops;
    /** The last exception a loop threw, for the screen (empty = none). */
    private String lastLoopError = "";
    /** True once the camera range note went to the Kinetic event log (once per run). */
    private boolean rangeNoteLogged;
    private String refusedBecause = "";
    // goBILDA RGB indicator light (optional)
    private IndicatorLight light;
    /** INIT clock times (s) the camera was last OK and the Pinpoint last READY; NaN = never. */
    private double lastCameraOkSec = Double.NaN;
    private double lastPinpointReadySec = Double.NaN;

    // Clock start times, in nanoseconds (System.nanoTime()).
    private long initNanos;
    private long startNanos;
    /** AUTO trace for the match log (tag PinpointInit.TAG): when the last loop ran and the last trace line was written (ns). */
    private long lastLoopNanos;
    private long lastTraceNanos;
    private boolean stopLogged;

    // What the laptop dashboard status line was last built from; a new line is built only when one of these changes.
    private int statusRouteIndex = -1;
    private Alliance statusAlliance;
    private VisionFrame.Status statusCamera;
    private boolean statusOdometryOk;
    private int statusStep = -1;
    private int statusProblems;
    private boolean statusStopped;
    private boolean statusFinished;

    /** INIT: checks the settings, finds the hardware and builds the menu. */
    @Override
    public void init() {
        constantsReport = ConstantsCheck.run();
        ConstantsCheck.Report runReport = RunSettingsCheck.run();
        if (!constantsReport.ok() || !runReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors + " " + runReport.errors);
        }
        constantsReport.warnings.addAll(runReport.warnings);
        initNanos = System.nanoTime();
        light = new IndicatorLight(hardwareMap);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        Launcher launcher = new Launcher();
        launcher.init(hardwareMap);
        Intake intake = new Intake();
        intake.init(hardwareMap);
        CRServo servoLeft = hardwareMap.get(CRServo.class, HardwareNames.LEFT_INTAKE_SERVO);
        CRServo servoRight = hardwareMap.get(CRServo.class, HardwareNames.RIGHT_INTAKE_SERVO);

        // Odometry is required: no route can run without it.
        try {
            localizer = Constants.guardedLocalizer(hardwareMap);
            drive = new PedroDrive(Constants.create(hardwareMap, localizer)).withAutoLimits(Constants.foresightConfig.maxVelocityConstraint);
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);   // the same device Pedro reads
            pinpointInit = new PinpointInit(pinpoint, Constants.localizerConfig);
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            localizer = null;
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
        hubImu = new HubImu(hardwareMap);     // never throws; without it the heading cross-check is off
        if (drive != null) {
            hardware = new RouteRunnerHardware(drive, launcher, intake, servoLeft, servoRight, vision, pinpoint, localizer, hubImu);
        }
        picker = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        menuSync = new RouteMenuSync(RouteCatalog.all());
        DashboardHooks.routeStep(-1);         // the route plan on the dashboard is not running yet
        showAllianceColor();
    }

    /** INIT loop: reads the menu buttons and shows the choice on the screen. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        picker.buttons(
                GamepadButtons.pressed(gamepad1, Controls.MENU_PREVIOUS_SET_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_NEXT_SET_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_PREVIOUS_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_NEXT_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON));
        // The laptop dashboard can pick the route and alliance too (whichever changed last wins).
        menuSync.sync(picker);
        if (picker.alliance() != shownAlliance) {
            showAllianceColor();
        }
        if (vision != null) {
            vision.maintainPipeline();        // re-send pipeline 0 if the camera was still booting
        }
        VisionFrame.Status camera = visionStatus();
        if (camera == VisionFrame.Status.OK) {
            lastCameraOkSec = secondsSince(initNanos);
        }
        String odometry = odometryProblem();
        if (pinpointInit != null) {
            pinpointInit.loop(secondsSince(initNanos));   // zeroes the gyro again once the robot is still (odometryProblem just read it)
            if (odometry == null) {
                odometry = pinpointInit.refusal();
            }
        }
        if (odometry == null) {
            lastPinpointReadySec = secondsSince(initNanos);
        }
        menuStatus(camera, odometry == null);
        // Light: alliance color when READY, orange flashing when REFUSED.
        light.show(LightPattern.init(picker.alliance(), odometry == null && picker.readiness(camera).canStart()), secondsSince(initNanos));
        // First line: READY or REFUSED (no odometry = every route refused). The drive and camera only when they failed.
        for (String line : picker.screen(camera, odometry)) {
            telemetry.addLine(line);
        }
        if (pinpointInit != null) {
            telemetry.addLine(pinpointInit.screenLine() + "   (Pinpoint firmware " + localizer.firmware()
                    + (localizer.firmware() >= 3 ? ", CRC check)" : ")"));
        }
        if (drive == null) {
            telemetry.addData("Drive", driveNote);
        }
        if (vision == null) {
            telemetry.addData("Vision", visionNote);
        }
        if (!hubImu.ok()) {
            telemetry.addData("Hub IMU", hubImu.note() + " (heading cross-check off)");
        }
        for (String w : constantsReport.warnings) {
            telemetry.addLine("Constants WARNING: " + w);
        }
        if (kineticLinkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        telemetry.update();
    }

    /**
     * Laptop dashboard status line in INIT: the route, the alliance and READY or REFUSED. Built only when one of them changes.
     * Never throws.
     */
    private void menuStatus(VisionFrame.Status camera, boolean odometryOk) {
        if (!kineticLinkOn()) {
            return;                           // competition mode: nothing is sent, so nothing is built
        }
        try {
            if (picker.routeIndex() == statusRouteIndex && picker.alliance() == statusAlliance && camera == statusCamera
                    && odometryOk == statusOdometryOk) {
                return;
            }
            statusRouteIndex = picker.routeIndex();
            statusAlliance = picker.alliance();
            statusCamera = camera;
            statusOdometryOk = odometryOk;
            boolean ready = odometryOk && picker.readiness(camera).canStart();
            String text = picker.choice().menuName + " (" + statusAlliance + "): " + (ready ? "READY" : "REFUSED, see DS");
            if (!constantsReport.warnings.isEmpty()) {
                text += ", " + constantsReport.warnings.size() + " constant warnings";
            }
            DashboardHooks.status(ready && constantsReport.warnings.isEmpty() ? "ok" : "warn", text);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** PLAY: if the choice is allowed, builds the runner and starts the clock. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        // One bad read right at PLAY must not refuse the route: OK within the grace time counts as OK.
        // A Pinpoint that really died is still caught: the route stops if it never shows the start pose or stays not READY.
        double initSec = secondsSince(initNanos);
        VisionFrame.Status camera = RoutePicker.playCamera(visionStatus(), initSec, lastCameraOkSec, AutoPlanning.Run.PLAY_GRACE_SEC);
        RoutePicker.Readiness ready = picker.readiness(camera);
        String odometry = odometryProblem();
        if (odometry != null && drive != null && RoutePicker.okRecently(initSec, lastPinpointReadySec, AutoPlanning.Run.PLAY_GRACE_SEC)) {
            odometry = null;
        }
        if (odometry == null && pinpointInit != null) {
            odometry = pinpointInit.refusal();       // a gyro that kept drifting after every zero
        }
        if (odometry != null) {
            refusedBecause = "there is no working odometry: " + odometry;
        } else if (!ready.canStart()) {
            refusedBecause = ready.refusal;
        } else {
            refusedBecause = settingsRefusal();   // the laptop can edit settings after INIT
        }
        // The plan the robot runs (or refuses), on the dashboard's field once more at PLAY.
        DashboardHooks.plan(picker.choice(), picker.alliance());
        if (refusedBecause.isEmpty()) {
            try {
                executor = new RouteExecutor(picker.choice().analysis);
            } catch (IllegalArgumentException e) {
                refusedBecause = "a setting edited after INIT is invalid: " + e.getMessage();
            }
        }
        // One line in the match log: what was chosen and how the odometry looked at PLAY (to compare with a bad run).
        RobotLog.ii(PinpointInit.TAG, "PLAY route=%s alliance=%s initSec=%.1f odometry=%s gyro=[%s] hubImu=%s refused=%s",
                picker.choice().menuName, picker.alliance(), initSec, odometry == null ? "ok" : odometry,
                pinpointInit != null ? pinpointInit.screenLine() : "none", hubImu != null ? hubImu.note() : "none",
                refusedBecause.isEmpty() ? "no" : refusedBecause);
        if (!refusedBecause.isEmpty()) {
            running = false;
            DashboardHooks.routeStep(-1);
            DashboardHooks.status("error", "REFUSED, the robot stays still: see DS");
            return;
        }
        running = true;
    }

    /**
     * Runs the INIT checks again at PLAY: "" if they pass, else why the route is refused. A table edited on the laptop after INIT
     * (for example a shot table row {0, 1300}) is caught here instead of crashing PLAY.
     */
    static String settingsRefusal() {
        ConstantsCheck.Report constants = ConstantsCheck.run();
        ConstantsCheck.Report run = RunSettingsCheck.run();
        if (constants.ok() && run.ok()) {
            return "";
        }
        return "settings edited after INIT are invalid: " + constants.errors + " " + run.errors;
    }

    /** The loop: sense, decide, act, report. */
    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        if (!running) {
            light.show(LightPattern.auto(picker.alliance(), RouteExecutor.Phase.STOPPED), secondsSince(initNanos));
            telemetry.addLine(">>> REFUSED, THE ROBOT STAYS STILL: " + refusedBecause);
            if (!lastLoopError.isEmpty()) {
                telemetry.addData("Error", lastLoopError);
            }
            telemetry.update();
            return;
        }
        RouteExecutor.Inputs in;
        RouteExecutor.Outputs out;
        try {
            in = hardware.sense(secondsSince(startNanos), secondsSince(initNanos));
            out = executor.update(in);
            hardware.act(out);
            failedLoops = 0;
        } catch (RuntimeException e) {
            // Never crash the OpMode: skip this loop and try again. Too many in a row: stop everything and stay still.
            failedLoops++;
            lastLoopError = e.toString();
            RobotLog.ee("AutoRoutePicker", e, "loop failed (" + failedLoops + " in a row)");   // in the match log
            if (failedLoops >= MAX_FAILED_LOOPS) {
                running = false;
                refusedBecause = "the route stopped after " + failedLoops + " failed loops in a row";
                try {
                    hardware.stopAll();
                } catch (RuntimeException ignored) {
                    // already stopping
                }
                logEvent("error", refusedBecause + ": " + lastLoopError);
            }
            telemetry.addData("Loop error", failedLoops + " in a row: " + lastLoopError);
            telemetry.update();
            return;
        }
        trace(in, out);
        DashboardHooks.routeProgress(executor);   // the plan step running now (sent only when it changes)
        routeStatus(out.status);
        light.show(LightPattern.auto(picker.alliance(), out.status.phase), secondsSince(initNanos));

        if (out.finished && !savedAtEnd) {
            executor.saveForTeleOp(System.nanoTime());
            savedAtEnd = true;
        }
        telemetry.addData("Route", picker.choice().menuName + " (" + picker.alliance() + ")");
        telemetry.addLine(out.status.line());
        telemetry.addData("Doing", out.status.doing);
        String shooter = executor.shooterLine();
        if (!shooter.isEmpty()) {
            telemetry.addData("Shooter", shooter);      // during a volley: measured / target tps, at speed, gate
        }
        String rangeNote = executor.cameraRangeNote();
        if (!rangeNote.isEmpty()) {
            telemetry.addData("CHECK", rangeNote);      // the camera's range was more than 3 in from the route's
            if (!rangeNoteLogged) {
                rangeNoteLogged = true;
                logEvent("warn", rangeNote);            // once, for the review afterwards (nothing in competition mode)
            }
        }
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

    /**
     * STOP: everything off, and the pose saved for the TeleOp: the last pose the route runner took from a READY Pinpoint,
     * not a new read (none after an odometry fault).
     */
    @Override
    public void stop() {
        DashboardHooks.routeStep(-1);         // the route is not running any more
        if (hardware != null) {
            hardware.stopAll();               // also ends the drive's move, so its speed limit comes off Pedro
        }
        if (vision != null) {
            vision.stop();                    // stop the camera thread even without a drive
        }
        if (running && executor != null) {
            executor.saveForTeleOp(System.nanoTime());
        }
    }

    /**
     * Laptop dashboard status line while the route runs: the step (info), a new problem (warn), or why it stopped (error).
     * Text is built only when the step, the problem count or the end state changes. Never throws.
     */
    private void routeStatus(RouteExecutor.Status s) {
        if (!kineticLinkOn()) {
            return;                           // competition mode: nothing is sent, so nothing is built
        }
        try {
            if (!s.stoppedBy.isEmpty()) {
                if (!statusStopped) {
                    statusStopped = true;
                    String text = "Stopped: " + s.stoppedBy;
                    DashboardHooks.status("error", text);
                    logEvent("warn", text);   // once, for the review afterwards
                }
                return;
            }
            if (s.finished) {
                if (!statusFinished) {
                    statusFinished = true;
                    DashboardHooks.status("ok", "Route finished");
                }
                return;
            }
            if (s.stepNumber != statusStep) {
                statusStep = s.stepNumber;
                DashboardHooks.status("info", "Step " + s.stepNumber + "/" + s.stepCount + ": " + s.stepText);
            }
            if (s.problems.size() != statusProblems) {
                statusProblems = s.problems.size();
                if (statusProblems > 0) {
                    DashboardHooks.status("warn", "Problem: " + s.problems.get(statusProblems - 1));
                }
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /**
     * Match log trace, 10 lines a second (also in competition mode): route time, loop time, pose, hub IMU yaw, turn rate, odometry
     * fault and the drive command. A robot that turns in place shows here as a heading that stays put while the IMU yaw runs away
     * (gyro drift), or as faults and refused readings. Never throws.
     */
    private void trace(RouteExecutor.Inputs in, RouteExecutor.Outputs out) {
        try {
            long now = System.nanoTime();
            double loopMs = lastLoopNanos == 0 ? 0.0 : (now - lastLoopNanos) / 1.0e6;
            lastLoopNanos = now;
            if (!out.status.stoppedBy.isEmpty() && !stopLogged) {
                stopLogged = true;
                RobotLog.ww(PinpointInit.TAG, "STOPPED at %.2f s: %s", in.nowSec, out.status.stoppedBy);
            }
            if (now - lastTraceNanos < 100_000_000L) {
                return;
            }
            lastTraceNanos = now;
            RobotLog.ii(PinpointInit.TAG, "trace t=%.2f loopMs=%.0f step=%d %s x=%.1f y=%.1f h=%.1f imu=%.1f w=%.0f fault=%s drive=%s",
                    in.nowSec, loopMs, out.status.stepNumber, out.status.phase, in.pose.x, in.pose.y, Math.toDegrees(in.pose.heading),
                    Math.toDegrees(in.imuYawRad), Math.toDegrees(in.omegaRadS), in.odometryFault.isEmpty() ? "-" : in.odometryFault, out.drive);
        } catch (RuntimeException ignored) {
            // the trace is optional
        }
    }

    /** One line in the Kinetic event log (source "auto"). Nothing in competition mode; never throws. */
    private static void logEvent(String level, String text) {
        try {
            if (!Kinetic.isCompetitionMode()) {
                Kinetic.log(level, "auto", text);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** True while Kinetic competition mode is OFF (the laptop link is on). False if Kinetic cannot answer. */
    private static boolean kineticLinkOn() {
        try {
            return !Kinetic.isCompetitionMode();
        } catch (Throwable ignored) {
            return false;
        }
    }

    /** Why no route can run on this odometry (null if it can): no drive, or a Pinpoint that is not READY. Reads it once. */
    private String odometryProblem() {
        if (drive == null) {
            return driveNote;
        }
        try {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            return RoutePicker.pinpointProblem(status == null ? "no status" : status.name());
        } catch (RuntimeException e) {
            return "the Pinpoint cannot be read: " + e.getMessage();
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
        double[] c = shownAlliance == Alliance.RED ? Controls.RED_LED : Controls.BLUE_LED;
        try {
            gamepad1.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }
}
