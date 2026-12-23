package org.firstinspires.ftc.teamcode.opmodes.auto;

import java.util.Collections;
import java.util.List;
import java.util.Locale;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose;
import org.firstinspires.ftc.teamcode.dashboard.RobotDrawings;
import org.firstinspires.ftc.teamcode.dashboard.RouteMenuSync;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.GuardedPinpointLocalizer;
import org.firstinspires.ftc.teamcode.hardware.HubImu;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.hardware.PinpointInit;
import org.firstinspires.ftc.teamcode.hardware.RouteRunnerHardware;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.MenuMemory;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.run.RunSettingsCheck;
import org.firstinspires.ftc.teamcode.logic.run.StartAllianceCheck;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.opmodes.OpModeSetup;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * The autonomous OpMode. In INIT, gamepad 1 picks the set, the route, the alliance and the park side (buttons: {@code Controls}); PLAY
 * runs it. REFUSED (the robot stays still): a route with a checker ERROR, a tip-waiting route without the Limelight, and every route
 * while the Pinpoint is not READY.
 */
@Autonomous(name = "Auto Route Picker", group = "2 Autonomous", preselectTeleOp = "BioBuzzRobot")
public class AutoRoutePicker extends OpMode {
    /** This many failed loops in a row stop the robot. */
    private static final int MAX_FAILED_LOOPS = 5;

    private PedroDrive drive;                       // null without Pedro or the Pinpoint: then no route can run
    private String driveNote = "";
    private GoBildaPinpointDriver pinpoint;
    private PinpointInit pinpointInit;              // zeroes and checks the Pinpoint's gyro in INIT (null without a drive)
    private GuardedPinpointLocalizer localizer;     // refuses a bad Pinpoint reading before Pedro drives on it (null without a drive)
    private HubImu hubImu;                          // second gyro for the heading cross-check
    private LimelightVision vision;
    private RouteRunnerHardware hardware;
    private Shovel shovel;
    private IndicatorLight light;

    private RoutePicker picker;
    private RouteMenuSync menuSync;
    private StartAllianceCheck startCheck;          // warns if the camera sees the other alliance's start
    private ConstantsCheck.Report constantsReport;
    private Alliance shownAlliance;
    private boolean menuReadyLogged;
    private final AutoRunLog log = new AutoRunLog();

    private RouteExecutor executor;
    private boolean running;
    private boolean savedAtEnd;
    private int failedLoops;                        // in a row
    // Why the robot stays still: in full for the match log, and in a few words for the screen.
    private String refusedBecause = "";
    private String refusedShort = "";
    // PLAY before "Gyro: OK": the first drive still waits for the zero.
    private boolean gyroHolding;
    private String gyroWarning = "";
    // INIT times (s) the camera was last OK and the Pinpoint last READY; NaN = never.
    private double lastCameraOkSec = Double.NaN;
    private double lastPinpointReadySec = Double.NaN;
    private long initNanos;
    private long startNanos;

    /** INIT: checks the settings, finds the hardware and builds the menu. */
    @Override
    public void init() {
        ActionLog.start("Auto Route Picker: INIT");
        DashboardHooks.tab(DashboardHooks.TAB_ROUTE);
        RobotDrawings.clearShot();
        constantsReport = ConstantsCheck.run();
        ConstantsCheck.Report runReport = RunSettingsCheck.run();
        if (!constantsReport.ok() || !runReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors + " " + runReport.errors);
        }
        constantsReport.warnings.addAll(runReport.warnings);
        initNanos = System.nanoTime();
        light = new IndicatorLight(hardwareMap);

        OpModeSetup.bulkCaching(hardwareMap);
        Launcher launcher = new Launcher();
        launcher.init(hardwareMap);
        Intake intake = new Intake();
        intake.init(hardwareMap);
        shovel = new Shovel();
        shovel.init(hardwareMap);             // STOWED and held from INIT on

        try {
            localizer = Constants.guardedLocalizer(hardwareMap);
            drive = new PedroDrive(Constants.create(hardwareMap, localizer)).withAutoLimits(Constants.foresightConfig.maxVelocityConstraint);
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
            pinpointInit = new PinpointInit(pinpoint, Constants.localizerConfig);
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            localizer = null;
            driveNote = "NO DRIVE (Pedro/Pinpoint failed: " + e.getMessage() + ")";
        }
        String visionNote;
        try {
            vision = new LimelightVision(hardwareMap, CameraModel.fromConstants());
            vision.start();
            visionNote = "Limelight started";
        } catch (RuntimeException e) {
            vision = null;
            visionNote = "NO Limelight (" + e.getMessage() + ")";
        }
        hubImu = new HubImu(hardwareMap);
        ActionLog.log("drive: " + driveNote + "; camera: " + visionNote + "; hub IMU: " + (hubImu.ok() ? "ok" : hubImu.note()));
        for (String w : constantsReport.warnings) {
            ActionLog.log("settings WARNING: " + w);
        }
        if (drive != null) {
            hardware = new RouteRunnerHardware(drive, launcher, intake, shovel, vision, pinpoint, localizer, hubImu);
        }
        picker = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        picker.warmUpInBackground();          // the other park side takes 2.5 s: a STOP during it in init_loop restarted the app
        // Open on the last INIT's choice: a menu back on RED once ran RED on BLUE.
        String kept = MenuMemory.describe();
        ActionLog.log(MenuMemory.restoreInto(picker) ? "menu restored from the last INIT: " + kept : "menu opens fresh (kept: " + kept + ")");
        startCheck = new StartAllianceCheck(new TagPoseSolver(new FieldModel(), TagPoseSolver.Config.fromConstants()));
        menuSync = new RouteMenuSync(RouteCatalog.all());
        String fromLaptop = menuSync.adoptLaptopPick(picker);
        if (!fromLaptop.isEmpty()) {
            ActionLog.log("menu from the laptop: " + fromLaptop);
        }
        DashboardHooks.routeStep(-1);         // no plan is running
        showAllianceColor();
    }

    /** INIT loop: reads the menu buttons and shows the choice on the screen. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();
        picker.buttons(
                GamepadButtons.pressed(gamepad1, Controls.MENU_PREVIOUS_SET_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_NEXT_SET_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_PREVIOUS_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_NEXT_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_PARK_SIDE_BUTTON));
        menuSync.sync(picker);
        MenuMemory.remember(picker);          // the next INIT opens on this choice
        if (!menuReadyLogged && picker.sidesChecked()) {
            menuReadyLogged = true;
            ActionLog.log("menu ready " + picker.warmUpMs() + " ms" + (picker.warmUpError().isEmpty() ? "" : " (warm-up stopped: " + picker.warmUpError() + ")"));
        }
        ActionLog.gamepad("gamepad1", gamepad1);
        ActionLog.change("menu", picker.choice().route.id() + ", " + picker.alliance() + ", park " + picker.parkSide());
        if (picker.alliance() != shownAlliance) {
            showAllianceColor();
        }
        if (vision != null) {
            vision.maintainPipeline();        // re-send pipeline 0 if the camera was still booting
        }
        VisionFrame frame = cameraFrame();
        VisionFrame.Status camera = frame.status;
        if (camera == VisionFrame.Status.OK) {
            lastCameraOkSec = secondsSince(initNanos);
        }
        String startWarning;
        try {
            startWarning = startCheck.update(frame, picker.choice().route.startPose(), picker.alliance());
        } catch (RuntimeException e) {
            startWarning = null;              // the check is only a warning
        }
        ActionLog.change("camera start check", startWarning == null ? "ok" : StartAllianceCheck.screenLine(startWarning),
                startWarning == null ? "" : " (" + startWarning + ")");
        String odometry = odometryProblem();
        if (pinpointInit != null) {
            pinpointInit.loop(secondsSince(initNanos));   // zeroes the gyro again once the robot is still
            if (odometry == null) {
                odometry = pinpointInit.refusal();
            }
        }
        if (odometry == null) {
            lastPinpointReadySec = secondsSince(initNanos);
        }
        log.menuStatus(picker, camera, odometry == null, constantsReport.warnings.size());
        light.show(StartAllianceCheck.light(LightPattern.init(picker.alliance(), odometry == null && picker.readiness(camera).canStart()),
                startWarning), secondsSince(initNanos));
        log.init(picker, camera, odometry, localizer);
        initScreen(camera, odometry, startWarning);
    }

    /** The INIT screen: alerts first, then the verdict and the choice (RoutePicker.screen). */
    private void initScreen(VisionFrame.Status camera, String odometry, String startWarning) {
        if (startWarning != null) {
            telemetry.addLine(">>> " + StartAllianceCheck.screenLine(startWarning));
        }
        List<String> gyroLines = pinpointInit != null ? pinpointInit.screenLines() : Collections.<String>emptyList();
        boolean gyroOk = pinpointInit != null && pinpointInit.gyroOk();
        for (int i = gyroOk ? 1 : 0; i < gyroLines.size(); i++) {
            telemetry.addLine(gyroLines.get(i));       // "Gyro: OK" goes under the verdict; anything else up here
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO (port 3)");
        }
        if (!hubImu.ok()) {
            telemetry.addLine("Hub IMU off: no heading cross-check");
        }
        String settings = ScreenText.settingsLine(constantsReport.warnings.size());
        if (settings != null) {
            telemetry.addLine(settings);
        }
        if (BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN <= 0.0) {
            telemetry.addLine("AprilTag odometry reset OFF");
        }
        double trim1 = BioBuzzConstants.Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN;
        double trim2 = BioBuzzConstants.Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN;
        if (trim1 != 0.0 || trim2 != 0.0) {
            telemetry.addLine(String.format(Locale.ROOT, "FLOWER trim (in): 1 %+.2f, 2 %+.2f", trim1, trim2));
        }
        telemetry.addLine(BioBuzzConstants.Shovel.screenLine());
        if (DashboardHooks.linkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        List<String> screen = picker.screen(camera, odometry);
        for (int i = 0; i < screen.size(); i++) {
            telemetry.addLine(screen.get(i));
            if (i == 0 && gyroOk) {
                telemetry.addLine(gyroLines.get(0));
            }
        }
        telemetry.update();
    }

    /** PLAY: if the choice is allowed, builds the runner and starts the clock. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        try {
            picker.finishRestore();           // a restored park side that is still being checked
        } catch (RuntimeException e) {
            ActionLog.log("restored park side not put in: " + e);
        }
        MenuMemory.remember(picker);
        DashboardHooks.tab(DashboardHooks.TAB_AUTO);
        ActionLog.start("Auto Route Picker: PLAY " + picker.choice().route.id() + ", " + picker.alliance() + ", park " + picker.parkSide());
        // One bad read right at PLAY must not refuse the route: OK within the grace time counts. The route still stops if the Pinpoint
        // never shows the start pose or stays not READY.
        double initSec = secondsSince(initNanos);
        VisionFrame.Status camera = RoutePicker.playCamera(cameraFrame().status, initSec, lastCameraOkSec, AutoPlanning.Run.PLAY_GRACE_SEC);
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
            refusedShort = RoutePicker.odometryLine(odometry);
        } else if (!ready.canStart()) {
            refusedBecause = ready.refusal;
            refusedShort = ready.shortRefusal;
        } else {
            refusedBecause = settingsRefusal();   // the laptop can edit settings after INIT
            refusedShort = "settings invalid (match log)";
        }
        DashboardHooks.plan(picker.choice(), picker.alliance());
        if (refusedBecause.isEmpty()) {
            try {
                picker.choice().analysis.latePlan();     // slow: built now, not in the middle of the route
                picker.choice().analysis.giveUpPlan();
                executor = new RouteExecutor(picker.choice().analysis);
            } catch (IllegalArgumentException e) {
                refusedBecause = "a setting edited after INIT is invalid: " + e.getMessage();
                refusedShort = "settings invalid (match log)";
            }
        }
        if (executor != null && refusedBecause.isEmpty()) {
            try {
                // Kinetic's pose filter, only for the hub log (PoseCmp)
                executor.useShadow(KineticFusedPose.shadow(picker.choice().analysis.field().model()));
            } catch (RuntimeException e) {
                ActionLog.log("Kinetic shadow not started: " + e);
            }
        }
        RobotLog.ii(PinpointInit.TAG, "PLAY route=%s alliance=%s initSec=%.1f odometry=%s gyro=[%s] hubImu=%s refused=%s",
                picker.choice().menuName, picker.alliance(), initSec, odometry == null ? "ok" : odometry,
                pinpointInit != null ? pinpointInit.logLine() : "none", hubImu != null ? hubImu.note() : "none",
                refusedBecause.isEmpty() ? "no" : refusedBecause);
        AutoRunLog.event(refusedBecause.isEmpty() ? "info" : "error", "PLAY " + picker.choice().menuName + " (" + picker.alliance() + ", park "
                + picker.parkSide() + ")" + (refusedBecause.isEmpty() ? "" : ": REFUSED, " + refusedBecause));
        if (!refusedBecause.isEmpty()) {
            running = false;
            ActionLog.log("REFUSED: " + refusedBecause);
            DashboardHooks.routeStep(-1);
            DashboardHooks.status("error", "REFUSED, the robot stays still: see DS");
            return;
        }
        if (pinpointInit != null && !pinpointInit.gyroOk()) {
            gyroWarning = "PLAY before Gyro: OK (" + pinpointInit.logLine() + "): the first drive waits up to "
                    + AutoPlanning.Run.PLAY_GYRO_HOLD_SEC + " s for the zero (longer only while a zero finishes), then goes anyway";
            gyroHolding = AutoPlanning.Run.PLAY_GYRO_HOLD_SEC > 0.0;
            ActionLog.log("WARNING: " + gyroWarning);
            RobotLog.ww(PinpointInit.TAG, "%s", gyroWarning);
            AutoRunLog.event("warn", gyroWarning);
        }
        running = true;
    }

    /**
     * PLAY before "Gyro: OK": true while the first drive still waits for the gyro zero, at most PLAY_GYRO_HOLD_SEC (or until a zero sent
     * by then has settled). The robot stays still meanwhile.
     */
    private boolean holdForGyro() {
        double sincePlay = secondsSince(startNanos);
        boolean hold;
        try {
            odometryProblem();                // pinpoint.update(): the check reads the pods and the heading
            hold = pinpointInit.holdAtPlay(secondsSince(initNanos), sincePlay, AutoPlanning.Run.PLAY_GYRO_HOLD_SEC);
        } catch (RuntimeException e) {
            hold = false;
        }
        if (hold) {
            telemetry.addLine(">>> PLAY before Gyro: OK: waiting");
            for (String line : pinpointInit.screenLines()) {
                telemetry.addLine(line);
            }
            telemetry.update();
            return true;
        }
        gyroHolding = false;
        gyroWarning = String.format(Locale.ROOT, "PLAY before Gyro: OK, went after %.2f s: %s", sincePlay, pinpointInit.logLine());
        ActionLog.log("WARNING: " + gyroWarning);
        RobotLog.ww(PinpointInit.TAG, "%s", gyroWarning);
        return false;
    }

    /** Runs the INIT checks again at PLAY (the laptop can edit settings after INIT): "" if they pass, else why the route is refused. */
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
        DashboardHooks.loopTick();
        if (!running) {
            light.show(LightPattern.auto(picker.alliance(), RouteExecutor.Phase.STOPPED), secondsSince(initNanos));
            telemetry.addLine(">>> REFUSED: robot stays still");
            telemetry.addLine(ScreenText.fit(refusedShort));
            telemetry.update();
            return;
        }
        if (gyroHolding && holdForGyro()) {
            return;
        }
        RouteExecutor.Inputs in;
        RouteExecutor.Outputs out;
        try {
            in = hardware.sense(secondsSince(startNanos), secondsSince(initNanos));
            ActionLog.pose(in.pose);
            out = executor.update(in);
            for (String line : executor.poseCompareLines()) {
                ActionLog.poseCompare(line);
            }
            executor.sendShadow();
            log.actions(executor, out);
            hardware.act(out);
            if (failedLoops > 0) {
                AutoRunLog.event("info", "loop recovered after " + failedLoops + " failed loop(s)");
            }
            failedLoops = 0;
        } catch (RuntimeException e) {
            // Skip this loop and try again. Too many in a row: stop everything and stay still.
            failedLoops++;
            RobotLog.ee("AutoRoutePicker", e, "loop failed (" + failedLoops + " in a row)");
            if (failedLoops == 1) {
                AutoRunLog.event("error", "loop failed: " + e);   // first of a streak only
            }
            if (failedLoops >= MAX_FAILED_LOOPS) {
                running = false;
                refusedBecause = "the route stopped after " + failedLoops + " failed loops in a row";
                refusedShort = "stopped: " + failedLoops + " failed loops";
                try {
                    hardware.stopAll();
                } catch (RuntimeException ignored) {
                    // already stopping
                }
                AutoRunLog.event("error", refusedBecause + ": " + e);
            }
            telemetry.addLine("Loop error (" + failedLoops + " in a row)");
            telemetry.update();
            return;
        }
        log.trace(in, out);
        DashboardHooks.routeProgress(executor);
        log.routeStatus(out.status);
        RobotDrawings.mechanisms(out.gateOpen, out.shovelOut, out.shovelLift);
        light.show(LightPattern.auto(picker.alliance(), out.status.phase), secondsSince(initNanos));

        if (out.finished && !savedAtEnd) {
            executor.saveForTeleOp(System.nanoTime());
            savedAtEnd = true;
        }
        String rangeNote = executor.cameraRangeNote();
        log.rangeNote(rangeNote);
        report(in, out.status, rangeNote);
    }

    /** The Driver Station screen: alerts first, each line at most ScreenText.MAX characters. */
    private void report(RouteExecutor.Inputs in, RouteExecutor.Status s, String rangeNote) {
        if (!s.stoppedBy.isEmpty()) {
            telemetry.addLine(ScreenText.fit("STOPPED: " + s.stoppedBy));
        }
        for (int i = 0; i < s.problems.size() && i < 2; i++) {
            telemetry.addLine(ScreenText.fit("PROBLEM: " + s.problems.get(i)));
        }
        if (s.problems.size() > 2) {
            telemetry.addLine("+" + (s.problems.size() - 2) + " more PROBLEMS (match log)");
        }
        if (!gyroWarning.isEmpty()) {
            telemetry.addLine("WARNING: PLAY before Gyro: OK");
        }
        if (!rangeNote.isEmpty()) {
            telemetry.addLine("CHECK camera mount (match log)");
        }
        if (in.frame.status != VisionFrame.Status.OK) {
            telemetry.addLine("Camera " + in.frame.status);
        }
        telemetry.addLine(ScreenText.fit(String.format(Locale.ROOT, "Step %d/%d: %s", s.stepNumber, s.stepCount, s.stepText)));
        telemetry.addLine(String.format(Locale.ROOT, "%.0f s left   POLLEN %d", s.timeLeftSec, s.pollenHeld));
        telemetry.addLine(ScreenText.fit(s.doing));
        telemetry.addLine("HIVE up: " + executor.tracker().upSide() + (executor.tracker().confirmed() ? " (seen)" : " (not seen)"));
        telemetry.addLine(in.pose == null ? "Pose: none" : String.format(Locale.ROOT, "Pose %.0f, %.0f, %.0f deg",
                in.pose.x, in.pose.y, Math.toDegrees(in.pose.heading)));
        telemetry.update();
    }

    /** STOP: everything off. Saves the last pose from a READY Pinpoint for the TeleOp (none after an odometry fault). */
    @Override
    public void stop() {
        ActionLog.log("STOP");
        DashboardHooks.routeStep(-1);
        if (hardware != null) {
            hardware.stopAll();               // also takes the speed limit off Pedro
        }
        if (vision != null) {
            vision.stop();
        }
        if (running && executor != null) {
            executor.saveForTeleOp(System.nanoTime());
        }
        // Shovel left out in a FLOWER (stopAll keeps it out): the TeleOp must not swing it up at INIT.
        PoseStore.saveShovelOut(hardware != null && hardware.shovelOut(), System.nanoTime());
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

    /** The Limelight's frame right now (a missing camera gives NOT_CONNECTED). */
    private VisionFrame cameraFrame() {
        return hardware != null ? hardware.camera(secondsSince(initNanos))
                : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, secondsSince(initNanos));
    }

    private static double secondsSince(long nanos) {
        return (System.nanoTime() - nanos) / 1.0e9;
    }

    /** Lights the gamepad light bar in the alliance color. */
    private void showAllianceColor() {
        shownAlliance = picker.alliance();
        OpModeSetup.showAlliance(gamepad1, shownAlliance);
    }
}
