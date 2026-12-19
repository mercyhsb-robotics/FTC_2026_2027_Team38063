package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.EventLog;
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
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * Autonomous OpMode. In INIT, gamepad 1 picks the set of routes (LB / RB), the route in it (D-pad up/down), the alliance
 * (left = RED, right = BLUE) and the end of the LOADING ZONE to park at (X: LEFT / RIGHT as the drive team sees it); PLAY runs it.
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
    // The FLOWER shovel: powered and held STOWED from INIT; out only at a FLOWER collect; null until INIT found the hardware.
    private Shovel shovel;

    private RoutePicker picker;
    private RouteMenuSync menuSync;
    /** True once "menu ready" (the other park side checked on its own thread) went to the Act log. */
    private boolean menuReadyLogged;
    /** INIT: the camera's pose against the picked start (the other alliance's start = a warning and an orange light). */
    private StartAllianceCheck startCheck;
    /** PLAY before "Gyro: OK": the first drive still waits for the zero (AutoPlanning.Run.PLAY_GYRO_HOLD_SEC), and the DS line. */
    private boolean gyroHolding;
    private String gyroWarning = "";
    private ConstantsCheck.Report constantsReport;
    private Alliance shownAlliance;
    private RouteExecutor executor;
    private boolean running;
    private boolean savedAtEnd;
    /** Loops in a row that threw (a library glitch is skipped; this many in a row stops the robot). */
    private static final int MAX_FAILED_LOOPS = 5;
    private int failedLoops;
    /** Runner events already written to the match log. */
    private int loggedEvents;
    /** The last exception a loop threw (empty = none); the screen only says a loop failed, the match log has it. */
    private String lastLoopError = "";
    /** True once the camera range note went to the match log and the Kinetic event log (once per run). */
    private boolean rangeNoteLogged;
    /** Runner problems already written to the match log (the screen shows only the first two). */
    private int loggedProblems;
    private String refusedBecause = "";
    /** {@link #refusedBecause} in a few words, for the screen (the full reason is in the match log). */
    private String refusedShort = "";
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
    private ParkSide statusParkSide;
    private VisionFrame.Status statusCamera;
    private boolean statusOdometryOk;
    private int statusStep = -1;
    private int statusProblems;
    private boolean statusStopped;
    private boolean statusFinished;

    /** INIT: checks the settings, finds the hardware and builds the menu. */
    @Override
    public void init() {
        ActionLog.start("Auto Route Picker: INIT");
        DashboardHooks.tab(DashboardHooks.TAB_ROUTE);   // Kinetic laptop: open our "Route" tab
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
        shovel = new Shovel();
        shovel.init(hardwareMap);             // STOWED and held from INIT on (out only at a FLOWER collect after PLAY); missing = INIT warns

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
        // Details the INIT screen leaves out (it shows only what the drive team acts on): in the match log.
        ActionLog.log("drive: " + driveNote + "; camera: " + visionNote + "; hub IMU: " + (hubImu.ok() ? "ok" : hubImu.note()));
        for (String w : constantsReport.warnings) {
            ActionLog.log("settings WARNING: " + w);
        }
        if (drive != null) {
            hardware = new RouteRunnerHardware(drive, launcher, intake, shovel, vision, pinpoint, localizer, hubImu);
        }
        picker = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        // ADD 2026-12-18: the other park side is built on its own thread (12-16 17:22:10: a STOP during that 2.5 s build in init_loop
        // hung stop() and restarted the app). Started first, so the restore below never waits for it either.
        picker.warmUpInBackground();
        // ADD 2026-12-18: open on the last INIT's route, alliance and park side (12-18 12:17:50: back on RED, the robot ran RED on BLUE)
        String kept = MenuMemory.describe();
        ActionLog.log(MenuMemory.restoreInto(picker) ? "menu restored from the last INIT: " + kept : "menu opens fresh (kept: " + kept + ")");
        startCheck = new StartAllianceCheck(new TagPoseSolver(new FieldModel(), TagPoseSolver.Config.fromConstants()));
        menuSync = new RouteMenuSync(RouteCatalog.all());
        // ADD 2026-12-18: a route or alliance picked on the laptop since the last INIT wins over the restored menu (the gamepad still wins later)
        String fromLaptop = menuSync.adoptLaptopPick(picker);
        if (!fromLaptop.isEmpty()) {
            ActionLog.log("menu from the laptop: " + fromLaptop);
        }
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
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_PARK_SIDE_BUTTON));
        // The laptop dashboard can pick the route and alliance too (whichever changed last wins).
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
        // ADD 2026-12-18: 2+ tags put the robot on the other alliance's start: a DS line and an orange light (PLAY is not refused)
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
        light.show(StartAllianceCheck.light(LightPattern.init(picker.alliance(), odometry == null && picker.readiness(camera).canStart()),
                startWarning), secondsSince(initNanos));
        logInitDetails(camera, odometry);
        // Alerts first (each line at most ScreenText.MAX characters), then the verdict and the choice (RoutePicker.screen).
        if (startWarning != null) {
            telemetry.addLine(">>> " + StartAllianceCheck.screenLine(startWarning));
        }
        java.util.List<String> gyroLines = pinpointInit != null ? pinpointInit.screenLines() : java.util.Collections.<String>emptyList();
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
        // the AUTO settings changed on the field: only when not the usual value
        if (org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN <= 0.0) {
            telemetry.addLine("AprilTag odometry reset OFF");
        }
        double trim1 = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN;
        double trim2 = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN;
        if (trim1 != 0.0 || trim2 != 0.0) {
            telemetry.addLine(String.format(java.util.Locale.ROOT, "FLOWER trim (in): 1 %+.2f, 2 %+.2f", trim1, trim2));
        }
        // which shovel the FLOWER collects plan for (Shovel.VERSION); its numbers are in the match log
        telemetry.addLine(org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.screenLine());
        if (kineticLinkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        // READY or REFUSED (no odometry = every route refused), then the choice
        java.util.List<String> screen = picker.screen(camera, odometry);
        for (int i = 0; i < screen.size(); i++) {
            telemetry.addLine(screen.get(i));
            if (i == 0 && gyroOk) {
                telemetry.addLine(gyroLines.get(0));
            }
        }
        telemetry.update();
    }

    /**
     * The match log for what the INIT screen says short: the full refusal, the odometry problem, why the other park side is not
     * offered, the Pinpoint firmware. Only changes are written.
     */
    private void logInitDetails(VisionFrame.Status camera, String odometry) {
        try {
            String refusal = picker.readiness(camera).refusal;
            ActionLog.change("verdict", refusal == null ? "READY" : "REFUSED: " + refusal);
            ActionLog.change("odometry", odometry == null ? "ok" : odometry);
            ActionLog.change("shovel version", org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.describe());
            ParkSide side = picker.parkSide();
            if (side != null && picker.sidesChecked()) {
                String why = picker.parkSideRefusal(side.other());
                ActionLog.change("park " + side.other().label, why == null ? "offered" : "not offered: " + why);
            }
            if (localizer != null) {
                ActionLog.change("Pinpoint firmware", localizer.firmware() + (localizer.firmware() >= 3 ? " (CRC check)" : ""));
            }
        } catch (RuntimeException ignored) {
            // the log is optional
        }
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
            if (picker.routeIndex() == statusRouteIndex && picker.alliance() == statusAlliance && picker.parkSide() == statusParkSide
                    && camera == statusCamera && odometryOk == statusOdometryOk) {
                return;
            }
            statusRouteIndex = picker.routeIndex();
            statusAlliance = picker.alliance();
            statusParkSide = picker.parkSide();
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
        try {
            picker.finishRestore();           // a park side restored from the last INIT and still being checked: put in now
        } catch (RuntimeException e) {
            ActionLog.log("restored park side not put in: " + e);
        }
        MenuMemory.remember(picker);
        DashboardHooks.tab(DashboardHooks.TAB_AUTO);   // Kinetic laptop: open our "Auto" tab
        ActionLog.start("Auto Route Picker: PLAY " + picker.choice().route.id() + ", " + picker.alliance() + ", park " + picker.parkSide());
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
            refusedShort = RoutePicker.odometryLine(odometry);
        } else if (!ready.canStart()) {
            refusedBecause = ready.refusal;
            refusedShort = ready.shortRefusal;
        } else {
            refusedBecause = settingsRefusal();   // the laptop can edit settings after INIT
            refusedShort = "settings invalid (match log)";
        }
        // The plan the robot runs (or refuses), on the dashboard's field once more at PLAY.
        DashboardHooks.plan(picker.choice(), picker.alliance());
        if (refusedBecause.isEmpty()) {
            try {
                picker.choice().analysis.latePlan();     // built now, not in the middle of the route (slow loop)
                picker.choice().analysis.giveUpPlan();   // the same for the no-tip plan
                executor = new RouteExecutor(picker.choice().analysis);
            } catch (IllegalArgumentException e) {
                refusedBecause = "a setting edited after INIT is invalid: " + e.getMessage();
                refusedShort = "settings invalid (match log)";
            }
        }
        if (executor != null && refusedBecause.isEmpty()) {
            try {
                // Kinetic's pose filter next to the odometry, for the hub log (PoseCmp); the route runs without it if it fails
                executor.useShadow(org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose.shadow(picker.choice().analysis.field().model()));
            } catch (RuntimeException e) {
                ActionLog.log("Kinetic shadow not started: " + e);
            }
        }
        // One line in the match log: what was chosen and how the odometry looked at PLAY (to compare with a bad run).
        RobotLog.ii(PinpointInit.TAG, "PLAY route=%s alliance=%s initSec=%.1f odometry=%s gyro=[%s] hubImu=%s refused=%s",
                picker.choice().menuName, picker.alliance(), initSec, odometry == null ? "ok" : odometry,
                pinpointInit != null ? pinpointInit.logLine() : "none", hubImu != null ? hubImu.note() : "none",
                refusedBecause.isEmpty() ? "no" : refusedBecause);
        logEvent(refusedBecause.isEmpty() ? "info" : "error", "PLAY " + picker.choice().menuName + " (" + picker.alliance() + ", park "
                + picker.parkSide() + ")" + (refusedBecause.isEmpty() ? "" : ": REFUSED, " + refusedBecause));
        if (!refusedBecause.isEmpty()) {
            running = false;
            ActionLog.log("REFUSED: " + refusedBecause);
            DashboardHooks.routeStep(-1);
            DashboardHooks.status("error", "REFUSED, the robot stays still: see DS");
            return;
        }
        if (pinpointInit != null && !pinpointInit.gyroOk()) {
            // ADD 2026-12-18 (12-18 12:27:45 and 12:28:10: PLAY 1.1 s and 0.8 s after INIT, gyro not OK): warn, hold the first drive a moment
            gyroWarning = "PLAY before Gyro: OK (" + pinpointInit.logLine() + "): the first drive waits up to "
                    + AutoPlanning.Run.PLAY_GYRO_HOLD_SEC + " s for the zero (longer only while a zero finishes), then goes anyway";
            gyroHolding = AutoPlanning.Run.PLAY_GYRO_HOLD_SEC > 0.0;
            ActionLog.log("WARNING: " + gyroWarning);
            RobotLog.ww(PinpointInit.TAG, "%s", gyroWarning);
            logEvent("warn", gyroWarning);
        }
        running = true;
    }

    /**
     * PLAY before "Gyro: OK": true while the first drive still waits for the gyro zero (a still robot is zeroed at once), at most
     * AutoPlanning.Run.PLAY_GYRO_HOLD_SEC after PLAY, or longer while a zero sent by then still settles (up to 0.4 s); the robot stays still meanwhile. Writes how the wait ended. Never throws.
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
        gyroWarning = String.format(java.util.Locale.ROOT, "PLAY before Gyro: OK, went after %.2f s: %s", sincePlay, pinpointInit.logLine());
        ActionLog.log("WARNING: " + gyroWarning);
        RobotLog.ww(PinpointInit.TAG, "%s", gyroWarning);
        return false;
    }

    /** "shovel OUT (jog)  intake IN  feeder creep  gate closed  flywheel 1125": what the runner asks of the mechanisms now. */
    private static String mechanismsLine(RouteExecutor.Outputs out) {
        return "shovel " + (out.shovelOut ? (out.shovelLift ? "OUT (jog)" : "OUT") : "in")
                + "  intake " + (out.intakeOn ? "IN" : "off")
                + "  feeder " + (out.feederOn ? "FEED" : out.feederCreep ? "creep" : "off")
                + "  gate " + (out.gateOpen ? "OPEN" : "closed")
                + "  flywheel " + (out.flywheelTps > 0.0 ? String.format(java.util.Locale.ROOT, "%.0f", out.flywheelTps) : "off");
    }

    /** The action log: what the runner decided this loop (only changes are written) and every new runner event. */
    private void logActions(RouteExecutor.Outputs out) {
        RouteExecutor.Status s = out.status;
        ActionLog.change("step", s.stepNumber + "/" + s.stepCount + " " + s.stepText);
        ActionLog.change("phase", String.valueOf(s.phase));
        ActionLog.changeWords("doing", s.doing);
        ActionLog.change("POLLEN held", String.valueOf(s.pollenHeld));
        String drive = out.drive == null ? "none (stopped)" : out.drive.kind == org.firstinspires.ftc.teamcode.logic.run.DriveCommand.Kind.ROBOT
                ? "robot power" : String.valueOf(out.drive.kind);
        if (out.drive != null && out.drive.leg != null) {
            drive += String.format(java.util.Locale.ROOT, " to (%.1f, %.1f, %.0f deg) at %.0f%%", out.drive.leg.end().x, out.drive.leg.end().y,
                    Math.toDegrees(out.drive.leg.end().heading), 100.0 * out.drive.speedFraction);
        } else if (out.drive != null && out.drive.kind == org.firstinspires.ftc.teamcode.logic.run.DriveCommand.Kind.HOLD && out.drive.pose != null) {
            // whole inches: small camera trims of the hold must not write a line every frame
            drive += String.format(java.util.Locale.ROOT, " at (%.0f, %.0f, %.0f deg)", out.drive.pose.x, out.drive.pose.y,
                    Math.toDegrees(out.drive.pose.heading));
        }
        ActionLog.change("drive", drive);
        ActionLog.change("feeder asked", out.feederOn ? "feed" : out.feederCreep ? "creep (FLOWER)" : "off");
        if (!s.stoppedBy.isEmpty()) {
            ActionLog.change("stopped by", s.stoppedBy);
        }
        // what the screen no longer shows: the mechanisms and the shooter during a volley
        ActionLog.changeWords("mechanisms", mechanismsLine(out));   // words only: the flywheel target moves with the range
        if (!executor.shooterLine().isEmpty()) {
            ActionLog.changeWords("shooter", executor.shooterLine());
        }
        while (loggedProblems < s.problems.size()) {
            ActionLog.log("PROBLEM: " + s.problems.get(loggedProblems++));
        }
        while (loggedEvents < executor.events().size()) {
            RouteExecutor.Event e = executor.events().get(loggedEvents++);
            ActionLog.log(String.format(java.util.Locale.ROOT, "event (runner %.2f s, step %d)%s: %s", e.timeSec, e.stepNumber,
                    e.failure ? " PROBLEM" : "", e.text));
        }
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
            // the full reason is in the match log ("REFUSED: ..." at PLAY, or the loop errors)
            telemetry.addLine(">>> REFUSED: robot stays still");
            telemetry.addLine(ScreenText.fit(refusedShort));
            telemetry.update();
            return;
        }
        if (gyroHolding && holdForGyro()) {
            return;                           // the gyro zero is still finishing: the route waits (PLAY_GYRO_HOLD_SEC, + a zero settling)
        }
        RouteExecutor.Inputs in;
        RouteExecutor.Outputs out;
        try {
            in = hardware.sense(secondsSince(startNanos), secondsSince(initNanos));
            ActionLog.pose(in.pose);
            out = executor.update(in);
            for (String line : executor.poseCompareLines()) {
                ActionLog.poseCompare(line);        // Kinetic filter vs odometry vs camera
            }
            executor.sendShadow();
            logActions(out);
            hardware.act(out);
            if (failedLoops > 0) {
                logEvent("info", "loop recovered after " + failedLoops + " failed loop(s)");
            }
            failedLoops = 0;
        } catch (RuntimeException e) {
            // Never crash the OpMode: skip this loop and try again. Too many in a row: stop everything and stay still.
            failedLoops++;
            lastLoopError = e.toString();
            RobotLog.ee("AutoRoutePicker", e, "loop failed (" + failedLoops + " in a row)");   // in the match log
            if (failedLoops == 1) {
                logEvent("warn", "loop failed: " + lastLoopError);   // first of a streak only (not at loop rate)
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
                logEvent("error", refusedBecause + ": " + lastLoopError);
            }
            telemetry.addLine("Loop error (" + failedLoops + " in a row)");   // the exception is in the match log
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
        RouteExecutor.Status s = out.status;
        String rangeNote = executor.cameraRangeNote();
        if (!rangeNote.isEmpty() && !rangeNoteLogged) {
            rangeNoteLogged = true;
            ActionLog.log("CHECK: " + rangeNote);   // once, for the review afterwards
            logEvent("warn", rangeNote);
        }
        // Alerts first, each line at most ScreenText.MAX characters; the full texts are in the match log.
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
            telemetry.addLine("CHECK camera mount (match log)");   // the camera's range was more than 3 in from the route's
        }
        if (in.frame.status != VisionFrame.Status.OK) {
            telemetry.addLine("Camera " + in.frame.status);
        }
        telemetry.addLine(ScreenText.fit(String.format(java.util.Locale.ROOT, "Step %d/%d: %s", s.stepNumber, s.stepCount, s.stepText)));
        telemetry.addLine(String.format(java.util.Locale.ROOT, "%.0f s left   POLLEN %d", s.timeLeftSec, s.pollenHeld));
        telemetry.addLine(ScreenText.fit(s.doing));
        telemetry.addLine("HIVE up: " + executor.tracker().upSide() + (executor.tracker().confirmed() ? " (seen)" : " (not seen)"));
        telemetry.addLine(in.pose == null ? "Pose: none" : String.format(java.util.Locale.ROOT, "Pose %.0f, %.0f, %.0f deg",
                in.pose.x, in.pose.y, Math.toDegrees(in.pose.heading)));
        telemetry.update();
    }

    /**
     * STOP: everything off, and the pose saved for the TeleOp: the last pose the route runner took from a READY Pinpoint,
     * not a new read (none after an odometry fault).
     */
    @Override
    public void stop() {
        ActionLog.log("STOP");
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
        // Shovel left out in a FLOWER (stopAll keeps it out): the TeleOp must not swing it up at INIT.
        PoseStore.saveShovelOut(hardware != null && hardware.shovelOut(), System.nanoTime());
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
                logEvent("warn", String.format(java.util.Locale.ROOT, "STOPPED at %.2f s: %s", in.nowSec, out.status.stoppedBy));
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
        EventLog.event(level, "auto", text);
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
        return cameraFrame().status;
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
        double[] c = shownAlliance == Alliance.RED ? Controls.RED_LED : Controls.BLUE_LED;
        try {
            gamepad1.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }
}
