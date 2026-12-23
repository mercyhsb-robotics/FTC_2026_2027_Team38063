package org.firstinspires.ftc.teamcode.opmodes.teleop;

import java.util.Collections;
import java.util.List;
import java.util.Locale;

import com.kinetic.Kinetic;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.EventLog;
import org.firstinspires.ftc.teamcode.dashboard.RobotDrawings;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.HubImu;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.driving.ParkCue;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.position.OdomTargets;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.position.StartChoice;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.Debounce;
import org.firstinspires.ftc.teamcode.logic.shooting.PreSpin;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.opmodes.OpModeSetup;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * The COMPETITION TeleOp: the sticks drive, hold RT to auto-score, hold LT at a FLOWER to collect with the shovel, hold D-pad down to
 * park. All buttons: {@code Controls}. Pre-spin: with RT up, the flywheel already spins while the camera sees the UP cell close enough.
 *
 * <p>Position: {@link TeleOpPosition}. Odometry is set once at PLAY and never written again: field targets are turned into odometry
 * targets ({@link OdomTargets}).
 */
@TeleOp(name = "BioBuzzRobot", group = "0 Competition")
public class BioBuzzRobot extends OpMode {
    /** INIT and PLAY line while the shovel AUTO left in a FLOWER is held out. */
    static final String SHOVEL_FROM_AUTO_LINE = "SHOVEL OUT from AUTO: drive straight back";
    /** Seconds the Pinpoint must be not READY (or READY again) before field-centric switches off (or back on). */
    static final double PINPOINT_LOST_SEC = 0.3;

    // ---- hardware
    private Launcher launcher;
    private Intake intake;
    private Shovel shovel;
    private ManualMechanisms mechanisms;       // the hand buttons (shared with the Manual TeleOp)
    private PedroDrive drive;                  // null if Pedro or the Pinpoint failed: then legacyDrive, and no auto-score
    private GoBildaPinpointDriver pinpoint;    // the one Pedro reads; only its status is read here
    private MecanumDrive legacyDrive;
    private HubImu imu;                        // second gyro (NaN if missing)
    private LimelightVision vision;            // null if not found
    private IndicatorLight light;

    // ---- logic
    private final FieldModel field = new FieldModel();
    private ShotTable table;
    private ConstantsCheck.Report constantsReport;
    private ClusterAnalyzer analyzer;
    private ScoringPlanner arcPlanner;         // auto-score: the closest safe point on the scoring arc
    private ScoringPlanner parkPlanner;
    private TeleOpPosition position;
    private FieldPoseEstimator estimator;      // position.estimator
    private HiveTracker tracker;               // which cell of our HIVE is UP
    private HiveFillTracker hiveFill;
    private AutoShootController controller;
    private PreSpin preSpin;
    private ParkAssist parkAssist;
    private FlowerAssist flowerAssist;
    private ParkCue parkCue;                   // end game: "PARK: leave in X s" and one rumble (no takeover)
    private ParkAssist cueAssist;              // its own smaller road search, so it never holds up a loop for long
    private String parkCueLine = "";
    private AutoShovelHold autoShovel;
    // Field targets turned into the odometry frame for the drive.
    private final OdomTargets shootTargets = OdomTargets.fromConstants();
    private final OdomTargets parkTargets = OdomTargets.fromConstants();
    private final OdomTargets flowerTargets = OdomTargets.fromConstants();
    // The camera correction frozen while the park / FLOWER assist works (null = not frozen): camera jumps made the robot rock.
    private double[] parkT;
    private double[] flowerT;

    // ---- driver
    private Alliance alliance = Alliance.RED;
    private final StartChoice startChoice = new StartChoice();
    private final ButtonPress startPress = new ButtonPress(true);   // held when INIT begins = needs a release first
    private boolean fieldCentric = BioBuzzConstants.Driving.FIELD_CENTRIC_START;
    private final ButtonPress fieldPress = new ButtonPress();
    private final ButtonPress hivePress = new ButtonPress();
    // When the heading button was first held (s, NaN = not held), and whether it already fired for this hold.
    private double zeroHeldSinceSec = Double.NaN;
    private boolean zeroLatched;
    // Pinpoint not READY: field-centric falls back to robot-centric.
    private final Debounce pinpointLost = new Debounce(PINPOINT_LOST_SEC, PINPOINT_LOST_SEC);
    private boolean pinpointLostNow;
    // RT / D-pad down was held while the shovel was out: it needs a new press.
    private boolean shootBlocked;
    private boolean parkBlocked;

    // ---- this loop (set by sense())
    private double now;                        // s since PLAY
    private Pose2 odom;                        // odometry frame; null without Pedro
    private boolean fieldKnown;
    private Pose2 fieldPose;                   // null while unknown
    private Pose2 pose;                        // field pose when known, else odometry
    private boolean motionKnown;               // the measured speeds count: a Pinpoint that is not READY can report 0 while moving
    private VisionFrame frame;
    private List<ClusterView> views = Collections.emptyList();
    private double[] sticks;                   // {forward, strafe, turn, push}
    private boolean unjamRequested;
    private double flywheelTpsNow;             // read once for auto-score; the log reuses it
    private ParkAssist.Outputs park;
    private FlowerAssist.Outputs flower;

    // ---- between loops
    private long startNanos;
    private int failedLoops;                   // in a row
    private AutoShootController.State prevState = AutoShootController.State.IDLE;
    private boolean holdSpotMovable;           // auto-score held a planned field spot last loop: no AprilTag reset then
    private AutoShootController.State shownState = AutoShootController.State.IDLE;
    private AutoShootController.Fault shownFault = AutoShootController.Fault.NONE;

    /** INIT: checks the constants, finds the hardware and builds the logic. */
    @Override
    public void init() {
        ActionLog.start("BioBuzzRobot: INIT");
        // Every run starts in FIELD_CENTRIC_START's mode. driveMode() first drops a card click left over from before this run.
        Kinetic.driveMode(kineticMode());
        Kinetic.setDriveMode(kineticMode());
        DashboardHooks.offerHeadingReset();
        constantsReport = ConstantsCheck.runBioBuzz();
        if (!constantsReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors);
        }
        table = ShotTable.fromConstants();
        OpModeSetup.bulkCaching(hardwareMap);

        launcher = new Launcher();
        launcher.init(hardwareMap);
        intake = new Intake();
        intake.init(hardwareMap);
        autoShovel = new AutoShovelHold();
        shovel = new Shovel();
        shovel.init(hardwareMap, autoShovel.active());   // STOWED and held from INIT on, or OUT if AUTO left it in a FLOWER
        mechanisms = new ManualMechanisms(launcher, intake);

        String driveNote;
        // Pedro builds the Pinpoint localizer first, so a failure leaves the drive motors untouched.
        try {
            drive = new PedroDrive(Constants.create(hardwareMap)).withoutDashboard();   // this OpMode sends the FIELD pose itself
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            driveNote = "LEGACY drive (Pedro/Pinpoint failed: " + e.getMessage() + ")";
            legacyDrive = new MecanumDrive();
            legacyDrive.init(hardwareMap);
        }
        imu = new HubImu(hardwareMap);
        light = new IndicatorLight(hardwareMap);

        String visionNote;
        try {
            vision = new LimelightVision(hardwareMap, CameraModel.fromConstants());
            vision.start();
            visionNote = "Limelight started";
        } catch (RuntimeException e) {
            vision = null;
            visionNote = "NO Limelight (" + e.getMessage() + ")";
        }

        analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        arcPlanner = new ScoringPlanner(field, ScoringPlanner.Config.scoringArc(table));
        parkPlanner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(table));
        position = new TeleOpPosition(field);
        estimator = position.estimator;

        // If a recent OpMode saved its pose, start with the same alliance.
        PoseStore.Snapshot snap = PoseStore.load(System.nanoTime(), AutoAimSettings.Positioning.POSE_CARRYOVER_MAX_AGE_SEC);
        if (snap != null) {
            alliance = snap.alliance;
        }
        updateStartChoice();
        OpModeSetup.showAlliance(gamepad1, alliance);
        // The INIT screen shows only what the drive team acts on; the rest is in the match log.
        ActionLog.log("drive: " + driveNote + "; camera: " + visionNote);
        for (String w : constantsReport.warnings) {
            ActionLog.log("settings WARNING: " + w);
        }
        if (drive == null) {
            DashboardHooks.status("warn", "No Pedro/Pinpoint: legacy drive, no auto-shoot");
        } else if (vision == null) {
            DashboardHooks.status("warn", "No Limelight: no field position");
        } else if (!constantsReport.warnings.isEmpty()) {
            DashboardHooks.status("warn", constantsReport.warnings.size() + " constant warnings: see DS");
        } else {
            DashboardHooks.status("ok", "Ready");
        }
    }

    /** INIT loop: the driver picks the alliance and the start pose. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();
        readDriveMode();                      // a Drive mode card click counts
        if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON) && alliance != Alliance.RED) {
            alliance = Alliance.RED;
            OpModeSetup.showAlliance(gamepad1, alliance);
        } else if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON) && alliance != Alliance.BLUE) {
            alliance = Alliance.BLUE;
            OpModeSetup.showAlliance(gamepad1, alliance);
        }
        updateStartChoice();
        light.show(LightPattern.init(alliance, true), System.nanoTime() / 1.0e9);
        // Before PLAY the shoot button steps through the start choices.
        if (startPress.pressed(GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON))) {
            startChoice.next();
        }
        ActionLog.change("start choice", startChoice.describe());
        ActionLog.change("shovel version", BioBuzzConstants.Shovel.describe());
        if (vision != null) {
            vision.maintainPipeline();        // the camera may still be booting: ask again for pipeline 0
        }
        initScreen();
    }

    /** The INIT screen: alerts first, then the alliance and the start choice. */
    private void initScreen() {
        if (!launcher.hasGate()) {
            telemetry.addLine("NO GATE SERVO (port 4)");
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO (port 3)");
        }
        if (drive == null) {
            telemetry.addLine("NO ODOMETRY: legacy drive, no auto-shoot");
        }
        if (vision == null) {
            telemetry.addLine("NO CAMERA: no field position");
        } else if (!vision.connected()) {
            telemetry.addLine("Camera: no link");
        } else if (!vision.pipelineSelected()) {
            telemetry.addLine("Camera: starting");
        }
        if (autoShovel.active()) {
            telemetry.addLine(SHOVEL_FROM_AUTO_LINE);
        }
        String settings = ScreenText.settingsLine(constantsReport.warnings.size());
        if (settings != null) {
            telemetry.addLine(settings);
        }
        if (DashboardHooks.linkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        telemetry.addLine(BioBuzzConstants.Shovel.screenLine());
        Alliance other = alliance.opposite();
        telemetry.addLine(alliance + " alliance; "
                + (other == Alliance.RED ? Controls.ALLIANCE_RED_BUTTON : Controls.ALLIANCE_BLUE_BUTTON).label() + ": " + other);
        telemetry.addLine("Start: " + startChoice.screenText() + "; " + Controls.SHOOT_BUTTON.shortLabel() + ": next");
    }

    /** Offers this alliance's start poses. AUTO's pose is read again each time: one older than START_CARRYOVER_MAX_AGE_SEC is dropped. */
    private void updateStartChoice() {
        startChoice.refresh(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC, alliance, startPlace());
    }

    /** The start place for the chosen alliance (Positioning.DEFAULT_START_* is the RED one). */
    private Pose2 startPlace() {
        Pose2 red = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        return alliance.fromRed(red, field.size());
    }

    /** PLAY: starts the clock, builds the logic that needs the alliance, and sets odometry once. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        DashboardHooks.headingResetClicked();   // a click during INIT does nothing, like the button
        ActionLog.start("BioBuzzRobot: PLAY, " + alliance);
        tracker = new HiveTracker(field, alliance, HiveTracker.Config.fromConstants());
        AutoShootController.Config cc = AutoShootController.Config.fromConstants();
        // Fused: the camera steers whenever it sees the UP cell; with a known field pose the planner drives to the arc first.
        cc.fused = true;
        cc.cameraOnly = false;
        cc.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
        cc.servoLeashMoveIn = Double.POSITIVE_INFINITY;
        cc.visionTrim = false;                // the camera steers already; a trim on top fought it
        cc.feedUntilRelease = true;           // no shot or time limit: it feeds until RT is let go
        controller = new AutoShootController(alliance, field, arcPlanner, table, tracker, cc);
        preSpin = new PreSpin(PreSpin.Config.fromConstants(), table);
        parkAssist = new ParkAssist(alliance, field, parkPlanner, ParkAssist.Config.fromConstants());
        flowerAssist = new FlowerAssist(new AllianceField(field, alliance), FlowerAssist.Config.fromConstants());

        // Uses AUTO's pose up, so a restarted TeleOp is never offered it again. Dropped if it got too old during INIT.
        Pose2 start = startChoice.atPlay(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC, alliance,
                startPlace());
        // AUTO's HIVE belief and fill count whatever start pose was chosen.
        PoseStore.Snapshot auto = startChoice.autoSnapshotAnyOption();
        if (auto != null) {
            tracker.reset(auto.hiveUpSide, auto.hiveConfirmed);
        }
        hiveFill = new HiveFillTracker(tracker, auto);
        parkCue = new ParkCue(ParkCue.Config.fromConstants(), new TimingModel());
        cueAssist = new ParkAssist(alliance, field, parkPlanner, ParkCue.assistConfig());
        autoShovel.startWaiting(flowerAssist, auto);
        if (drive != null) {
            // Without a start pose odometry starts at its own origin, facing away from the driver; the field pose stays unknown
            // until the camera sees HIVE tags.
            Pose2 odomStart = start != null ? start : new Pose2(0.0, 0.0, awayFromDriverRad());
            drive.setPose(odomStart);
            if (start != null) {
                position.start(start, odomStart);
            }
        }
    }

    /** Seconds since PLAY. */
    private double nowSec() {
        return (System.nanoTime() - startNanos) / 1.0e9;
    }

    /** After PLAY. A loop that throws never ends the TeleOp: assists and mechanisms stop, the driver keeps robot-centric sticks. */
    @Override
    public void loop() {
        try {
            runLoop();
            if (failedLoops > 0) {
                EventLog.event("info", "teleop", "loop recovered after " + failedLoops + " failed loop(s)");
            }
            failedLoops = 0;
        } catch (RuntimeException e) {
            failedLoops++;
            RobotLog.ee("BioBuzzRobot", e, "loop failed (" + failedLoops + " in a row)");
            if (failedLoops == 1) {
                EventLog.event("error", "teleop", "loop failed, sticks only: " + e);   // first of a streak only
            }
            ActionLog.log("LOOP FAILED (" + failedLoops + " in a row): " + e);
            driveWithSticksOnly();
            telemetry.addLine("Loop error (" + failedLoops + " in a row): sticks only");
            telemetry.update();
        }
    }

    /** After a failed loop. Each part runs even if the one before it throws. */
    private void driveWithSticksOnly() {
        attempt(() -> shovel.stow());
        attempt(() -> {
            launcher.stop();                  // feeder off, gate closed, flywheel brakes
            intake.stopIntake();              // never left pulling POLLEN in (max 4 held)
            if (preSpin != null) {
                preSpin.reset();
            }
        });
        attempt(() -> {
            if (drive != null) {
                double[] s = readSticks();
                TeleOpRules.mixTurn(s, BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING);
                drive.manualPower(s[0], s[1], s[2]);   // first: a broken update() must not keep the last power
                drive.update();
            }
        });
        attempt(() -> light.show(LightPattern.loopError(), nowSec()));
    }

    private static void attempt(Runnable part) {
        try {
            part.run();
        } catch (RuntimeException ignored) {
            // the next part still runs
        }
    }

    /** One loop: sense, read the driver, decide, act, report. */
    private void runLoop() {
        DashboardHooks.loopTick();
        now = nowSec();
        sense();

        sticks = readSticks();
        double driveHeading = TeleOpRules.driveHeadingRad(odom, estimator);   // a reset counts from the next loop
        updateDriveMode();
        updateHeadingReset();
        updateHiveSide();
        applyFieldCentric(driveHeading);
        TeleOpRules.mixTurn(sticks, BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING);
        // A jam button cancels auto-score, as if RT was let go.
        unjamRequested = ManualMechanisms.jamButtonHeld(gamepad1, gamepad2);

        AutoShootController.Outputs out = drive != null ? decideShoot() : null;
        // Any state except IDLE (FEED and FAULT last until RT is released).
        boolean automatic = out != null && out.state != AutoShootController.State.IDLE;
        park = drive != null ? decidePark(automatic) : null;
        boolean parkDriving = park != null && (park.state == ParkAssist.State.PLAN || park.state == ParkAssist.State.DRIVING
                || park.state == ParkAssist.State.PARKED);
        boolean flowerHeld = GamepadButtons.pressed(gamepad1, Controls.FLOWER_BUTTON);
        flower = drive != null ? decideFlower(flowerHeld, automatic, parkDriving) : null;
        boolean flowerDriving = flower != null && flowerAssist.driving();

        // The shovel is out only for a FLOWER collect, by hand without Pedro, or left out by AUTO. Auto-score and park force it in.
        autoShovel.update(flowerAssist, drive != null, odom, flowerHeld);
        boolean shovelOut = (flower != null ? flower.shovelOut : flowerHeld) || autoShovel.active();
        boolean shovelIntake = flower != null ? flower.intakeOn : flowerHeld;
        if (automatic || parkDriving) {
            shovelOut = false;
            shovelIntake = false;
            if (flower != null) {
                flowerAssist.forceStowed();       // so it does not swing back out by itself when they end
            }
        }
        shovel.setExtended(shovelOut, shovelOut && flower != null && flower.shovelLift);

        boolean preSpinBusy = PreSpin.flywheelInUse(GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON),
                ManualMechanisms.held(gamepad1, gamepad2, Controls.HAND_SHOOT_BUTTON), unjamRequested,
                parkAssist.state() != ParkAssist.State.IDLE, flowerAssist.driving(), automatic);
        double preSpinTps = preSpin.update(now, preSpinBusy || out == null, out == null ? Double.NaN : controller.upCellRangeSeenLately(now));
        mechanisms.setIdleSpeed(preSpinTps);

        if (automatic) {
            actAutoScore(out);
        } else {
            if (prevState != AutoShootController.State.IDLE && preSpinTps <= 0.0) {
                launcher.stop();                  // RT just let go (a pre-spin keeps the wheel; the gate and feeder stop below)
            }
            driveByHandOrAssist(out, parkDriving, flowerDriving);
            // The hand shoot gate needs the robot's motion (NaN = unknown) and whether anything drives it.
            boolean driveCommanded = parkDriving || flowerDriving || sticks[0] != 0.0 || sticks[1] != 0.0 || sticks[2] != 0.0;
            mechanisms.update(gamepad1, gamepad2, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS,
                    motionKnown ? drive.speedInPerSec() : Double.NaN,
                    motionKnown ? Math.toDegrees(Math.abs(drive.omegaRadPerSec())) : Double.NaN,
                    driveCommanded, shovelIntake, Controls.HAND_SHOOT_BUTTON);
        }
        if (out != null) {
            hiveFill.update(out, prevState);
            prevState = out.state;
            holdSpotMovable = !TeleOpRules.tagResetKeepsHold(out);
            giveFeedback(out.cue);
            autoShootStatus(out);
        }
        if (park != null) {
            giveFeedback(park.cue);
        }
        if (flower != null) {
            giveFeedback(flower.cue);
        }
        // No new road while an assist drives (the search is slow); the last road is still timed from here.
        parkCueLine = parkCue.update(now, fieldPose, cueAssist, automatic || parkDriving || flowerDriving);
        if (parkCue.rumbleNow() && !parkDriving) {
            gamepad1.rumble(Controls.RUMBLE_ARRIVED_MS);
        }

        logActions(out, flowerHeld, automatic ? "auto-score" : parkDriving ? "park assist" : flowerDriving ? "FLOWER assist" : "sticks");
        showLight(out);
        RobotDrawings.mechanisms(launcher.gateOpen(), shovelOut, shovelOut && flower != null && flower.shovelLift);
        drawShot(out);
        report(out);
    }

    // ---- sense

    /** Drive update (reads odometry, powers the motors), camera, field position and what the camera says about our HIVE. */
    private void sense() {
        if (drive != null) {
            drive.update();
        }
        odom = drive != null ? drive.pose() : null;
        motionKnown = drive != null && pinpointReady();
        frame = vision != null ? vision.read(now) : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, now);
        if (odom != null) {
            // The hub IMU is a slow I2C read, so it is skipped while auto-aim aims (NaN: the heading follows the Pinpoint alone).
            double imuYaw = TeleOpRules.skipImuRead(prevState, estimator.needsImuEveryLoop()) ? Double.NaN : imu.yawRad();
            position.update(now, odom, drive, imuYaw, frame);
        }
        position.resetWhileShooting(now, prevState, motionKnown && flowerT == null && parkT == null && !holdSpotMovable, odom, drive, frame);
        fieldKnown = odom != null && estimator.poseKnown();
        fieldPose = fieldKnown ? estimator.fieldPose() : null;
        pose = fieldKnown ? fieldPose : odom;
        ActionLog.pose(fieldPose);
        ActionLog.gamepad("gamepad1", gamepad1);
        ActionLog.gamepad("gamepad2", gamepad2);
        ActionLog.change("field pose", fieldKnown ? "known" : odom != null ? "odometry only" : "none");
        if (fieldKnown) {
            position.sendToDashboard(fieldPose, odom, drive, now);
        } else {
            shootTargets.reset();             // targets are already in the odometry frame
            parkTargets.reset();
            flowerTargets.reset();
        }
        if (odom != null) {
            double heading = estimator.headingKnown() ? estimator.fieldHeading() : odom.heading;
            views = analyzer.analyze(alliance, heading, frame.tags);
            tracker.updateNoTipGuess(now, frame, views);   // tags out of view are no tip: the camera may be blocked or turned away
        }
    }

    /** True if the Pinpoint reports READY (status from Pedro's read this loop, no extra I2C read). */
    private boolean pinpointReady() {
        try {
            return pinpoint != null && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        } catch (RuntimeException e) {
            return false;
        }
    }

    // ---- driver

    /** The sticks as {forward, strafe (+ = left), turn (+ = counter-clockwise), push 0..1}, with dead zone, scale and slow mode. */
    private double[] readSticks() {
        double lx = -gamepad1.left_stick_x;       // strafe + is LEFT
        double ly = -gamepad1.left_stick_y;       // SDK stick up is negative
        double rx = -gamepad1.right_stick_x;      // turn + is counter-clockwise
        double mag = Math.hypot(lx, ly);
        double db = BioBuzzConstants.Driving.BIOBUZZROBOT_STICK_DEADBAND;
        double scale = TeleOpRules.deadbandScale(mag, db);
        double slow = slowScale();
        double fwd = ly * scale * sign(BioBuzzConstants.Driving.BIOBUZZROBOT_FORWARD_REVERSED)
                * BioBuzzConstants.Driving.BIOBUZZROBOT_DRIVE_SCALE * slow;
        double str = lx * scale * sign(BioBuzzConstants.Driving.BIOBUZZROBOT_STRAFE_REVERSED)
                * BioBuzzConstants.Driving.BIOBUZZROBOT_DRIVE_SCALE * slow;
        double turn = Math.abs(rx) < db ? 0.0
                : rx * sign(BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_REVERSED) * BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_SCALE * slow;
        return new double[]{fwd, str, turn, Math.min(1.0, mag)};
    }

    private double slowScale() {
        return GamepadButtons.pressed(gamepad1, Controls.SLOW_MODE_BUTTON) ? BioBuzzConstants.Driving.SLOW_MODE_SCALE : 1.0;
    }

    /** -1 for a reversed stick, else +1. */
    private static double sign(boolean reversed) {
        return reversed ? -1.0 : 1.0;
    }

    private Kinetic.DriveMode kineticMode() {
        return fieldCentric ? Kinetic.DriveMode.FIELD : Kinetic.DriveMode.ROBOT;
    }

    /** Shows our drive mode on Kinetic's Drive mode card and takes a click on it (never in competition mode). */
    private void readDriveMode() {
        fieldCentric = Kinetic.driveMode(kineticMode()) == Kinetic.DriveMode.FIELD;
    }

    /** The mode button or the Kinetic card switches field-centric (one buzz) and robot-centric (two blips). */
    private void updateDriveMode() {
        boolean wasField = fieldCentric;
        if (fieldPress.pressed(GamepadButtons.pressed(gamepad1, Controls.DRIVE_MODE_BUTTON))) {
            Kinetic.toggleDriveMode();
        }
        readDriveMode();
        if (fieldCentric && !wasField) {
            gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
        } else if (!fieldCentric && wasField) {
            gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
        }
    }

    /**
     * Hold the heading button, or click Reset heading on Kinetic's Drive mode card, with the robot facing away from the drive team: that
     * sets its field heading. Not while an assist is active.
     */
    private void updateHeadingReset() {
        if (DashboardHooks.headingResetClicked()) {
            boolean allowed = odom != null && !assistActive();
            if (allowed) {
                resetHeading();
            }
            ActionLog.log("Kinetic Reset heading: " + (allowed ? "done" : "refused (an assist is active, or no odometry)"));
        }
        if (odom != null && !assistActive() && GamepadButtons.pressed(gamepad1, Controls.HEADING_RESET_BUTTON)) {
            if (Double.isNaN(zeroHeldSinceSec)) {
                zeroHeldSinceSec = now;
            }
            if (!zeroLatched && now - zeroHeldSinceSec >= BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) {
                resetHeading();
                zeroLatched = true;
            }
        } else {
            zeroHeldSinceSec = Double.NaN;
            zeroLatched = false;
        }
    }

    /** The flip button: the driver saw the HIVE tip and the robot did not, so the other cell is UP. One buzz. */
    private void updateHiveSide() {
        if (hivePress.pressed(ManualMechanisms.held(gamepad1, gamepad2, Controls.HIVE_FLIP_BUTTON))) {
            tracker.flipByDriver();
            gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
            ActionLog.log("driver: the " + tracker.upSide() + " cell is UP");
        }
    }

    private void resetHeading() {
        position.setHeading(awayFromDriverRad(), odom);
        gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
    }

    /**
     * Field-centric: turns the stick push so "up" always means away from the driver. Robot-centric while an assist drives (a take-over
     * then never skews the aim), and while the Pinpoint is not READY (a frozen heading would push the wrong way; one long rumble).
     */
    private void applyFieldCentric(double heading) {
        boolean lost = pinpointLost.update(odom != null && !pinpointReady(), now);
        if (lost && !pinpointLostNow && fieldCentric) {
            gamepad1.rumble(Controls.RUMBLE_FAULT_MS);
        }
        if (lost != pinpointLostNow) {
            String text = lost ? "Pinpoint NOT READY: sticks robot-centric" : "Pinpoint READY again";
            ActionLog.log(text);
            EventLog.event(lost ? "error" : "info", "pinpoint", text);
        }
        pinpointLostNow = lost;
        if (fieldCentric && odom != null && !assistDriving() && !pinpointLostNow) {
            TeleOpRules.rotateToField(sticks, heading - awayFromDriverRad());
        }
    }

    /** "Away from the driver" on the field (rad): away from our alliance wall. */
    private double awayFromDriverRad() {
        return Angles.normalize(Math.toRadians(BioBuzzConstants.Driving.FIELD_CENTRIC_FORWARD_DEG)
                + (alliance == Alliance.BLUE ? Math.PI : 0.0));
    }

    /** True while an assist drives the robot. After a refusal or a take-over (FAULT, DONE, HAND) the driver has the sticks. */
    private boolean assistDriving() {
        AutoShootController.State s = controller.state();
        ParkAssist.State p = parkAssist.state();
        return s == AutoShootController.State.PLAN || s == AutoShootController.State.APPROACH || s == AutoShootController.State.ALIGN
                || s == AutoShootController.State.FEED
                || p == ParkAssist.State.PLAN || p == ParkAssist.State.DRIVING || p == ParkAssist.State.PARKED
                || flowerAssist.driving();
    }

    /** True while any assist is doing something (state not IDLE). */
    private boolean assistActive() {
        return controller.state() != AutoShootController.State.IDLE || parkAssist.state() != ParkAssist.State.IDLE
                || flowerAssist.state() != FlowerAssist.State.IDLE;
    }

    // ---- decide (only with Pedro)

    /** Auto-score (RT). Blocked while the shovel may be in a FLOWER: pulling it in there would hit the plate. */
    private AutoShootController.Outputs decideShoot() {
        boolean shootButton = GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON);
        shootBlocked = TeleOpRules.blockedUntilRelease(shootButton, shootBlocked, TeleOpRules.flowerBusy(flowerAssist));
        // The camera moved the field pose under a route being driven: plan the route again.
        if (fieldKnown && shootTargets.routeShifted(estimator.correction())) {
            controller.replan();
        }
        AutoShootController.Inputs in = new AutoShootController.Inputs();
        in.nowSec = now;
        in.shootHeld = shootButton && !unjamRequested && !shootBlocked;
        in.pose = pose;
        in.speedInS = drive.speedInPerSec();
        in.omegaRadS = drive.omegaRadPerSec();
        in.poseTrusted = fieldKnown;
        in.flywheelTps = launcher.velocity();
        flywheelTpsNow = in.flywheelTps;
        in.frame = frame;
        in.views = views;
        in.stickMagnitude = sticks[3];               // the driver taking over
        in.odomHeadingRad = odom.heading;            // plain odometry for the camera delay fix: the field heading can jump
        in.motionKnown = motionKnown;
        return controller.update(in);
    }

    /** Park assist (hold the park button). Auto-score, jam buttons and the FLOWER assist win over it. */
    private ParkAssist.Outputs decidePark(boolean automatic) {
        boolean parkButton = GamepadButtons.pressed(gamepad1, Controls.PARK_BUTTON);
        parkBlocked = TeleOpRules.blockedUntilRelease(parkButton, parkBlocked, TeleOpRules.flowerBusy(flowerAssist));
        boolean parkHeld = parkButton && !parkBlocked;
        if (!fieldKnown || !parkHeld) {
            parkT = null;
        } else if (parkT == null) {
            parkT = estimator.correction();
        }
        ParkAssist.Inputs in = new ParkAssist.Inputs();
        in.nowSec = now;
        in.parkHeld = parkHeld;
        in.otherFeatureActive = ParkAssist.otherFeatureActive(
                GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON), unjamRequested, automatic || flowerAssist.driving());
        in.pose = parkT != null ? OdomTargets.toField(odom, parkT) : pose;
        in.speedInS = drive.speedInPerSec();
        in.poseTrusted = fieldKnown;
        in.stickMagnitude = sticks[3];
        return parkAssist.update(in);
    }

    /** FLOWER assist (hold the FLOWER button next to a FLOWER): the shovel collect. Everything else wins over it. */
    private FlowerAssist.Outputs decideFlower(boolean flowerHeld, boolean automatic, boolean parkDriving) {
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.nowSec = now;
        in.held = flowerHeld;
        in.otherFeatureActive = FlowerAssist.otherFeatureActive(
                GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON), unjamRequested, automatic, parkDriving);
        // Also frozen while the shovel waits to stow, so the "clear of the FLOWER" check does not jump.
        if (!fieldKnown || !(flowerHeld || flowerAssist.waitingToStow())) {
            flowerT = null;
        } else if (flowerT == null) {
            flowerT = estimator.correction();
            RobotLog.ii("FlowerAssist", String.format(Locale.US,
                    "press: T=(%.2f in, %.2f in, %.2f deg) camera %.1f s ago, %d tags, pose %s",
                    flowerT[0], flowerT[1], Math.toDegrees(flowerT[2]), estimator.secondsSinceCamera(now),
                    estimator.lastTagCount(), pose));
        }
        in.pose = flowerT != null ? OdomTargets.toField(odom, flowerT) : pose;
        in.speedInS = drive.speedInPerSec();
        in.poseTrusted = fieldKnown;
        in.stickMagnitude = sticks[3];
        FlowerAssist.Outputs out = flowerAssist.update(in);
        if (!out.guardNote.isEmpty()) {
            ActionLog.log(out.guardNote);      // the wall guard stowed the shovel early
        }
        return out;
    }

    // ---- act

    /** Auto-score has the mechanisms and the drive; the hand buttons are off. */
    private void actAutoScore(AutoShootController.Outputs out) {
        if (TeleOpRules.autoScoreIntakeOn(out)) {
            intake.startIntake();
        } else {
            intake.stopIntake();
        }
        launcher.reverseFlywheel(false);        // a backward unjam may have just been let go
        launcher.setTargetVelocity(out.flywheelTargetTps);
        launcher.setGateOpen(out.gateOpen);
        launcher.setFeederOn(out.feederOn);
        drive.apply(toOdometry(out, shootTargets, null), sticks[0], sticks[1], sticks[2]);
        mechanisms.clearStatus();
    }

    /** Park and FLOWER assist drive while they work; else the sticks. */
    private void driveByHandOrAssist(AutoShootController.Outputs out, boolean parkDriving, boolean flowerDriving) {
        if (drive == null) {
            legacyDrive.driveRobotCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, slowScale());
            return;
        }
        AutoShootController.Outputs cmd = parkDriving ? toOdometry(park.toDriveCommand(), parkTargets, parkT)
                : flowerDriving ? toOdometry(flower.toDriveCommand(), flowerTargets, flowerT) : out;
        drive.apply(cmd, sticks[0], sticks[1], sticks[2]);
    }

    /**
     * A drive command made from the FIELD pose, turned into the odometry frame with {@code frozenT} (null = the correction now). One
     * made from odometry (field pose unknown) is used as it is. New targets are drawn on the dashboard.
     */
    private AutoShootController.Outputs toOdometry(AutoShootController.Outputs cmd, OdomTargets targets, double[] frozenT) {
        if (!fieldKnown) {
            return cmd;
        }
        AutoShootController.Outputs odomCmd = targets.convert(cmd, frozenT != null ? frozenT : estimator.correction());
        if (targets.changed() && cmd.holdPose != null) {
            if (cmd.driveMode == AutoShootController.DriveMode.FOLLOW) {
                DashboardHooks.route(fieldPose, cmd.waypoints);
            }
            DashboardHooks.target(cmd.holdPose);
        }
        return odomCmd;
    }

    /** Turns an assist's cue into gamepad rumble. */
    private void giveFeedback(AutoShootController.Cue cue) {
        switch (cue) {
            case STARTED:
                gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
                break;
            case ARRIVED:
                gamepad1.rumble(Controls.RUMBLE_ARRIVED_MS);
                break;
            case DONE:
                gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
                break;
            case FAULT:
                gamepad1.rumble(1.0, 1.0, Controls.RUMBLE_FAULT_MS);   // full strength: hard to miss
                break;
            default:
                break;
        }
    }

    // ---- report

    /** The match log: every state change of the assists and the drive. */
    private void logActions(AutoShootController.Outputs out, boolean flowerHeld, String driveBy) {
        ActionLog.change("auto-score", out == null ? "off" : String.valueOf(out.state));
        if (out != null) {
            ActionLog.changeWords("auto-score says", out.message);
            ActionLog.change("auto-score code",
                    out.fault != AutoShootController.Fault.NONE ? controller.faultText() : String.valueOf(out.refusal));
        }
        ActionLog.change("park assist", park == null ? "off" : String.valueOf(park.state));
        ActionLog.change("FLOWER assist", flower == null ? (flowerHeld ? "LT by hand (no pose)" : "off") : String.valueOf(flowerAssist.state()),
                flower != null && !Double.isNaN(flower.gapIn) ? String.format(Locale.ROOT, " (gap %.1f in)", flower.gapIn) : "");
        ActionLog.change("drive by", driveBy);
        ActionLog.change("drive mode", fieldCentric ? "field-centric" : "robot-centric");
        ActionLog.change("pre-spin", preSpin.active() ? "on" : "off");
        ActionLog.change("HIVE fill", hiveFill.fill().toString());
    }

    private void showLight(AutoShootController.Outputs out) {
        LightPattern.TeleOpState ls = new LightPattern.TeleOpState();
        ls.nowSec = now;
        ls.fieldKnown = fieldKnown;
        ls.shoot = out != null ? out.state : null;
        ls.flower = flower != null ? flowerAssist.state() : null;
        ls.park = park != null ? park.state : null;
        light.show(LightPattern.teleOp(ls), now);
        if (!light.present()) {
            ActionLog.change("light missing", light.status());
        }
    }

    /** The planned shot on the dashboard's field while auto-score works from a field pose. */
    private void drawShot(AutoShootController.Outputs out) {
        if (out == null || !fieldKnown || out.state == AutoShootController.State.IDLE) {
            RobotDrawings.clearShot();
        } else if (out.targetSide != null) {
            RobotDrawings.shot(out.holdPose, field.cell(alliance, out.targetSide), arcPlanner.config(), field.hiveFrame());
        }
    }

    /** Dashboard status line for auto-score: its state, or the fault that stopped it. Sent only when one changes. */
    private void autoShootStatus(AutoShootController.Outputs out) {
        if (out.state == shownState && out.fault == shownFault) {
            return;
        }
        boolean newFault = out.fault != shownFault && out.fault != AutoShootController.Fault.NONE;
        shownState = out.state;
        shownFault = out.fault;
        if (out.fault != AutoShootController.Fault.NONE) {
            DashboardHooks.status("warn", "Auto-shoot fault: " + out.fault.name());
            if (newFault) {
                EventLog.event("warn", "autoshoot", "Fault: " + out.fault.name() + " (" + controller.faultText() + ")");
            }
        } else if (out.state == AutoShootController.State.IDLE) {
            DashboardHooks.status("ok", "Auto-shoot idle");
        } else {
            DashboardHooks.status("info", "Auto-shoot: " + out.state.name());
        }
    }

    /**
     * The Driver Station screen: alerts first, each line at most {@link ScreenText#MAX} characters. README.md "Waiting and Stopped"
     * explains each "Waiting:" and "Stopped:" line.
     */
    private void report(AutoShootController.Outputs out) {
        if (drive != null && estimator.gyrosDisagree()) {
            telemetry.addLine("GYROS DISAGREE: check Pinpoint cable");
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO (port 3)");
        }
        if (out == null) {
            telemetry.addLine("AUTO-SHOOT OFF: no odometry");
        }
        if (!parkCueLine.isEmpty()) {
            telemetry.addLine(parkCueLine);
        }
        if (mechanisms.unjammingIndexer() || mechanisms.unjammingShooter()) {
            telemetry.addLine("CLEARING A JAM");
        }
        if (mechanisms.reversingRoller()) {
            telemetry.addLine("REVERSING intake");
        }
        if (autoShovel.active()) {
            telemetry.addLine(SHOVEL_FROM_AUTO_LINE);
        }
        if (park != null) {
            if (park.state != ParkAssist.State.IDLE) {
                telemetry.addLine(park.message);
            }
            ActionLog.change("park says", park.detail);
        }
        if (flower != null) {
            // also while the shovel waits to stow: it says why RT and D-pad down do nothing
            if (flower.state != FlowerAssist.State.IDLE || TeleOpRules.flowerBusy(flowerAssist)) {
                telemetry.addLine(flower.message);
            }
            ActionLog.changeWords("FLOWER says", flower.detail);
        }
        telemetry.addLine("HIVE up: " + tracker.upSide() + (tracker.confirmed() ? "" : " ?") + " " + hiveFill.fill().text());
        if (out != null) {
            for (String line : ScreenText.wrap("Shoot: " + out.message + (preSpin.active() ? "  PRE-SPIN" : ""))) {
                telemetry.addLine(line);
            }
            if (out.state != AutoShootController.State.IDLE) {
                telemetry.addLine("Shots " + out.shotsFired + "/" + GameRules.POLLEN_CAPACITY);
                ActionLog.change("shots", String.valueOf(out.shotsFired), String.format(Locale.US, " (%.0f in, aim %.1f deg, %.0f/%.0f tps)",
                        out.rangeIn, out.aimErrorDeg, flywheelTpsNow, out.flywheelTargetTps));
                if (!Double.isNaN(out.rangeIn)) {
                    DashboardHooks.range(out.rangeIn);
                }
            }
        }
        reportPosition();
        telemetry.addLine("Sticks: " + TeleOpRules.sticksLine(drive == null, fieldCentric, assistDriving(), estimator.driveHeadingKnown(),
                pinpointLostNow, Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON, Controls.SLOW_MODE_BUTTON));
    }

    /** The position line; "?" = a start pose the camera has not checked yet. */
    private void reportPosition() {
        if (drive == null) {
            telemetry.addLine("Position: no odometry");
        } else if (estimator.poseKnown()) {
            Pose2 p = estimator.fieldPose();
            telemetry.addLine(String.format(Locale.US, "Position %.0f, %.0f, %.0f deg", p.x, p.y, p.headingDegrees())
                    + (estimator.cameraConfirmed() ? "" : " ?"));
        } else {
            telemetry.addLine("Position UNKNOWN: show a HIVE tag");
        }
    }

    /**
     * STOP: everything off. The parts can be null if init() failed. The end pose is not saved: only the Auto Route Picker saves one,
     * because the robot may be carried before the next run.
     */
    @Override
    public void stop() {
        ActionLog.log("STOP");
        if (shovel != null && !autoShovel.active()) {
            shovel.stow();                // not while AUTO's shovel may still be in the FLOWER
        }
        if (mechanisms != null) {
            mechanisms.stop();
        } else {
            if (intake != null) {
                intake.stopIntake();
            }
            if (launcher != null) {
                launcher.stop();
            }
        }
        if (legacyDrive != null) {
            legacyDrive.drive(0.0, 0.0, 0.0);
        }
        if (vision != null) {
            vision.stop();
        }
        if (drive != null) {
            drive.stop();
        }
        RobotDrawings.clearShot();            // the laptop must not show this run's shot under the next route
        RobotDrawings.mechanisms(false, autoShovel != null && autoShovel.active(), false);
    }
}
