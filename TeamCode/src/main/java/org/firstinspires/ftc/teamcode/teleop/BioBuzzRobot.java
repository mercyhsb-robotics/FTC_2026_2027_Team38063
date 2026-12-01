package org.firstinspires.ftc.teamcode.teleop;

import java.util.Collections;
import java.util.List;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Alliance;
import org.firstinspires.ftc.teamcode.autoshoot.core.Angles;
import org.firstinspires.ftc.teamcode.autoshoot.core.AutoShootController;
import org.firstinspires.ftc.teamcode.autoshoot.core.CameraModel;
import org.firstinspires.ftc.teamcode.autoshoot.core.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.autoshoot.core.ConstantsCheck;
import org.firstinspires.ftc.teamcode.autoshoot.core.ClusterView;
import org.firstinspires.ftc.teamcode.autoshoot.core.FieldModel;
import org.firstinspires.ftc.teamcode.autoshoot.core.HiveTracker;
import org.firstinspires.ftc.teamcode.autoshoot.core.ParkAssist;
import org.firstinspires.ftc.teamcode.autoshoot.core.Pose2;
import org.firstinspires.ftc.teamcode.autoshoot.core.PoseCorrector;
import org.firstinspires.ftc.teamcode.autoshoot.core.FieldCentric;
import org.firstinspires.ftc.teamcode.autoshoot.core.PoseStore;
import org.firstinspires.ftc.teamcode.autoshoot.core.RobotCheckText;
import org.firstinspires.ftc.teamcode.autoshoot.core.ScoringPlanner;
import org.firstinspires.ftc.teamcode.autoshoot.core.ShotTable;
import org.firstinspires.ftc.teamcode.autoshoot.core.VisionFrame;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;
import org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive.MecanumDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The driver-controlled TeleOp (gamepad 1): sticks drive, hold D-pad up to auto-shoot, hold Menu to park. Logic: {@code autoshoot.core}.
 * Buttons: {@code BioBuzzConstants.Controls}. Auto-shooting turns off the intake and manual buttons (the robot holds at most 4 POLLEN).
 */
@TeleOp
public class BioBuzzRobot extends OpMode {
    // ---- mechanisms
    // Flywheel and the feeder servo that pushes a POLLEN into it.
    private Launcher launcher;
    private Intake intake;
    // Corner intake servos (continuous rotation: setPower(-1..1) sets speed and direction).
    private CRServo servoLeft;
    private CRServo servoRight;
    // Rules for the manual shoot, intake and jam buttons (shared with the Manual TeleOp).
    private ManualMechanisms mechanisms;

    // ---- drive (Pedro owns the motors; otherwise the legacy class does)
    // Pedro/Pinpoint drive; null if Pedro could not start (then auto-shoot is off).
    private PedroDrive drive;
    // Fallback drive without odometry; only made if Pedro failed.
    private MecanumDrive legacyDrive;
    private String driveNote = "";

    // ---- vision
    // Limelight camera; null if not found.
    private LimelightVision vision;
    private String visionNote = "";

    // ---- logic
    // Field map: HIVE cells, walls, obstacles.
    private final FieldModel field = new FieldModel();
    // Distance to the HIVE (in) -> flywheel speed (ticks/s).
    private ShotTable table;
    // Constants check from INIT: errors, warnings and the ADD placeholders.
    private ConstantsCheck.Report constantsReport;
    // Camera mount on the robot (BioBuzzConstants.Vision).
    private final CameraModel camera = CameraModel.fromConstants();
    // Turns the AprilTags in a frame into facts per HIVE cell (up/down, range, turn needed).
    private ClusterAnalyzer analyzer;
    // Picks the closest legal place to shoot from.
    private ScoringPlanner planner;
    // Our alliance; RED until changed in INIT.
    private Alliance alliance = Alliance.RED;
    // Which cell of our HIVE we believe is tipped UP.
    private HiveTracker tracker;
    // Hold-to-shoot state machine (plan, drive, align, feed).
    private AutoShootController controller;
    private ParkAssist parkAssist;
    // Camera fix for odometry drift (off unless BioBuzzConstants.Vision.POSE_CORRECTION_ENABLED).
    private PoseCorrector corrector;

    // ---- state
    // System.nanoTime() (ns) at PLAY; nowSec() counts from it.
    private long startNanos;
    // True once odometry has a start pose we believe; auto-shoot needs it.
    private boolean poseTrusted;
    private String poseSource = "";
    // Toggle button on the previous loop (to catch a new press).
    private boolean prevToggle;
    // True = the sticks mean field directions (needs the odometry pose); Y switches it. prevFieldToggle catches a new Y press.
    private boolean fieldCentric = BioBuzzConstants.Controls.FIELD_CENTRIC_START;
    private boolean prevFieldToggle;
    // nowSec time (s) when the heading-zero button was first held; NaN = not held. zeroLatched = it already fired for this hold.
    private double zeroHeldSinceSec = Double.NaN;
    private boolean zeroLatched;
    // Auto-shoot state on the previous loop (to catch the shoot button release).
    private AutoShootController.State prevState = AutoShootController.State.IDLE;
    // True while a jam-clearing button is held (shown on screen).
    private boolean unjamIndexerNow;
    private boolean unjamShooterNow;
    // Latest auto-shoot output (stored only).
    private AutoShootController.Outputs lastOut;
    // Latest park-assist output; null before the first loop or without Pedro.
    private ParkAssist.Outputs lastPark;
    private List<ClusterView> lastViews = Collections.emptyList();
    private VisionFrame lastFrame;

    /** INIT: checks the constants, finds the hardware and builds the logic objects. */
    @Override
    public void init() {
        constantsReport = ConstantsCheck.run();
        if (!constantsReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors);
        }
        table = ShotTable.fromConstants();

        // Bulk caching: the hub sends all encoder/sensor reads in one batch; AUTO refreshes it by itself.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        launcher = new Launcher();
        launcher.init(hardwareMap, telemetry);
        intake = new Intake();
        intake.init(hardwareMap);
        servoLeft = hardwareMap.get(CRServo.class, BioBuzzConstants.Hardware.LEFT_INTAKE_SERVO);
        servoRight = hardwareMap.get(CRServo.class, BioBuzzConstants.Hardware.RIGHT_INTAKE_SERVO);
        mechanisms = new ManualMechanisms(launcher, intake, servoLeft, servoRight);

        // Pedro builds the Pinpoint localizer first, so a failure leaves the drive motors untouched.
        try {
            drive = new PedroDrive(Constants.create(hardwareMap));
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            driveNote = "LEGACY drive (Pedro/Pinpoint failed: " + e.getMessage() + ")";
            legacyDrive = new MecanumDrive();
            legacyDrive.init(hardwareMap);
        }

        // The camera is optional: without it the robot cannot confirm which cell is up.
        try {
            vision = new LimelightVision(hardwareMap, camera);
            vision.start();
            visionNote = "Limelight started";
        } catch (RuntimeException e) {
            vision = null;
            visionNote = "NO Limelight (" + e.getMessage() + ")";
        }

        analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(table));
        corrector = new PoseCorrector(PoseCorrector.Config.fromConstants());

        // If a recent OpMode saved its pose, start with the same alliance.
        PoseStore.Snapshot snap = PoseStore.load(System.nanoTime(), BioBuzzConstants.Controls.POSE_CARRYOVER_MAX_AGE_SEC);
        if (snap != null) {
            alliance = snap.alliance;
        }
        showAllianceColor();
    }

    /** INIT loop: lets the driver pick the alliance and shows the pre-match checks. */
    @Override
    public void init_loop() {
        // Only on a change, so the light is not rewritten every loop.
        if (GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.ALLIANCE_RED_BUTTON) && alliance != Alliance.RED) {
            alliance = Alliance.RED;
            showAllianceColor();
        } else if (GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.ALLIANCE_BLUE_BUTTON) && alliance != Alliance.BLUE) {
            alliance = Alliance.BLUE;
            showAllianceColor();
        }
        telemetry.addData("ALLIANCE", alliance + "  (" + BioBuzzConstants.Controls.ALLIANCE_RED_BUTTON + " = red, "
                + BioBuzzConstants.Controls.ALLIANCE_BLUE_BUTTON + " = blue)");
        telemetry.addData("Drive", driveNote);
        if (!constantsReport.warnings.isEmpty()) {
            telemetry.addData("Constants WARNINGS", constantsReport.warnings);
        }
        telemetry.addData("Placeholders still to measure", constantsReport.placeholders.size() + ": " + constantsReport.placeholders);
        if (vision != null) {
            vision.maintainPipeline();        // camera may still be booting: ask again for pipeline 0
        }
        // link = whether the Control Hub can reach the camera.
        telemetry.addData("Vision", visionNote + (vision != null ? "  link=" + vision.connected()
                + (vision.pipelineSelected() ? "" : "  (waiting for the camera to accept pipeline 0)") : ""));
        PoseStore.Snapshot snap = PoseStore.load(System.nanoTime(), BioBuzzConstants.Controls.POSE_CARRYOVER_MAX_AGE_SEC);
        telemetry.addData("Start pose", snap != null && snap.alliance == alliance
                ? String.format(java.util.Locale.US, "CARRIED OVER from the Auto Route Picker: x %.1f in, y %.1f in, heading %.0f deg (not the start place!)",
                        snap.pose.x, snap.pose.y, Math.toDegrees(snap.pose.heading))
                : "default: center of tile C1, front against the audience wall");
    }

    /** PLAY: starts the clock, builds the alliance-dependent logic and sets the start pose. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        // These need the final alliance.
        tracker = new HiveTracker(field, alliance, HiveTracker.Config.fromConstants());
        controller = new AutoShootController(alliance, field, planner, table, tracker,
                AutoShootController.Config.fromConstants());
        parkAssist = new ParkAssist(alliance, field, planner, ParkAssist.Config.fromConstants());

        PoseStore.Snapshot snap = PoseStore.load(System.nanoTime(), BioBuzzConstants.Controls.POSE_CARRYOVER_MAX_AGE_SEC);
        Pose2 startPose;
        if (snap != null && snap.alliance == alliance) {
            // Same alliance as the saved run: keep its HIVE belief too.
            startPose = snap.pose;
            tracker.reset(snap.hiveUpSide, snap.hiveConfirmed);
            poseSource = "carried over from the previous OpMode";
        } else {
            startPose = defaultStartPose();
            poseSource = "default start pose (tile C1, front on the audience wall)";
        }
        // Tell odometry where the robot is; it must really be standing there.
        if (drive != null) {
            drive.setPose(startPose);
            poseTrusted = true;
        }
    }

    /** Default start pose for the chosen alliance. Constants are for RED; BLUE is turned half a turn about the field center. */
    private Pose2 defaultStartPose() {
        Pose2 red = Pose2.ofDegrees(BioBuzzConstants.Controls.DEFAULT_START_X_IN,
                BioBuzzConstants.Controls.DEFAULT_START_Y_IN, BioBuzzConstants.Controls.DEFAULT_START_HEADING_DEG);
        return alliance.fromRed(red, field.size());
    }

    /** Lights the gamepad light bar in the alliance color. */
    private void showAllianceColor() {
        double[] c = alliance == Alliance.RED ? BioBuzzConstants.Controls.RED_LED : BioBuzzConstants.Controls.BLUE_LED;
        try {
            gamepad1.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }

    /** Seconds since PLAY (the auto-shoot clock). */
    private double nowSec() {
        return (System.nanoTime() - startNanos) / 1.0e9;
    }

    /** After PLAY, many times a second: sense, read the driver, decide, act, report. */
    @Override
    public void loop() {
        double now = nowSec();

        // 1. Sense.
        // Drive update first, once per loop: reads odometry and powers the motors.
        if (drive != null) {
            drive.update();
        }
        // Current pose (in, rad); null without a Pedro drive.
        Pose2 pose = drive != null ? drive.pose() : null;
        // Camera snapshot; without a Limelight an "unavailable" frame avoids special cases.
        VisionFrame frame = vision != null ? vision.read(now)
                : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, now);
        // What the camera says about each cell of our HIVE (uses the odometry heading).
        List<ClusterView> views = pose != null ? analyzer.analyze(alliance, pose.heading, frame.tags)
                : Collections.<ClusterView>emptyList();
        if (pose != null) {
            tracker.update(now, frame, views, HiveTracker.sideOf(pose, field));
            // The position fix may use an UP cell of either HIVE (red or blue), so it works on both sides of the field.
            pose = correctDrift(now, pose, frame, analyzer.analyzeBothAlliances(pose.heading, frame.tags));
        }
        lastFrame = frame;
        lastViews = views;

        // 2. Driver inputs.
        double[] sticks = readSticks();
        applyFieldCentric(sticks, pose, now);
        boolean toggle = GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.TOGGLE_HIVE_BUTTON);
        // Act on the press itself (rising edge), not while held.
        if (toggle && !prevToggle) {
            tracker.toggle();
            gamepad1.rumble(BioBuzzConstants.Controls.RUMBLE_STARTED_MS);
        }
        prevToggle = toggle;
        // A jam button (either gamepad) cancels auto-shoot, as if shoot was released, so the driver can clear a jam.
        boolean unjamRequested = ManualMechanisms.jamButtonHeld(gamepad1, gamepad2);
        boolean shootHeld = GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.SHOOT_BUTTON) && !unjamRequested;

        // 3. Decide. Without Pedro there is no pose, so no auto-shoot and out stays null.
        AutoShootController.Outputs out = null;
        if (drive != null) {
            AutoShootController.Inputs in = new AutoShootController.Inputs();
            in.nowSec = now;                             // s since PLAY
            in.shootHeld = shootHeld;
            in.pose = pose;
            in.speedInS = drive.speedInPerSec();         // in/s
            in.omegaRadS = drive.omegaRadPerSec();       // rad/s
            in.poseTrusted = poseTrusted;
            in.flywheelTps = launcher.velocity();        // ticks/s
            in.frame = frame;
            in.views = views;
            in.stickMagnitude = sticks[3];               // 0..1; lets the controller see the driver taking over
            out = controller.update(in);
            lastOut = out;
        }

        // Park assist (hold the park button). Shoot, jam buttons and a running auto-shoot take priority and stop it.
        ParkAssist.Outputs park = null;
        if (drive != null) {
            boolean autoShootActive = out != null && out.state != AutoShootController.State.IDLE;
            ParkAssist.Inputs pin = new ParkAssist.Inputs();
            pin.nowSec = now;
            pin.parkHeld = GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.PARK_BUTTON);
            pin.otherFeatureActive = ParkAssist.otherFeatureActive(
                    GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.SHOOT_BUTTON), unjamRequested, autoShootActive);
            pin.pose = pose;
            pin.speedInS = drive.speedInPerSec();
            pin.poseTrusted = poseTrusted;
            pin.stickMagnitude = sticks[3];
            park = parkAssist.update(pin);
            lastPark = park;
        }

        // 4. Act.
        // Any auto-shoot state except IDLE (DONE and FAULT last until the shoot button is released).
        boolean automatic = out != null && out.state != AutoShootController.State.IDLE;
        // Park assist drives while planning, driving or parked; after a refusal the driver has the sticks.
        boolean parkDriving = park != null && (park.state == ParkAssist.State.PLAN || park.state == ParkAssist.State.DRIVING
                || park.state == ParkAssist.State.PARKED);
        if (automatic) {
            intake.stopIntake();                    // no intake while shooting: max 4 held
            servoLeft.setPower(0);
            servoRight.setPower(0);
            launcher.setTargetVelocity(out.flywheelTargetTps);   // ticks/s
            launcher.setFeederOn(out.feederOn);                  // controller decides when to feed
            // Do the controller's drive command: follow a route, hold a pose, or (FAULT) use the sticks.
            drive.apply(out, sticks[0], sticks[1], sticks[2]);
            unjamIndexerNow = false;
            unjamShooterNow = false;
            mechanisms.clearStatus();                // manual buttons are off: clear old status
        } else {
            if (prevState != AutoShootController.State.IDLE) {
                launcher.stop();                    // shoot button just released
            }
            if (drive != null) {
                // Parking uses the same follow/hold code as shooting; the mechanisms stay manual.
                drive.apply(parkDriving ? park.toDriveCommand() : out, sticks[0], sticks[1], sticks[2]);
            } else {
                // Legacy drive takes raw stick values (signs: see MecanumDrive.drive).
                legacyDrive.drive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            }
            manualControls();
        }
        if (out != null) {
            prevState = out.state;
            giveFeedback(out.cue);
        }
        if (park != null) {
            giveFeedback(park.cue);
        }

        // 5. Report.
        report(out, pose);
    }

    /** Nudges odometry toward the truth after a good HIVE tag sighting (skipped while feeding). Returns the pose to use. */
    private Pose2 correctDrift(double now, Pose2 pose, VisionFrame frame, List<ClusterView> views) {
        if (controller != null && controller.state() == AutoShootController.State.FEED) {
            return pose;
        }
        PoseCorrector.Correction fix = corrector.update(now, pose, drive.speedInPerSec(), drive.omegaRadPerSec(),
                frame, views);
        if (fix == null) {
            return pose;                   // no correction this loop
        }
        Pose2 corrected = new Pose2(pose.x + fix.dx, pose.y + fix.dy, pose.heading);   // heading stays with the gyro
        drive.setPose(corrected);
        return corrected;
    }

    /**
     * Reads the sticks into {forward, strafe, turn, push}: each -1..1 (forward +, strafe + = left, turn + = counter-clockwise).
     * Push is the left stick's size, 0..1. Applies deadband and scale.
     */
    private double[] readSticks() {
        double lx = -gamepad1.left_stick_x;       // stick right = negative strafe (+ is LEFT)
        double ly = -gamepad1.left_stick_y;       // SDK stick up is negative; forward is +
        double rx = -gamepad1.right_stick_x;      // stick right = clockwise = negative turn
        double mag = Math.hypot(lx, ly);
        double db = BioBuzzConstants.Controls.STICK_DEADBAND;
        // Deadband: tiny stick values count as zero; the rest is stretched back to 0..1 so there is no jump.
        double scale = mag < db ? 0.0 : (mag - db) / (1.0 - db) / mag;
        // Left bumper held = slow mode (left hand: stick + bumper), so the right hand can take POLLEN in at the same time.
        double slow = GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SLOW_MODE_BUTTON) ? BioBuzzConstants.Manual.SLOW_MODE_SCALE : 1.0;
        double fwd = ly * scale * BioBuzzConstants.Controls.MANUAL_FORWARD_SIGN * BioBuzzConstants.Controls.MANUAL_DRIVE_SCALE * slow;
        double str = lx * scale * BioBuzzConstants.Controls.MANUAL_STRAFE_SIGN * BioBuzzConstants.Controls.MANUAL_DRIVE_SCALE * slow;
        double turn = Math.abs(rx) < db ? 0.0 : rx * BioBuzzConstants.Controls.MANUAL_TURN_SIGN * BioBuzzConstants.Controls.MANUAL_TURN_SCALE * slow;
        return new double[]{fwd, str, turn, Math.min(1.0, mag)};
    }

    /** Manual shoot, intake and jam controls ({@link ManualMechanisms}); used only when not auto-shooting. */
    private void manualControls() {
        mechanisms.update(gamepad1, gamepad2, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS);
        unjamIndexerNow = mechanisms.unjammingIndexer();
        unjamShooterNow = mechanisms.unjammingShooter();
    }

    /** True while auto-aim / auto-shoot or park assist is doing something (state not IDLE). */
    private boolean autoActive() {
        return (controller != null && controller.state() != AutoShootController.State.IDLE)
                || (parkAssist != null && parkAssist.state() != ParkAssist.State.IDLE);
    }

    /** The field direction "away from the driver" in odometry radians (RED frame; BLUE is the RED field turned half a turn). */
    private double awayFromDriverRad() {
        return Angles.normalize(Math.toRadians(BioBuzzConstants.Controls.FIELD_CENTRIC_FORWARD_DEG)
                + (alliance == Alliance.BLUE ? Math.PI : 0.0));
    }

    /**
     * Field-centric drive: Y switches it on or off (one buzz = field-centric, two blips = robot-centric). When on, the stick
     * push is turned by the robot's odometry heading so "up" always means the same field direction. Changes sticks[0] (forward)
     * and sticks[1] (strafe, + = left) in place. Needs a trusted pose; without one the sticks stay robot-centric.
     */
    private void applyFieldCentric(double[] sticks, Pose2 pose, double now) {
        boolean button = GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.FIELD_CENTRIC_TOGGLE_BUTTON);
        if (button && !prevFieldToggle) {
            fieldCentric = !fieldCentric;
            if (fieldCentric) {
                gamepad1.rumble(BioBuzzConstants.Controls.RUMBLE_STARTED_MS);
            } else {
                gamepad1.rumbleBlips(BioBuzzConstants.Controls.RUMBLE_DONE_BLIPS);
            }
        }
        prevFieldToggle = button;
        // Hold the zero button with the robot's front facing away from you: that sets the odometry heading (only when not auto-shooting).
        boolean idle = !autoActive();
        if (pose != null && drive != null && idle && GamepadButtons.pressed(gamepad1, BioBuzzConstants.Controls.HEADING_ZERO_BUTTON)) {
            if (Double.isNaN(zeroHeldSinceSec)) {
                zeroHeldSinceSec = now;
            }
            if (!zeroLatched && now - zeroHeldSinceSec >= BioBuzzConstants.Manual.HEADING_RESET_HOLD_SEC) {
                drive.setPose(new Pose2(pose.x, pose.y, awayFromDriverRad()));   // position kept; only the heading is set
                zeroLatched = true;
                gamepad1.rumbleBlips(BioBuzzConstants.Controls.RUMBLE_DONE_BLIPS);
            }
        } else {
            zeroHeldSinceSec = Double.NaN;
            zeroLatched = false;
        }
        // While auto-aim, auto-shoot or auto-park is active the sticks stay robot-centric (only a driver takeover or a fault uses
        // them), so the field-centric heading and the Limelight can never skew the alignment. Field-centric returns when it ends.
        if (!fieldCentric || pose == null || !poseTrusted || autoActive()) {
            return;
        }
        // The direction "stick up" means, in field radians: the zeroed heading, else the field default (BLUE is the RED field
        // turned half a turn).
        double upRad = awayFromDriverRad();
        // Robot heading measured from that direction; stick right = -strafe because strafe + is LEFT.
        FieldCentric.Push push = FieldCentric.toRobotFrame(-sticks[1], sticks[0], pose.heading - upRad);
        sticks[0] = push.forward;
        sticks[1] = -push.right;
    }

    /** Turns the controller's cue into gamepad rumble (the driver may be watching the field). */
    private void giveFeedback(AutoShootController.Cue cue) {
        switch (cue) {
            case STARTED:
                gamepad1.rumble(BioBuzzConstants.Controls.RUMBLE_STARTED_MS);
                break;
            case ARRIVED:
                gamepad1.rumble(BioBuzzConstants.Controls.RUMBLE_ARRIVED_MS);
                break;
            case DONE:
                gamepad1.rumbleBlips(BioBuzzConstants.Controls.RUMBLE_DONE_BLIPS);
                break;
            case FAULT:
                // Full strength on both motors so a fault is hard to miss.
                gamepad1.rumble(1.0, 1.0, BioBuzzConstants.Controls.RUMBLE_FAULT_MS);
                break;
            default:
                break;
        }
    }

    /** Shows the key numbers on the Driver Station (docs/START_HERE.md explains the Waiting / Stopped reasons). */
    private void report(AutoShootController.Outputs out, Pose2 pose) {
        telemetry.addData("Alliance", alliance + "   Drive: " + driveNote);
        telemetry.addData("Sticks", fieldCentric && poseTrusted && autoActive()
                ? "robot-centric while the robot aims, shoots or parks (field-centric returns when you let go)"
                : fieldCentric && poseTrusted
                ? "FIELD-CENTRIC, up = away from the audience wall (" + BioBuzzConstants.Controls.FIELD_CENTRIC_TOGGLE_BUTTON + " = robot-centric)"
                : "robot-centric (" + BioBuzzConstants.Controls.FIELD_CENTRIC_TOGGLE_BUTTON + " = field-centric)");
        telemetry.addLine("Heading wrong? Face the robot's FRONT away from you and hold "
                + RobotCheckText.button(BioBuzzConstants.Controls.HEADING_ZERO_BUTTON) + " half a second.");
        telemetry.addData("Camera pose fix", corrector.status());
        if (unjamIndexerNow || unjamShooterNow) {
            telemetry.addData("CLEARING A JAM", (unjamIndexerNow ? "indexer BACKWARD (slow)  " : "")
                    + (unjamShooterNow ? "shooter wheel BACKWARD (slow)" : ""));
        }
        if (mechanisms.reversingRoller() || mechanisms.reversingFeelers()) {
            telemetry.addData("REVERSING", (mechanisms.reversingRoller() ? "intake roller  " : "")
                    + (mechanisms.reversingFeelers() ? "feelers" : ""));
        }
        if (out == null) {
            telemetry.addLine("AUTO-SHOOT DISABLED: " + driveNote);
        } else {
            telemetry.addData("Auto-shoot", out.message);
            if (out.state != AutoShootController.State.IDLE) {
                telemetry.addData("  shots", out.shotsFired + " / " + BioBuzzConstants.Shooter.MAX_SHOTS_PER_VOLLEY
                        + "   target side " + out.targetSide);
                // range = in from the ball exit to the aim point; aim error = deg still to turn.
                telemetry.addData("  range / aim error", String.format("%.1f in / %.1f deg", out.rangeIn, out.aimErrorDeg));
                telemetry.addData("  flywheel", String.format("%.0f / %.0f tps  feeder=%s", launcher.velocity(),
                        out.flywheelTargetTps, out.feederOn));
            }
            if (out.fault != AutoShootController.Fault.NONE) {
                telemetry.addData("  stopped because", out.fault);
            }
        }
        if (lastPark != null) {
            telemetry.addData("Park assist", lastPark.message);
            if (lastPark.state != ParkAssist.State.IDLE && !Double.isNaN(lastPark.overlapIn)) {
                telemetry.addData("  in the LOADING ZONE by", String.format("%.1f in", lastPark.overlapIn));
            }
        }
        telemetry.addData("HIVE up side", tracker.upSide() + (tracker.confirmed() ? " (seen)" : " (not confirmed)")
                + "   toggle: " + BioBuzzConstants.Controls.TOGGLE_HIVE_BUTTON);
        telemetry.addData("Vision", lastFrame.status + "  tags=" + lastFrame.tags.size() + "  clusters=" + lastViews.size()
                + (lastViews.isEmpty() ? "" : "  " + lastViews.get(0)));
        if (pose != null) {
            telemetry.addData("Pose", pose + "  [" + poseSource + "]");
            telemetry.addData("Drift correction", corrector.status());
        }
    }

    /** STOP: switches the mechanisms off, stops the camera and saves the pose for the next OpMode. */
    @Override
    public void stop() {
        // null if init() failed, so check first.
        if (mechanisms != null) {
            mechanisms.stop();            // flywheel brakes; feeder, roller and both corner servos off
        } else {
            if (intake != null) {
                intake.stopIntake();
            }
            if (launcher != null) {
                launcher.stop();
            }
        }
        if (legacyDrive != null) {
            legacyDrive.drive(0.0, 0.0, 0.0);   // fallback drive: wheels off
        }
        if (vision != null) {
            vision.stop();
        }
        if (drive != null) {
            // The end pose is NOT saved here: a run of this OpMode that starts from the pose the last one ended at would be
            // wrong whenever someone picks the robot up and puts it back on the start place. Only the Auto Route Picker saves.
            drive.stop();
        }
    }
}
