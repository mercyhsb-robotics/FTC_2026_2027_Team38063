package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import java.util.ArrayList;
import java.util.List;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckConfig;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckDevice;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * "00 Robot Check": run it first on the real robot (on blocks). Tests each part and ends with a PASS / FAIL list.
 * SAFETY: nothing moves until A; tests are short and low power; B stops all motors at once. Y = skip a step, X = redo it.
 */
@TeleOp(name = "00 Robot Check", group = "1 Start here")
public class RobotCheckOpMode extends OpMode {
    private RobotCheckConfig cfg;
    private List<String> configProblems = new ArrayList<String>();
    private RobotCheck check;
    private final RobotCheck.Inputs in = new RobotCheck.Inputs();

    // Devices are null if missing. Wheels in RobotCheckDevice.WHEELS order.
    private final DcMotor[] wheels = new DcMotor[RobotCheckDevice.WHEELS.length];
    private RobotCheck.DriveKind driveKind = RobotCheck.DriveKind.PEDRO;
    private String driveNote = "";          // why Pedro could not start
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint; // only to read its status
    private DcMotor intakeMotor;
    private Launcher launcher;              // null if the flywheel or feeder is missing
    private CRServo feederServo;
    private Launcher gateMover;             // the Launcher's open / close positions
    private final Shovel shovel = new Shovel();
    private LimelightVision vision;

    private long startNanos;
    private String faultText;               // the loop threw: shown until STOP

    // ------------------------------------------------------------------------------------------ INIT

    /** Finds every device (a missing one is not an error) and leaves everything off. */
    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_HEALTH);
        cfg = RobotCheckConfig.fromConstants();
        configProblems = cfg.problems();
        check = new RobotCheck(cfg);

        // bulk caching, as in the TeleOp
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        in.present.clear();
        for (RobotCheckDevice d : RobotCheckDevice.values()) {
            if (find(sdkType(d.kind), d.configName) != null) {
                in.present.add(d);
            }
        }

        // each part on its own, so one problem never stops the other checks
        setUpDrive();
        setUpMechanisms();
        setUpCamera();
        stopEverything();
    }

    /** The device, or null if it is not in the configuration (or the lookup throws). */
    private <T> T find(Class<? extends T> type, String name) {
        try {
            return hardwareMap.tryGet(type, name);
        } catch (RuntimeException e) {
            return null;
        }
    }

    private static Class<?> sdkType(RobotCheckDevice.Kind kind) {
        switch (kind) {
            case MOTOR:
                return DcMotor.class;
            case CONTINUOUS_SERVO:
                return CRServo.class;
            case SERVO:
                return Servo.class;
            case ODOMETRY_COMPUTER:
                return GoBildaPinpointDriver.class;
            case IMU:
                return IMU.class;
            default:
                return Limelight3A.class;
        }
    }

    /** Picks the drive like BioBuzzRobot (Pedro, else the backup MecanumDrive) and sets that drive's wheel directions. */
    private void setUpDrive() {
        try {
            // does not move the wheels
            localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            driveKind = RobotCheck.DriveKind.PEDRO;
        } catch (RuntimeException e) {
            localizer = null;
            driveKind = RobotCheck.DriveKind.LEGACY;
            driveNote = String.valueOf(e.getMessage());
        }
        pinpoint = find(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);

        if (driveKind == RobotCheck.DriveKind.LEGACY) {
            // its init() sets the motor directions
            try {
                new MecanumDrive().init(hardwareMap);
            } catch (RuntimeException ignored) {
                // the check reports a missing motor or IMU
            }
        }
        for (int i = 0; i < wheels.length; i++) {
            wheels[i] = find(DcMotor.class, RobotCheckDevice.WHEELS[i].configName);
            if (wheels[i] != null) {
                wheels[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                if (driveKind == RobotCheck.DriveKind.PEDRO) {
                    wheels[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }
        }
        if (driveKind == RobotCheck.DriveKind.PEDRO) {
            setWheelDirection(0, Constants.drivetrainConfig.frontLeftDirection.get());
            setWheelDirection(1, Constants.drivetrainConfig.backLeftDirection.get());
            setWheelDirection(2, Constants.drivetrainConfig.frontRightDirection.get());
            setWheelDirection(3, Constants.drivetrainConfig.backRightDirection.get());
        }
    }

    private void setWheelDirection(int wheel, DcMotor.Direction direction) {
        if (wheels[wheel] != null) {
            wheels[wheel].setDirection(direction);
        }
    }

    /** Uses the real Launcher, Intake and Shovel classes, so their settings are what gets tested. */
    private void setUpMechanisms() {
        if (in.present.contains(RobotCheckDevice.FLYWHEEL) && in.present.contains(RobotCheckDevice.FEEDER)) {
            try {
                launcher = new Launcher();
                launcher.init(hardwareMap);
            } catch (RuntimeException e) {
                launcher = null;
            }
        }
        feederServo = find(CRServo.class, RobotCheckDevice.FEEDER.configName);
        if (launcher == null && feederServo != null) {
            // normally set by Launcher.init
            feederServo.setDirection(BioBuzzConstants.Shooter.FEEDER_INVERTED
                    ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        }
        intakeMotor = find(DcMotor.class, RobotCheckDevice.INTAKE_MOTOR.configName);
        if (intakeMotor != null) {
            new Intake().configure(intakeMotor);
        }
        setUpGate();
        try {
            shovel.configure(hardwareMap.tryGet(Servo.class, RobotCheckDevice.SHOVEL.configName));   // STOWED, held
        } catch (RuntimeException e) {
            shovel.configure(null);
        }
    }

    /** The Launcher already has the gate (closed at INIT); without one, a Launcher that only sets up the gate. */
    private void setUpGate() {
        if (!in.present.contains(RobotCheckDevice.GATE)) {
            return;
        }
        if (launcher != null && launcher.hasGate()) {
            gateMover = launcher;
            return;
        }
        try {
            Launcher gateOnly = new Launcher();
            gateOnly.configureGate(hardwareMap.tryGet(Servo.class, RobotCheckDevice.GATE.configName));   // closes it
            gateMover = gateOnly.hasGate() ? gateOnly : null;
        } catch (RuntimeException e) {
            gateMover = null;
        }
    }

    private void setUpCamera() {
        if (!in.present.contains(RobotCheckDevice.LIMELIGHT)) {
            return;
        }
        try {
            vision = new LimelightVision(hardwareMap, CameraModel.fromConstants());
            vision.start();
        } catch (RuntimeException e) {
            vision = null;
        }
    }

    @Override
    public void init_loop() {
        DashboardHooks.loopTick();
        if (vision != null) {
            // the first ask fails while the Limelight is still starting (about 20 s)
            vision.maintainPipeline();
        }
        for (String problem : configProblems) {
            addLines("SETTINGS PROBLEM: " + problem);
        }
        if (driveKind != RobotCheck.DriveKind.PEDRO) {
            telemetry.addLine("BACKUP drive: Pedro did not start");
        }
        telemetry.addLine("Wheels on blocks, then PLAY");
        telemetry.addLine("Gamepad 1: Menu + A");
    }

    @Override
    public void start() {
        startNanos = System.nanoTime();
        stopEverything();
    }

    // ------------------------------------------------------------------------------------------ LOOP

    @Override
    public void loop() {
        DashboardHooks.loopTick();
        boolean completed = false;
        try {
            if (!configProblems.isEmpty()) {
                // bad settings: run nothing
                stopEverything();
                for (String problem : configProblems) {
                    addLines("SETTINGS PROBLEM: " + problem);
                }
                telemetry.addLine("Fix DiagnosticsSettings.RobotCheck, rerun");
            } else if (faultText != null) {
                showFault();
            } else {
                double now = (System.nanoTime() - startNanos) / 1.0e9;
                readHardware(now);
                RobotCheck.Outputs out = check.update(in);
                applyCommands(out.commands);
                addLines(out.title);
                for (String line : out.lines) {
                    addLines(line);
                }
            }
            completed = true;
        } catch (RuntimeException e) {
            // every motor off first
            stopEverything();
            faultText = e.getClass().getSimpleName() + ": " + e.getMessage();
            showFault();
            completed = true;
        } finally {
            if (!completed) {
                stopEverything();
            }
        }
    }

    private void showFault() {
        stopEverything();
        telemetry.addLine("ERROR, motors off: STOP, tell a mentor");
        addLines(faultText);
    }

    private void addLines(String text) {
        for (String line : ScreenText.wrap(text)) {
            telemetry.addLine(line);
        }
    }

    private void readHardware(double now) {
        in.nowSec = now;
        in.buttons.clear();
        for (Button b : Button.values()) {
            if (GamepadButtons.pressed(gamepad1, b)) {
                in.buttons.add(b);
            }
        }
        in.leftTrigger = gamepad1.left_trigger > BioBuzzConstants.Driving.TRIGGER_THRESHOLD;
        in.rightTrigger = gamepad1.right_trigger > BioBuzzConstants.Driving.TRIGGER_THRESHOLD;
        in.gamepadType = String.valueOf(gamepad1.type);

        in.driveKind = driveKind;
        in.driveNote = driveNote;
        in.batteryVolts = readBatteryVolts();
        readPose();
        in.flywheelTps = launcher != null ? launcher.velocity() : 0.0;
        for (int i = 0; i < wheels.length; i++) {
            in.wheelTps[i] = encoderTps(wheels[i]);
        }
        in.intakeMotorTps = encoderTps(intakeMotor);

        if (vision != null) {
            in.visionConnected = vision.connected();
            in.frame = vision.read(now);
            in.visionFrames = vision.framesSeen();
        } else {
            in.visionConnected = false;
            in.frame = null;
            in.visionFrames = 0;
        }
    }

    /** A motor's encoder speed (ticks/s); NaN if it is missing or cannot be read. */
    private static double encoderTps(DcMotor motor) {
        try {
            return motor instanceof DcMotorEx ? ((DcMotorEx) motor).getVelocity() : Double.NaN;
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    /** The lowest hub voltage (V); NaN if none can be read. */
    private double readBatteryVolts() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double volts = sensor.getVoltage();
            if (volts > 0.0 && (Double.isNaN(lowest) || volts < lowest)) {
                lowest = volts;
            }
        }
        return lowest;
    }

    /** Pose through Pedro's localizer (in, rad). */
    private void readPose() {
        in.poseAvailable = false;
        if (localizer == null) {
            in.poseProblem = driveNote;
            return;
        }
        try {
            localizer.update();
            Pose pose = localizer.pose();
            in.poseXIn = pose.x();
            in.poseYIn = pose.y();
            in.poseHeadingRad = pose.heading();
            in.poseAvailable = true;
            in.poseProblem = "";
        } catch (RuntimeException e) {
            in.poseProblem = String.valueOf(e.getMessage());
        }
        in.pinpointStatus = "";
        if (pinpoint != null) {
            try {
                GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
                in.pinpointStatus = status == null ? "" : status.name();
            } catch (RuntimeException ignored) {
                // status stays ""
            }
        }
    }

    /** Every command every loop, so a zero really switches that part off. */
    private void applyCommands(RobotCheck.Commands c) {
        for (int i = 0; i < wheels.length; i++) {
            if (wheels[i] != null) {
                wheels[i].setPower(c.wheel == i ? c.wheelPower : 0.0);
            }
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(c.intakeMotorPower);
        }
        if (launcher != null) {
            launcher.setTargetVelocity(c.flywheelTps);
        }
        if (feederServo != null) {
            feederServo.setPower(c.feederPower);
        }
        if (gateMover != null) {
            gateMover.setGateOpen(c.gateOpen);
        }
        shovel.setExtended(c.shovelExtended);
    }

    // ------------------------------------------------------------------------------------------ STOP

    @Override
    public void stop() {
        stopEverything();
        if (vision != null) {
            vision.stop();
        }
    }

    /** Everything off, gate closed, shovel stowed, each on its own so one failure never leaves another running. Never throws. */
    private void stopEverything() {
        for (final DcMotor wheel : wheels) {
            if (wheel != null) {
                quietly(() -> wheel.setPower(0.0));
            }
        }
        if (intakeMotor != null) {
            quietly(() -> intakeMotor.setPower(0.0));
        }
        if (launcher != null) {
            quietly(() -> launcher.stop());
        }
        if (feederServo != null) {
            quietly(() -> feederServo.setPower(0.0));
        }
        if (gateMover != null) {
            quietly(() -> gateMover.setGateOpen(false));
        }
        quietly(shovel::stow);
    }

    private static void quietly(Runnable off) {
        try {
            off.run();
        } catch (RuntimeException ignored) {
            // keep switching the others off
        }
    }
}
