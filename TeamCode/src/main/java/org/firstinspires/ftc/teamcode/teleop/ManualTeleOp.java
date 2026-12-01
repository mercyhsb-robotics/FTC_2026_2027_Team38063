package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.Button;
import org.firstinspires.ftc.teamcode.autoshoot.core.ConstantsCheck;
import org.firstinspires.ftc.teamcode.autoshoot.core.ManualRules;
import org.firstinspires.ftc.teamcode.autoshoot.core.RobotCheckText;
import org.firstinspires.ftc.teamcode.autoshoot.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;
import org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive.MecanumDrive;

/**
 * "Manual TeleOp": simple competition OpMode. The driver aims and shoots by hand (no odometry, camera or auto-shoot). Field-centric drive.
 * Left stick drives, right stick turns, right trigger = SHOOT, right bumper = INTAKE. All buttons: {@code BioBuzzConstants.Controls}.
 */
@TeleOp(name = "Manual TeleOp", group = "0 Competition")
public class ManualTeleOp extends OpMode {
    private MecanumDrive drive;
    private Launcher launcher;
    private Intake intake;
    private CRServo servoLeft;
    private CRServo servoRight;
    private ManualMechanisms mechanisms;
    // Whole constants check, shown on the screen at INIT only.
    private ConstantsCheck.Report fullReport;

    // Flywheel shooting speed (ticks/s); D-pad up/down change it.
    private double shootTps = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
    // True = field-centric drive, false = robot-centric.
    private boolean fieldCentric = BioBuzzConstants.Manual.FIELD_CENTRIC_START;
    // Gyro heading (rad), read once per loop.
    private double headingRad;
    // Pitch and roll (rad) from the same IMU read; near zero on a level floor.
    private double pitchRad;
    private double rollRad;
    // False if the IMU did not start: field-centric drive is off and the screen says so.
    private boolean imuOk = true;
    // Last good heading, and the count of failed reads (a failed read keeps the last good heading).
    private double lastGoodHeadingRad;
    private int imuReadFailures;
    // getRuntime time (s) when the heading reset button was first held; NaN = not held. Done = fired for this hold.
    private double headingResetHeldSince = Double.NaN;
    private boolean headingResetDone;
    // True once the button zeroed the heading this run; the screen warns until then (field-centric only).
    private boolean headingZeroed;
    private final Press modeOn1 = new Press();
    // One per button and gamepad, so a press counts once.
    private final Press fasterOn1 = new Press();
    private final Press fasterOn2 = new Press();
    private final Press slowerOn1 = new Press();
    private final Press slowerOn2 = new Press();
    private final Press normalOn1 = new Press();
    private final Press normalOn2 = new Press();

    /** Remembers if a button was down on the previous loop, so a press counts once. */
    private static final class Press {
        private boolean previous;

        /** True only on the loop where the button goes from up to down. */
        boolean pressed(boolean down) {
            boolean edge = down && !previous;
            previous = down;
            return edge;
        }
    }

    /** INIT: checks the constants and finds the hardware. */
    @Override
    public void init() {
        // Fail early with a message that names the wrong setting.
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        if (!manual.ok()) {
            throw new IllegalStateException("The manual-control settings in BioBuzzConstants have errors: " + manual.errors);
        }
        // The other constants are checked for the screen only.
        fullReport = ConstantsCheck.run();
        // Bulk caching: the hub sends all readings in one batch.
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
        // Kept local until init() works, so stop() never meets a half-built drive.
        MecanumDrive legacyDrive = new MecanumDrive();
        legacyDrive.init(hardwareMap);
        drive = legacyDrive;
        imuOk = legacyDrive.imuOk();
        if (!imuOk) {
            fieldCentric = false;          // without the IMU only robot-centric drive can work
        }
    }

    /** While waiting for PLAY: shows the checks and the buttons. */
    @Override
    public void init_loop() {
        telemetry.addLine("Manual TeleOp ready. Press PLAY.");
        if (!fullReport.warnings.isEmpty()) {
            telemetry.addData("Constants WARNINGS", fullReport.warnings);
        }
        if (!fullReport.errors.isEmpty()) {
            telemetry.addData("Other constants problems (not used by this OpMode)", fullReport.errors);
        }
        telemetry.addData("Placeholders still to measure", fullReport.placeholders.size() + ": " + fullReport.placeholders);
        // Before PLAY: hold the heading reset button while the robot faces forward.
        readOrientation();
        handleHeadingReset();
        showOrientation();
        showButtons();
    }

    /** PLAY: a button already held now does not count as a press until it is let go. */
    @Override
    public void start() {
        modeOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.DRIVE_MODE_BUTTON));
        fasterOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SPEED_UP_BUTTON));
        fasterOn2.pressed(GamepadButtons.pressed(gamepad2, BioBuzzConstants.Manual.SPEED_UP_BUTTON));
        slowerOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SPEED_DOWN_BUTTON));
        slowerOn2.pressed(GamepadButtons.pressed(gamepad2, BioBuzzConstants.Manual.SPEED_DOWN_BUTTON));
        normalOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SPEED_RESET_BUTTON));
        normalOn2.pressed(GamepadButtons.pressed(gamepad2, BioBuzzConstants.Manual.SPEED_RESET_BUTTON));
    }

    /** After PLAY, many times a second: read the sticks and buttons, drive, shoot. */
    @Override
    public void loop() {
        boolean slow = pressedAny(BioBuzzConstants.Manual.SLOW_MODE_BUTTON);
        double scale = slow ? BioBuzzConstants.Manual.SLOW_MODE_SCALE : 1.0;
        readOrientation();
        handleHeadingReset();
        // Mode button: field-centric or robot-centric. One buzz = field-centric, two blips = robot-centric. No IMU = robot-centric only.
        if (modeOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.DRIVE_MODE_BUTTON))) {
            if (!imuOk) {
                gamepad1.rumble(BioBuzzConstants.Controls.RUMBLE_FAULT_MS);          // refused: no IMU
            } else {
                fieldCentric = !fieldCentric;
                if (fieldCentric) {
                    gamepad1.rumble(BioBuzzConstants.Controls.RUMBLE_STARTED_MS);
                } else {
                    gamepad1.rumbleBlips(BioBuzzConstants.Controls.RUMBLE_DONE_BLIPS);
                }
            }
        }
        if (fieldCentric) {
            // The sticks mean field directions (see MecanumDriveFieldCentricTest).
            drive.driveFieldCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, scale, headingRad);
        } else {
            drive.driveRobotCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, scale);
        }

        // Shooting speed: each press on either gamepad counts once.
        boolean faster = fasterOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SPEED_UP_BUTTON))
                | fasterOn2.pressed(GamepadButtons.pressed(gamepad2, BioBuzzConstants.Manual.SPEED_UP_BUTTON));
        boolean slower = slowerOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SPEED_DOWN_BUTTON))
                | slowerOn2.pressed(GamepadButtons.pressed(gamepad2, BioBuzzConstants.Manual.SPEED_DOWN_BUTTON));
        boolean normal = normalOn1.pressed(GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.SPEED_RESET_BUTTON))
                | normalOn2.pressed(GamepadButtons.pressed(gamepad2, BioBuzzConstants.Manual.SPEED_RESET_BUTTON));
        if (faster) {
            shootTps = ManualRules.trimShootSpeed(shootTps, 1, BioBuzzConstants.Manual.SPEED_STEP_TPS,
                    BioBuzzConstants.Manual.SPEED_MIN_TPS, BioBuzzConstants.Manual.SPEED_MAX_TPS);
        }
        if (slower) {
            shootTps = ManualRules.trimShootSpeed(shootTps, -1, BioBuzzConstants.Manual.SPEED_STEP_TPS,
                    BioBuzzConstants.Manual.SPEED_MIN_TPS, BioBuzzConstants.Manual.SPEED_MAX_TPS);
        }
        if (normal) {
            shootTps = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
        }

        // Shooter and intake (rules in ManualMechanisms).
        mechanisms.update(gamepad1, gamepad2, shootTps);

        report(slow);
    }

    /** STOP: everything off, the flywheel brakes. */
    @Override
    public void stop() {
        if (mechanisms != null) {
            mechanisms.stop();
        }
        if (drive != null) {
            drive.drive(0.0, 0.0, 0.0);
        }
    }

    /**
     * Hold the heading reset button ({@code Manual.HEADING_RESET_HOLD_SEC}) while the robot faces forward to zero the heading.
     * Two blips confirm.
     */
    private void handleHeadingReset() {
        if (!imuOk) {
            return;
        }
        if (!GamepadButtons.pressed(gamepad1, BioBuzzConstants.Manual.HEADING_RESET_BUTTON)) {
            headingResetHeldSince = Double.NaN;
            headingResetDone = false;
            return;
        }
        double now = getRuntime();
        if (Double.isNaN(headingResetHeldSince)) {
            headingResetHeldSince = now;
        }
        if (!headingResetDone && now - headingResetHeldSince >= BioBuzzConstants.Manual.HEADING_RESET_HOLD_SEC) {
            drive.resetHeading();
            headingRad = 0.0;
            headingResetDone = true;
            headingZeroed = true;
            gamepad1.rumbleBlips(BioBuzzConstants.Controls.RUMBLE_DONE_BLIPS);
        }
    }

    /** Reads heading, pitch and roll (rad) from the IMU. A failed read keeps the last good heading. */
    private void readOrientation() {
        try {
            double[] o = drive.orientationRad();
            headingRad = o[0];
            pitchRad = o[1];
            rollRad = o[2];
            lastGoodHeadingRad = headingRad;
        } catch (RuntimeException e) {
            imuReadFailures++;
            headingRad = lastGoodHeadingRad;
        }
    }

    /** Shows the heading, pitch and roll lines and the IMU warnings. */
    private void showOrientation() {
        telemetry.addData("Heading / pitch / roll (deg)", String.format("%.0f / %.0f / %.0f   (turning left makes the heading bigger)",
                Math.toDegrees(headingRad), Math.toDegrees(pitchRad), Math.toDegrees(rollRad)));
        if (!imuOk) {
            telemetry.addLine("IMU FAILED: field-centric drive is OFF. The robot drives robot-centric only. Tell a mentor.");
        }
        String zeroWarning = HeadingStatus.warning(imuOk, fieldCentric, headingZeroed,
                BioBuzzConstants.Manual.HEADING_RESET_BUTTON, BioBuzzConstants.Manual.HEADING_RESET_HOLD_SEC);
        if (zeroWarning != null) {
            telemetry.addLine(zeroWarning);
        }
        if (imuReadFailures > 0) {
            telemetry.addData("IMU read failures", imuReadFailures);
        }
    }

    private boolean pressedAny(Button b) {
        return GamepadButtons.pressed(gamepad1, b) || GamepadButtons.pressed(gamepad2, b);
    }

    /** The Driver Station screen while driving: shooter state and shooting speed. */
    private void report(boolean slow) {
        String doing;
        if (mechanisms.unjammingIndexer() || mechanisms.unjammingShooter()) {
            doing = "CLEARING A JAM: " + (mechanisms.unjammingIndexer() ? "indexer BACKWARD (slow)  " : "")
                    + (mechanisms.unjammingShooter() ? "shooter wheel BACKWARD (slow)" : "");
        } else if (mechanisms.shooting()) {
            doing = mechanisms.feeding() ? "SHOOTING (feeding)" : "SHOOTING: wheel spinning up";
        } else if (mechanisms.intaking()) {
            doing = "INTAKE";
        } else {
            doing = "idle";
        }
        if (mechanisms.reversingRoller() || mechanisms.reversingFeelers()) {
            doing += "   REVERSING: " + (mechanisms.reversingRoller() ? "intake roller  " : "") + (mechanisms.reversingFeelers() ? "feelers" : "");
        }
        telemetry.addData("Now", doing);
        telemetry.addData("Shoot speed", String.format("%.0f ticks per second  (flywheel now %.0f, feeds above %.0f)", shootTps,
                mechanisms.flywheelTps(), ManualMechanisms.feedAboveTps(shootTps)));
        telemetry.addData("Drive", (fieldCentric ? "FIELD-CENTRIC" : "robot-centric") + (slow ? ", SLOW MODE" : ""));
        showOrientation();
        showButtons();
    }

    // Button names come from the settings, so the text stays right if a button is changed.
    private void showButtons() {
        telemetry.addLine("RIGHT TRIGGER (hold) = SHOOT   RIGHT BUMPER (hold) = INTAKE   "
                + RobotCheckText.button(BioBuzzConstants.Manual.SLOW_MODE_BUTTON) + " (hold) = slow drive");
        telemetry.addLine(RobotCheckText.button(BioBuzzConstants.Manual.SPEED_UP_BUTTON) + " / "
                + RobotCheckText.button(BioBuzzConstants.Manual.SPEED_DOWN_BUTTON) + " = shoot speed faster / slower   "
                + RobotCheckText.button(BioBuzzConstants.Manual.SPEED_RESET_BUTTON) + " = normal speed");
        telemetry.addLine(RobotCheckText.button(BioBuzzConstants.Manual.DRIVE_MODE_BUTTON) + " = switch field-centric / robot-centric   "
                + RobotCheckText.button(BioBuzzConstants.Manual.HEADING_RESET_BUTTON) + " (hold) = robot faces forward NOW (zero the heading)");
        telemetry.addLine("Reverse (hold): " + RobotCheckText.button(BioBuzzConstants.Controls.UNJAM_INDEXER_BUTTON)
                + " = indexer   " + RobotCheckText.button(BioBuzzConstants.Controls.UNJAM_SHOOTER_BUTTON)
                + " = shooter wheel   " + RobotCheckText.button(BioBuzzConstants.Controls.REVERSE_INTAKE_BUTTON)
                + " = intake roller   " + RobotCheckText.button(BioBuzzConstants.Controls.REVERSE_FEELERS_BUTTON) + " = feelers");
    }
}
