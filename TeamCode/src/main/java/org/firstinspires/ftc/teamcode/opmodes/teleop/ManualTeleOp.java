package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.logic.driving.ImuReadGuard;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;
import org.firstinspires.ftc.teamcode.opmodes.OpModeSetup;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * "Manual TeleOp": the BACKUP TeleOp (the competition one is BioBuzzRobot). The driver aims and shoots by hand; no odometry or camera.
 * All buttons: {@code Controls}.
 */
@TeleOp(name = "Manual TeleOp", group = "3 Backup")
public class ManualTeleOp extends OpMode {
    private MecanumDrive drive;
    private ManualMechanisms mechanisms;
    // Held STOWED from INIT; out while the shovel button is held.
    private Shovel shovel;
    // AUTO left the shovel out in a FLOWER: held out until the shovel button is pressed.
    private boolean autoShovelHold;
    private boolean gateMissing;
    // The whole constants check, and the warnings of the manual controls' own check. This OpMode still runs with either.
    private ConstantsCheck.Report fullReport;
    private List<String> manualWarnings;

    // Flywheel shooting speed (ticks/s).
    private double shootTps = normalShootTps();
    private boolean fieldCentric = BioBuzzConstants.Driving.FIELD_CENTRIC_START;
    private double headingRad;
    private boolean imuOk = true;
    // Keeps the last good heading over failed reads. Too many in a row = IMU LOST: robot-centric until enough good reads.
    private final ImuReadGuard imuGuard = new ImuReadGuard(BioBuzzConstants.Driving.IMU_LOST_AFTER_FAILED_READS,
            BioBuzzConstants.Driving.IMU_BACK_AFTER_GOOD_READS, Math.toRadians(BioBuzzConstants.Driving.IMU_BACK_MAX_JUMP_DEG));
    private boolean fieldCentricBeforeLoss;
    // When the heading reset button was first held (s, NaN = not held), and whether it already fired for this hold.
    private double headingResetHeldSince = Double.NaN;
    private boolean headingResetDone;
    // True once the heading was zeroed this run; the screen warns until then.
    private boolean headingZeroed;
    // One per button and gamepad, so a press counts once.
    private final ButtonPress modeOn1 = new ButtonPress();
    private final ButtonPress fasterOn1 = new ButtonPress();
    private final ButtonPress fasterOn2 = new ButtonPress();
    private final ButtonPress slowerOn1 = new ButtonPress();
    private final ButtonPress slowerOn2 = new ButtonPress();
    private final ButtonPress normalOn1 = new ButtonPress();
    private final ButtonPress normalOn2 = new ButtonPress();

    /** INIT: checks the constants and finds the hardware. */
    @Override
    public void init() {
        ActionLog.start("Manual TeleOp: INIT");
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        if (!manual.ok()) {
            throw new IllegalStateException("The manual-control settings (BioBuzzConstants, Controls) have errors: " + manual.errors);
        }
        manualWarnings = manual.warnings;
        for (String w : manualWarnings) {
            ActionLog.log("manual settings WARNING: " + w);
        }
        fullReport = ConstantsCheck.run();
        // run() repeats the manual checks: they show once, as Manual warnings
        fullReport.errors.removeAll(manualWarnings);
        fullReport.warnings.removeAll(manualWarnings);
        for (String w : fullReport.warnings) {
            ActionLog.log("settings WARNING: " + w);
        }
        OpModeSetup.bulkCaching(hardwareMap);
        Launcher launcher = new Launcher();
        launcher.init(hardwareMap);
        Intake intake = new Intake();
        intake.init(hardwareMap);
        shovel = new Shovel();
        // STOWED and held from INIT on; held OUT if AUTO left it in a FLOWER (stowing there would hit the plate)
        autoShovelHold = PoseStore.shovelLeftOut(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC);
        shovel.init(hardwareMap, autoShovelHold);
        mechanisms = new ManualMechanisms(launcher, intake);
        gateMissing = !launcher.hasGate();
        // Kept local until init() works, so stop() never meets a half-built drive.
        MecanumDrive mecanum = new MecanumDrive();
        mecanum.init(hardwareMap);
        drive = mecanum;
        imuOk = mecanum.imuOk();
        if (!imuOk) {
            fieldCentric = false;          // without the IMU only robot-centric drive can work
        }
        if (!imuOk) {
            DashboardHooks.status("warn", "No IMU: robot-centric only");
        } else if (!manualWarnings.isEmpty()) {
            DashboardHooks.status("warn", manualWarnings.size() + " Manual TeleOp warnings: see DS");
        } else if (!fullReport.errors.isEmpty()) {
            DashboardHooks.status("error", fullReport.errors.size() + " constant errors: see DS");
        } else if (!fullReport.warnings.isEmpty()) {
            DashboardHooks.status("warn", fullReport.warnings.size() + " constant warnings: see DS");
        } else {
            DashboardHooks.status("ok", "Ready");
        }
    }

    /** While waiting for PLAY: shows the checks and the buttons. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();
        if (gateMissing) {
            telemetry.addLine("NO GATE SERVO (port 4)");
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO (port 3)");
        }
        if (autoShovelHold) {
            telemetry.addLine(shovelFromAutoLine());
        }
        if (!manualWarnings.isEmpty()) {
            telemetry.addLine("MANUAL " + ScreenText.settingsLine(manualWarnings.size()));
        }
        String settings = ScreenText.settingsLine(fullReport.warnings.size());
        if (settings != null) {
            telemetry.addLine(settings);
        }
        if (DashboardHooks.linkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        // Before PLAY: hold the heading reset button while the robot faces forward.
        readOrientation();
        handleHeadingReset();
        sendHeading();
        showImuAlerts();
        telemetry.addLine("Ready: press PLAY");
        showHeading();
    }

    /** PLAY: a button already held now does not count as a press until it is let go. */
    @Override
    public void start() {
        ActionLog.start("Manual TeleOp: PLAY");
        modeOn1.pressed(GamepadButtons.pressed(gamepad1, Controls.DRIVE_MODE_BUTTON));
        pressedOnEither(fasterOn1, fasterOn2, Controls.SPEED_UP_BUTTON);
        pressedOnEither(slowerOn1, slowerOn2, Controls.SPEED_DOWN_BUTTON);
        pressedOnEither(normalOn1, normalOn2, Controls.SPEED_RESET_BUTTON);
    }

    /** After PLAY, many times a second: read the sticks and buttons, drive, shoot. */
    @Override
    public void loop() {
        DashboardHooks.loopTick();
        ActionLog.gamepad("gamepad1", gamepad1);
        ActionLog.gamepad("gamepad2", gamepad2);
        boolean slow = pressedAny(Controls.SLOW_MODE_BUTTON);
        double scale = slow ? BioBuzzConstants.Driving.SLOW_MODE_SCALE : 1.0;
        readOrientation();
        handleHeadingReset();
        sendHeading();
        // One buzz = field-centric, two blips = robot-centric.
        if (modeOn1.pressed(GamepadButtons.pressed(gamepad1, Controls.DRIVE_MODE_BUTTON))) {
            if (!imuOk || imuGuard.lost()) {
                gamepad1.rumble(Controls.RUMBLE_FAULT_MS);          // refused: no IMU or IMU lost
            } else {
                fieldCentric = !fieldCentric;
                if (fieldCentric) {
                    gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
                } else {
                    gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
                }
            }
        }
        if (fieldCentric) {
            drive.driveFieldCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, scale, headingRad);
        } else {
            drive.driveRobotCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, scale);
        }

        boolean faster = pressedOnEither(fasterOn1, fasterOn2, Controls.SPEED_UP_BUTTON);
        boolean slower = pressedOnEither(slowerOn1, slowerOn2, Controls.SPEED_DOWN_BUTTON);
        boolean normal = pressedOnEither(normalOn1, normalOn2, Controls.SPEED_RESET_BUTTON);
        if (faster) {
            shootTps = trimmedShootTps(1);
        }
        if (slower) {
            shootTps = trimmedShootTps(-1);
        }
        if (normal) {
            shootTps = normalShootTps();
        }

        // Shovel button held: the shovel is out and the intake runs (jam and reverse buttons still win over the intake).
        boolean shovelOut = pressedAny(Controls.SHOVEL_BUTTON);
        if (autoShovelHold && shovelOut) {
            autoShovelHold = false;            // the driver has it now: it stows when the button is let go
            PoseStore.clearShovelOut();
        }
        shovel.setExtended(shovelOut || autoShovelHold);
        mechanisms.update(gamepad1, gamepad2, shootTps, shovelOut, Controls.MANUAL_SHOOT_BUTTON);

        report(slow);
    }

    /** INIT and PLAY line while the shovel AUTO left in a FLOWER is held out. */
    static String shovelFromAutoLine() {
        return "SHOVEL OUT from AUTO: back out, tap " + Controls.SHOVEL_BUTTON.shortLabel();   // press and let go to stow it
    }

    /** STOP: everything off, the flywheel brakes, the shovel stows (unless AUTO's shovel may still be in a FLOWER). */
    @Override
    public void stop() {
        ActionLog.log("STOP");
        if (shovel != null && !autoShovelHold) {
            shovel.stow();                     // not while AUTO's shovel may still be in the FLOWER
        }
        if (mechanisms != null) {
            mechanisms.stop();
        }
        if (drive != null) {
            drive.drive(0.0, 0.0, 0.0);
        }
    }

    /** Holding the heading reset button (Driving.HEADING_RESET_HOLD_SEC) with the robot facing forward zeroes the heading; two blips. */
    private void handleHeadingReset() {
        if (!imuOk) {
            return;
        }
        if (!GamepadButtons.pressed(gamepad1, Controls.HEADING_RESET_BUTTON)) {
            headingResetHeldSince = Double.NaN;
            headingResetDone = false;
            return;
        }
        double now = getRuntime();
        if (Double.isNaN(headingResetHeldSince)) {
            headingResetHeldSince = now;
        }
        if (!headingResetDone && now - headingResetHeldSince >= BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) {
            drive.resetHeading();
            headingRad = 0.0;
            imuGuard.zeroed();
            headingResetDone = true;
            headingZeroed = true;
            gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
        }
    }

    /** Reads the IMU heading (rad). IMU LOST switches to robot-centric with a long rumble; see {@link ImuReadGuard}. */
    private void readOrientation() {
        double[] o;
        try {
            o = drive.orientationRad();
        } catch (RuntimeException e) {
            o = null;
        }
        boolean wasLost = imuGuard.lost();
        boolean good = imuGuard.read(o == null ? Double.NaN : o[0]);
        headingRad = imuGuard.headingRad();
        if (!good && imuGuard.failures() == 1) {
            DashboardHooks.status("warn", "IMU read failed: heading kept at the last good value");
        }
        if (imuOk && !wasLost && imuGuard.lost()) {
            fieldCentricBeforeLoss = fieldCentric;
            fieldCentric = false;          // a frozen heading would drive the wrong way
            gamepad1.rumble(Controls.RUMBLE_FAULT_MS);
            DashboardHooks.status("warn", "IMU LOST: robot-centric only");
        }
        // IMU back: the mode button works again. Back to field-centric only if it was on and the heading did not jump.
        if (imuOk && imuGuard.justBack()) {
            if (imuGuard.backToFieldCentric(fieldCentricBeforeLoss)) {
                fieldCentric = true;
                gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
                DashboardHooks.status("ok", "IMU back: field-centric again");
            } else if (imuGuard.jumped()) {
                gamepad1.rumble(Controls.RUMBLE_FAULT_MS);
                DashboardHooks.status("warn", "IMU back, heading jumped: zero it");
            } else {
                DashboardHooks.status("ok", "IMU back: field-centric allowed");
            }
        }
    }

    private void sendHeading() {
        if (imuOk) {
            DashboardHooks.heading(headingRad);
        }
    }

    private void showHeading() {
        telemetry.addData("Heading", String.format("%.0f deg", Math.toDegrees(headingRad)));
    }

    private void showImuAlerts() {
        if (!imuOk) {
            telemetry.addLine("IMU FAILED: robot-centric only");
        }
        String zeroWarning = HeadingStatus.warning(imuOk, fieldCentric, headingZeroed,
                Controls.HEADING_RESET_BUTTON, BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC);
        if (zeroWarning != null) {
            for (String line : ScreenText.wrap(zeroWarning)) {
                telemetry.addLine(line);
            }
        }
        if (imuOk && imuGuard.lost()) {
            telemetry.addLine("IMU LOST: robot-centric only");
        } else if (imuOk && imuGuard.jumped()) {
            telemetry.addLine("IMU back: hold " + Controls.HEADING_RESET_BUTTON.shortLabel() + " to zero, then "
                    + Controls.DRIVE_MODE_BUTTON.shortLabel());
        }
    }

    private boolean pressedAny(Button b) {
        return GamepadButtons.pressed(gamepad1, b) || GamepadButtons.pressed(gamepad2, b);
    }

    /** True on a new press of {@code b} on either gamepad. Both edge trackers update every call (plain |, not ||). */
    private boolean pressedOnEither(ButtonPress on1, ButtonPress on2, Button b) {
        return on1.pressed(GamepadButtons.pressed(gamepad1, b)) | on2.pressed(GamepadButtons.pressed(gamepad2, b));
    }

    /** MANUAL_TARGET_TPS (ticks/s), kept between MANUAL_SPEED_MIN_TPS and MANUAL_SPEED_MAX_TPS. */
    private static double normalShootTps() {
        return ManualRules.normalShootSpeed(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS,
                BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS);
    }

    /** The shooting speed one step faster (+1) or slower (-1), kept between the same limits. */
    private double trimmedShootTps(int direction) {
        return ManualRules.trimShootSpeed(shootTps, direction, BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS,
                BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS);
    }

    private void report(boolean slow) {
        String doing;
        if (mechanisms.unjammingIndexer() || mechanisms.unjammingShooter()) {
            doing = "CLEARING A JAM";
        } else if (mechanisms.shooting()) {
            doing = mechanisms.feeding() ? "SHOOTING" : "SPIN UP";
        } else if (mechanisms.intaking()) {
            doing = "INTAKE";
        } else {
            doing = "idle";
        }
        if (mechanisms.reversingRoller()) {
            doing += "  REVERSE";
        }
        if (shovel.extended()) {
            doing += "  SHOVEL OUT";
        }
        if (autoShovelHold) {
            telemetry.addLine(shovelFromAutoLine());
        }
        showImuAlerts();
        telemetry.addData("Now", doing);
        // set speed / flywheel now (ticks/s)
        telemetry.addData("Speed", String.format("%.0f / %.0f tps", shootTps, mechanisms.flywheelTps()));
        telemetry.addData("Drive", (fieldCentric ? "FIELD" : "robot") + (slow ? ", SLOW" : ""));
        showHeading();
    }
}
