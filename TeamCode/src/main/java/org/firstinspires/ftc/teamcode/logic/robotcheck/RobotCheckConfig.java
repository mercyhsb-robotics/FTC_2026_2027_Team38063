package org.firstinspires.ftc.teamcode.logic.robotcheck;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Every number and button the Robot Check uses, from the config/ settings files (a test can change them).
 * Speeds in ticks/s; a fraction is 0 to 1.
 */
public final class RobotCheckConfig {
    // ---- buttons
    public Button yes = Controls.ROBOT_CHECK_YES_BUTTON;
    public Button no = Controls.ROBOT_CHECK_NO_BUTTON;
    public Button skip = Controls.ROBOT_CHECK_SKIP_BUTTON;
    public Button repeat = Controls.ROBOT_CHECK_REPEAT_BUTTON;
    public Button gamepadFinish = Controls.ROBOT_CHECK_GAMEPAD_FINISH_BUTTON;
    public Button scrollUp = Controls.ROBOT_CHECK_SCROLL_UP_BUTTON;
    public Button scrollDown = Controls.ROBOT_CHECK_SCROLL_DOWN_BUTTON;
    public Button[] gamepadButtons = Controls.GAMEPAD_BUTTONS_TO_CHECK.clone();
    public double lockoutSec = DiagnosticsSettings.RobotCheck.BUTTON_LOCKOUT_SEC;

    // ---- safety: no power may exceed this (0-1)
    public double powerLimit = DiagnosticsSettings.RobotCheck.POWER_LIMIT;

    // ---- battery (V)
    public double batteryPassVolts = DiagnosticsSettings.RobotCheck.BATTERY_PASS_VOLTS;
    public double batteryFailVolts = DiagnosticsSettings.RobotCheck.BATTERY_FAIL_VOLTS;

    // ---- drive wheels
    public double drivePower = DiagnosticsSettings.RobotCheck.DRIVE_TEST_POWER;
    public double driveSec = DiagnosticsSettings.RobotCheck.DRIVE_TEST_SEC;

    // ---- wheel and roller encoders (ticks/s, s)
    public double encoderSilentTps = DiagnosticsSettings.RobotCheck.ENCODER_SILENT_TPS;
    public double encoderCheckAfterSec = DiagnosticsSettings.RobotCheck.ENCODER_CHECK_AFTER_SEC;

    // ---- Pinpoint (in, deg)
    public double pushDistanceIn = DiagnosticsSettings.RobotCheck.PINPOINT_PUSH_DISTANCE_IN;
    public double pushToleranceIn = DiagnosticsSettings.RobotCheck.PINPOINT_PUSH_TOLERANCE_IN;
    public double pushSidewaysMaxIn = DiagnosticsSettings.RobotCheck.PINPOINT_PUSH_SIDEWAYS_MAX_IN;
    public double noMovementIn = DiagnosticsSettings.RobotCheck.PINPOINT_NO_MOVEMENT_IN;
    public double turnDeg = DiagnosticsSettings.RobotCheck.PINPOINT_TURN_DEG;
    public double turnToleranceDeg = DiagnosticsSettings.RobotCheck.PINPOINT_TURN_TOLERANCE_DEG;
    public double noTurnDeg = DiagnosticsSettings.RobotCheck.PINPOINT_NO_TURN_DEG;
    public double turnDriftWarnIn = DiagnosticsSettings.RobotCheck.PINPOINT_TURN_DRIFT_WARN_IN;

    // ---- intake roller
    public double intakeMotorPower = DiagnosticsSettings.RobotCheck.INTAKE_MOTOR_POWER;
    public double intakeSec = DiagnosticsSettings.RobotCheck.INTAKE_RUN_SEC;

    // ---- flywheel (ticks/s; fractions of the target)
    public double flywheelTargetTps = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
    public double flywheelTimeoutSec = AutoAimSettings.AutoShoot.SPINUP_TIMEOUT_SEC;
    public double flywheelNotTurningTps = DiagnosticsSettings.RobotCheck.FLYWHEEL_NOT_TURNING_TPS;
    public double atSpeedBelowFrac = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;
    public double atSpeedAboveFrac = BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC;
    public double atSpeedFloorTps = BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
    public double atSpeedRiseSec = BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC;
    public double atSpeedFallSec = BioBuzzConstants.Shooter.AT_SPEED_FALL_SEC;

    // ---- feeder
    public double feederPower = DiagnosticsSettings.RobotCheck.FEEDER_TEST_POWER;
    public double feederForwardSec = DiagnosticsSettings.RobotCheck.FEEDER_FORWARD_SEC;
    public double feederReverseSec = DiagnosticsSettings.RobotCheck.FEEDER_REVERSE_SEC;
    public boolean feederInverted = BioBuzzConstants.Shooter.FEEDER_INVERTED;

    // ---- gate arm (s; deg up from straight left)
    public double gateOpenSec = Math.max(0.0, BioBuzzConstants.Gate.OPEN_SEC);
    public double gateHoldSec = DiagnosticsSettings.RobotCheck.GATE_OPEN_HOLD_SEC;
    public double gateClosedSec = DiagnosticsSettings.RobotCheck.GATE_CLOSED_SEC;
    public double gateOpenAboveLeftDeg = BioBuzzConstants.Gate.openAboveLeftDeg();
    public double gateClosedAboveLeftDeg = BioBuzzConstants.Gate.closedAboveLeftDeg();

    // ---- shovel (s; deg from the hard stop)
    public double shovelExtendSec = Math.max(0.0, BioBuzzConstants.Shovel.extendSec());
    public double shovelHoldSec = DiagnosticsSettings.RobotCheck.SHOVEL_HOLD_SEC;
    public double shovelStowedSec = DiagnosticsSettings.RobotCheck.SHOVEL_STOWED_SEC;
    public double shovelExtendedDeg = BioBuzzConstants.Shovel.EXTENDED_DEG;

    // ---- Limelight
    public double limelightCheckSec = DiagnosticsSettings.RobotCheck.LIMELIGHT_CHECK_SEC;
    public int limelightMinNewFrames = DiagnosticsSettings.RobotCheck.LIMELIGHT_MIN_NEW_FRAMES;
    public double limelightTagTimeoutSec = DiagnosticsSettings.RobotCheck.LIMELIGHT_TAG_TIMEOUT_SEC;
    public int pipelineIndex = HardwareNames.PIPELINE_INDEX;
    public int tagIdMin = DiagnosticsSettings.RobotCheck.HIVE_TAG_ID_MIN;
    public int tagIdMax = DiagnosticsSettings.RobotCheck.HIVE_TAG_ID_MAX;

    // ---- gamepad and summary
    public double gamepadTimeoutSec = DiagnosticsSettings.RobotCheck.GAMEPAD_TIMEOUT_SEC;
    public int summaryLinesPerPage = DiagnosticsSettings.RobotCheck.SUMMARY_LINES_PER_PAGE;

    /** The values from the config/ settings files, read now. */
    public static RobotCheckConfig fromConstants() {
        return new RobotCheckConfig();
    }

    /** One message per value that cannot work (empty = fine); the OpMode then refuses to run the check. */
    public List<String> problems() {
        List<String> p = new ArrayList<String>();
        if (yes == null || no == null || skip == null || repeat == null || gamepadFinish == null
                || scrollUp == null || scrollDown == null || gamepadButtons == null) {
            p.add("RobotCheck: a button is missing in Controls (the ROBOT_CHECK_ buttons).");
            return p;
        }
        Set<Button> answers = EnumSet.noneOf(Button.class);
        answers.add(yes);
        answers.add(no);
        answers.add(skip);
        answers.add(repeat);
        if (answers.size() != 4) {
            p.add("RobotCheck: YES_BUTTON, NO_BUTTON, SKIP_BUTTON and REPEAT_BUTTON must be four different buttons.");
        }
        if (answers.contains(gamepadFinish)) {
            p.add("RobotCheck: GAMEPAD_FINISH_BUTTON must not be the same as the yes / no / skip / repeat buttons.");
        }
        if (scrollUp == scrollDown) {
            p.add("RobotCheck: SCROLL_UP_BUTTON and SCROLL_DOWN_BUTTON must be different buttons.");
        }
        if (gamepadButtons.length == 0) {
            p.add("RobotCheck: GAMEPAD_BUTTONS_TO_CHECK is empty.");
        }
        for (Button b : gamepadButtons) {
            if (b == gamepadFinish) {
                p.add("RobotCheck: GAMEPAD_FINISH_BUTTON is also in GAMEPAD_BUTTONS_TO_CHECK, so the step could never ask for it.");
            }
        }
        if (lockoutSec < 0) {
            p.add("RobotCheck: BUTTON_LOCKOUT_SEC cannot be negative.");
        }
        if (powerLimit <= 0 || powerLimit > 1.0) {
            p.add("RobotCheck: POWER_LIMIT must be above 0 and at most 1.");
        }
        double[] powers = {drivePower, intakeMotorPower, feederPower};
        for (double power : powers) {
            if (power <= 0 || power > powerLimit) {
                p.add("RobotCheck: every test power (DRIVE_TEST_POWER, INTAKE_MOTOR_POWER, FEEDER_TEST_POWER)"
                        + " must be above 0 and not above POWER_LIMIT.");
                break;
            }
        }
        if (driveSec <= 0 || intakeSec <= 0 || feederForwardSec <= 0 || feederReverseSec <= 0
                || gateHoldSec <= 0 || gateClosedSec <= 0 || shovelHoldSec <= 0 || shovelStowedSec <= 0 || limelightCheckSec <= 0 || limelightTagTimeoutSec <= 0 || flywheelTimeoutSec <= 0
                || gamepadTimeoutSec <= 0) {
            p.add("RobotCheck: every time (seconds) must be above 0.");
        }
        if (!(encoderSilentTps > 0) || !(encoderCheckAfterSec >= 0) || encoderCheckAfterSec >= driveSec
                || encoderCheckAfterSec >= intakeSec) {
            p.add("RobotCheck: ENCODER_SILENT_TPS must be above 0, and ENCODER_CHECK_AFTER_SEC at least 0 and below DRIVE_TEST_SEC"
                    + " and INTAKE_RUN_SEC.");
        }
        if (batteryPassVolts <= 0 || batteryFailVolts <= 0 || batteryFailVolts >= batteryPassVolts) {
            p.add("RobotCheck: BATTERY_FAIL_VOLTS must be above 0 and below BATTERY_PASS_VOLTS.");
        }
        if (pushDistanceIn <= 0 || pushToleranceIn <= 0 || pushToleranceIn >= pushDistanceIn
                || pushSidewaysMaxIn <= 0 || noMovementIn <= 0 || noMovementIn >= pushDistanceIn - pushToleranceIn) {
            p.add("RobotCheck: the PINPOINT_PUSH_* and PINPOINT_NO_MOVEMENT_IN distances must be positive, the tolerance"
                    + " smaller than the push, and the 'nothing moved' distance smaller than the smallest good push.");
        }
        if (turnDeg <= 0 || turnToleranceDeg <= 0 || turnToleranceDeg >= turnDeg
                || noTurnDeg <= 0 || noTurnDeg >= turnDeg - turnToleranceDeg || turnDriftWarnIn <= 0) {
            p.add("RobotCheck: the PINPOINT_TURN_* angles and distances must be positive, the tolerance smaller than the"
                    + " turn, and the 'no turn' angle smaller than the smallest good turn.");
        }
        if (flywheelTargetTps <= 0 || flywheelNotTurningTps <= 0 || flywheelNotTurningTps >= flywheelTargetTps) {
            p.add("RobotCheck: the flywheel target must be above 0 and above FLYWHEEL_NOT_TURNING_TPS.");
        }
        if (limelightMinNewFrames < 1) {
            p.add("RobotCheck: LIMELIGHT_MIN_NEW_FRAMES must be at least 1.");
        }
        if (tagIdMin > tagIdMax) {
            p.add("RobotCheck: HIVE_TAG_ID_MIN must not be above HIVE_TAG_ID_MAX.");
        }
        if (summaryLinesPerPage < 4) {
            p.add("RobotCheck: SUMMARY_LINES_PER_PAGE must be at least 4.");
        }
        return p;
    }
}
