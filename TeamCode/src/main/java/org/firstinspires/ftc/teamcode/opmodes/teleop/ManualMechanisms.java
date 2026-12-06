package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Button rules for the shooter and intake, shared by both TeleOps. Call {@link #update} every loop; either gamepad can press.
 * The shoot button (each TeleOp passes its own; let go = flywheel brakes), right bumper = intake; jam clearing beats both. Feeder waits for MANUAL_MIN_TPS.
 */
final class ManualMechanisms {
    private final Launcher launcher;
    private final Intake intake;
    // Corner intake servos (continuous rotation: setPower is speed and direction).
    private final CRServo servoLeft;
    private final CRServo servoRight;

    // What the last update() decided, for the Driver Station screen.
    private boolean shooting;
    private boolean feeding;
    private boolean intaking;
    private boolean reversingRoller;
    private boolean reversingFeelers;
    private boolean unjammingIndexer;
    private boolean unjammingShooter;
    // Flywheel speed (ticks/s) read once in the last update(); the screen reuses it.
    private double flywheelTps;

    ManualMechanisms(Launcher launcher, Intake intake, CRServo servoLeft, CRServo servoRight) {
        this.launcher = launcher;
        this.intake = intake;
        this.servoLeft = servoLeft;
        this.servoRight = servoRight;
    }

    /**
     * Reads the buttons and drives the mechanisms. Call once per loop.
     *
     * @param operator gamepad 2 (not connected = presses nothing)
     * @param shootTps flywheel shooting speed, in ticks/s
     * @param shootButton the button that shoots (either gamepad)
     */
    void update(Gamepad driver, Gamepad operator, double shootTps, Button shootButton) {
        boolean shootAsked = held(driver, operator, shootButton);
        // Intake is a button (the right bumper) so the left hand can drive slowly (left stick + left bumper) at the same time.
        boolean intakeAsked = held(driver, operator, Controls.INTAKE_BUTTON);
        // Priority rules (jam beats shoot beats intake) are in ManualRules, where they are unit-tested.
        ManualRules.Decision d = ManualRules.decide(shootAsked, intakeAsked,
                held(driver, operator, Controls.UNJAM_INDEXER_BUTTON),
                held(driver, operator, Controls.UNJAM_SHOOTER_BUTTON),
                held(driver, operator, Controls.REVERSE_INTAKE_BUTTON),
                held(driver, operator, Controls.REVERSE_FEELERS_BUTTON));
        apply(d, shootTps);
    }

    /** Carries out one decision on the flywheel, feeder, roller and corner servos. Package-private for tests. */
    void apply(ManualRules.Decision d, double shootTps) {
        shooting = d.shoot;
        intaking = d.pullingIn();
        reversingRoller = d.rollerDirection < 0;
        reversingFeelers = d.feelerDirection < 0;
        unjammingIndexer = d.reverseIndexer;
        unjammingShooter = d.reverseShooter;
        feeding = false;
        flywheelTps = launcher.velocity();

        if (d.reverseShooter) {
            // Flywheel slowly backward (the launcher forgets any forward speed first).
            launcher.setTargetVelocity(0.0);
            launcher.reverseFlywheel(true);
            if (d.reverseIndexer) {
                launcher.feederReverse();
            } else {
                launcher.feederStop();
            }
        } else {
            launcher.reverseFlywheel(false);
            if (d.reverseIndexer) {
                launcher.setTargetVelocity(0.0);
                launcher.feederReverse();
            } else if (d.shoot) {
                // Spin up and feed together; the feeder runs only while the flywheel is fast enough.
                launcher.setTargetVelocity(shootTps);
                feeding = flywheelTps > feedAboveTps(shootTps);
                launcher.setFeederOn(feeding);
            } else {
                // Nothing asked for: the flywheel brakes to a stop and the feeder stops.
                launcher.setTargetVelocity(0.0);
                launcher.setFeederOn(false);
            }
        }

        // Intake roller: pull in, push out, or off.
        if (d.rollerDirection > 0) {
            intake.startIntake();
        } else if (d.rollerDirection < 0) {
            intake.reverseIntake(BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER);
        } else {
            intake.stopIntake();
        }
        // The corner servos are mirror images, so pull-in has a different sign on each side; push-out is the opposite.
        double feelerPower = d.feelerDirection > 0 ? 1.0
                : (d.feelerDirection < 0 ? -BioBuzzConstants.IntakePower.FEELER_REVERSE_POWER : 0.0);
        // Off is a plain 0.0 (0.0 times a negative power would give -0.0).
        servoLeft.setPower(feelerPower == 0.0 ? 0.0 : feelerPower * BioBuzzConstants.IntakePower.LEFT_SERVO_POWER);
        servoRight.setPower(feelerPower == 0.0 ? 0.0 : feelerPower * BioBuzzConstants.IntakePower.RIGHT_SERVO_POWER);
    }

    /** Flywheel speed (ticks/s) above which the feeder may run when shooting at {@code shootTps}. */
    static double feedAboveTps(double shootTps) {
        return ManualRules.feedThresholdTps(shootTps, BioBuzzConstants.Shooter.MANUAL_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS);
    }

    /**
     * Runs the intake roller and both corner servos inward this loop (the FLOWER assist's wiggle, as in AUTO). Call after
     * {@link #update}; a jam or reverse button the driver holds wins.
     */
    void runIntake() {
        if (reversingRoller || reversingFeelers || unjammingIndexer || unjammingShooter) {
            return;
        }
        intake.startIntake();
        servoLeft.setPower(BioBuzzConstants.IntakePower.LEFT_SERVO_POWER);
        servoRight.setPower(BioBuzzConstants.IntakePower.RIGHT_SERVO_POWER);
        intaking = true;
    }

    /** Stops everything (the flywheel brakes). Call at the end of the OpMode. */
    void stop() {
        launcher.stop();
        intake.stopIntake();
        servoLeft.setPower(0.0);
        servoRight.setPower(0.0);
        clearStatus();
    }

    /** Clears the screen status without touching hardware. Use when something else (auto-shoot) has the mechanisms. */
    void clearStatus() {
        shooting = false;
        feeding = false;
        intaking = false;
        reversingRoller = false;
        reversingFeelers = false;
        unjammingIndexer = false;
        unjammingShooter = false;
    }

    /** True while the shoot trigger is held and nothing with higher priority is active. */
    boolean shooting() {
        return shooting;
    }

    /** True while the feeder is pushing POLLEN into the flywheel. */
    boolean feeding() {
        return feeding;
    }

    /** Flywheel speed from the last update(), in ticks/s. */
    double flywheelTps() {
        return flywheelTps;
    }

    /** True while the intake pulls POLLEN in. */
    boolean intaking() {
        return intaking;
    }

    /** True while the intake roller runs backward. */
    boolean reversingRoller() {
        return reversingRoller;
    }

    /** True while the corner servos (feelers) run backward. */
    boolean reversingFeelers() {
        return reversingFeelers;
    }

    /** True while the indexer (feeder) runs slowly backward. */
    boolean unjammingIndexer() {
        return unjammingIndexer;
    }

    /** True while the flywheel runs backward. */
    boolean unjammingShooter() {
        return unjammingShooter;
    }

    /** True if a jam-clearing button is held on either gamepad (BioBuzzRobot uses it to cancel auto-shoot). */
    static boolean jamButtonHeld(Gamepad driver, Gamepad operator) {
        return held(driver, operator, Controls.UNJAM_INDEXER_BUTTON)
                || held(driver, operator, Controls.UNJAM_SHOOTER_BUTTON);
    }

    private static boolean held(Gamepad driver, Gamepad operator, Button b) {
        return GamepadButtons.pressed(driver, b) || (operator != null && GamepadButtons.pressed(operator, b));
    }
}
