package org.firstinspires.ftc.teamcode.opmodes.teleop;

import java.util.function.DoubleSupplier;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Button rules for the shooter and intake, shared by both TeleOps (each passes its own shoot button). Either gamepad can press.
 * Jam clearing beats shooting beats intake. The gate opens early once the robot stands still, or at speed without a speed reading; the
 * feeder waits until the gate is fully open and the flywheel is fast enough. Letting go closes the gate and brakes the flywheel.
 */
final class ManualMechanisms {
    private final Launcher launcher;
    private final Intake intake;
    private final BallGate gate;
    private final DoubleSupplier clockSec;     // for the gate

    // What the last update() decided, for the Driver Station screen.
    private boolean shooting;
    private boolean feeding;
    private boolean flowerCreep;               // the shovel collects: the feeder creeps forward while the intake pulls in
    private boolean intaking;
    private boolean reversingRoller;
    private boolean unjammingIndexer;
    private boolean unjammingShooter;
    private double flywheelTps;                // ticks/s, read once per update()
    private double idleTps;                    // BioBuzzRobot's pre-spin speed (ticks/s); 0 = the flywheel brakes

    ManualMechanisms(Launcher launcher, Intake intake) {
        this(launcher, intake, new BallGate(), () -> System.nanoTime() / 1e9);
    }

    /** For tests: a gate with its own opening time and a pretend clock (s). */
    ManualMechanisms(Launcher launcher, Intake intake, BallGate gate, DoubleSupplier clockSec) {
        this.gate = gate;
        this.clockSec = clockSec;
        this.launcher = launcher;
        this.intake = intake;
    }

    /** {@link #update} without odometry: the gate opens only at speed. */
    void update(Gamepad driver, Gamepad operator, double shootTps, boolean shovelIntake, Button shootButton) {
        update(driver, operator, shootTps, Double.NaN, Double.NaN, false, shovelIntake, shootButton);
    }

    /**
     * Reads the buttons and drives the mechanisms, once per loop.
     *
     * @param operator       gamepad 2 (null = not connected)
     * @param shootTps       flywheel shooting speed (ticks/s)
     * @param speedInPerSec  measured now, for the gate (in/s, turnDegPerSec in deg/s; NaN = unknown)
     * @param driveCommanded the sticks or an assist drive the robot
     * @param shovelIntake   the shovel is out to collect: the intake runs as if its button were held
     */
    void update(Gamepad driver, Gamepad operator, double shootTps, double speedInPerSec, double turnDegPerSec, boolean driveCommanded,
                boolean shovelIntake, Button shootButton) {
        boolean shootAsked = held(driver, operator, shootButton);
        boolean intakeAsked = held(driver, operator, Controls.INTAKE_BUTTON) || shovelIntake;
        flowerCreep = shovelIntake;
        ManualRules.Decision d = ManualRules.decide(shootAsked, intakeAsked,
                held(driver, operator, Controls.UNJAM_INDEXER_BUTTON),
                held(driver, operator, Controls.UNJAM_SHOOTER_BUTTON),
                held(driver, operator, Controls.REVERSE_INTAKE_BUTTON));
        apply(d, shootTps, speedInPerSec, turnDegPerSec, driveCommanded);
    }

    /** Carries out one decision; the parameters are {@link #update}'s. Package-private for tests. */
    void apply(ManualRules.Decision d, double shootTps, double speedInPerSec, double turnDegPerSec, boolean driveCommanded) {
        shooting = d.shoot;
        intaking = d.pullingIn();
        reversingRoller = d.rollerDirection < 0;
        unjammingIndexer = d.reverseIndexer;
        unjammingShooter = d.reverseShooter;
        feeding = false;
        flywheelTps = launcher.velocity();
        double now = clockSec.getAsDouble();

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
                launcher.setTargetVelocity(shootTps);
                boolean fastEnough = flywheelTps > feedAboveTps(shootTps);
                gate.update(now, true, fastEnough, speedInPerSec, turnDegPerSec, driveCommanded);
                feeding = fastEnough && gate.fullyOpen();
                if (feeding) {
                    gate.feederRan();
                }
                launcher.setGateOpen(gate.commandedOpen());
                launcher.setFeederOn(feeding);
            } else {
                launcher.setTargetVelocity(idleTps);
                // the creep keeps POLLEN from sticking on the feeder
                launcher.setFeeder(false, flowerCreep && d.rollerDirection > 0);
            }
        }

        if (!d.shoot || d.reverseShooter || d.reverseIndexer) {
            // the launcher still opens the gate while a jam is cleared
            gate.update(now, false, false);
            launcher.setGateOpen(false);
        }

        if (d.rollerDirection > 0) {
            intake.startIntake();
        } else if (d.rollerDirection < 0) {
            intake.reverseIntake(BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER);
        } else {
            intake.stopIntake();
        }
    }

    /** Pre-spin: the flywheel speed (ticks/s) while no button asks for it; 0 = it brakes. Set before {@link #update}. */
    void setIdleSpeed(double tps) {
        idleTps = tps;
    }

    /** Flywheel speed (ticks/s) above which the feeder may run when shooting at {@code shootTps}. */
    static double feedAboveTps(double shootTps) {
        return ManualRules.feedThresholdTps(shootTps, BioBuzzConstants.Shooter.MANUAL_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS);
    }

    /** True while the gate arm is told to be open for shooting. */
    boolean gateOpen() {
        return gate.commandedOpen();
    }

    /** Stops everything (the flywheel brakes, the gate closes). Call at the end of the OpMode. */
    void stop() {
        gate.close();
        launcher.stop();
        intake.stopIntake();
        clearStatus();
    }

    /** Auto-score has the mechanisms: clears the status without touching hardware. The gate starts over at the next hand shot. */
    void clearStatus() {
        gate.update(clockSec.getAsDouble(), false, false);
        shooting = false;
        feeding = false;
        intaking = false;
        reversingRoller = false;
        unjammingIndexer = false;
        unjammingShooter = false;
    }

    boolean shooting() {
        return shooting;
    }

    boolean feeding() {
        return feeding;
    }

    double flywheelTps() {
        return flywheelTps;
    }

    boolean intaking() {
        return intaking;
    }

    boolean reversingRoller() {
        return reversingRoller;
    }

    boolean unjammingIndexer() {
        return unjammingIndexer;
    }

    boolean unjammingShooter() {
        return unjammingShooter;
    }

    /** True if a jam-clearing button is held on either gamepad. */
    static boolean jamButtonHeld(Gamepad driver, Gamepad operator) {
        return held(driver, operator, Controls.UNJAM_INDEXER_BUTTON)
                || held(driver, operator, Controls.UNJAM_SHOOTER_BUTTON);
    }

    /** True if {@code b} is held on the driver's gamepad or the operator's (null = not connected). */
    static boolean held(Gamepad driver, Gamepad operator, Button b) {
        return GamepadButtons.pressed(driver, b) || (operator != null && GamepadButtons.pressed(operator, b));
    }
}
