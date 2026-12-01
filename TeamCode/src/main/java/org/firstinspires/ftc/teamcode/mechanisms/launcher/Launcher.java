package org.firstinspires.ftc.teamcode.mechanisms.launcher;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;

/**
 * The launcher: a flywheel (closed-loop speed in ticks/s, "tps", positive = FORWARD, max near 2800) and a feeder servo (power -1..1).
 * It fires out the BACK. The angle is fixed, so flywheel speed sets the distance ({@code SHOT_TABLE}). It only commands and measures.
 */
public class Launcher {

    // The flywheel motor (DcMotorEx: the SDK motor type with velocity control).
    private DcMotorEx flywheel;
    // The feeder servo. Positive power pushes a POLLEN toward the flywheel (Shooter.FEEDER_INVERTED flips this).
    private CRServo feeder;

    // Last commanded flywheel speed, ticks per second (0 = off). Not the measured speed: see velocity().
    private double targetTps;
    // Last feeder power: positive = toward the flywheel, negative = backward, 0 = stopped.
    private double feederPower;
    private long targetSetAtNanos;
    private boolean flywheelReversing;
    // True while the flywheel motor is in plain power mode (RUN_WITHOUT_ENCODER), how it is stopped: zero power with BRAKE
    // stops it fast. Speed control returns with the next forward speed request.
    private boolean openLoop;

    /** @param telemetry unused; kept so existing callers keep compiling. */
    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        init(hardwareMap);
    }

    /** Finds the flywheel and feeder (names in BioBuzzConstants.Hardware) and sets them up; leaves both stopped. Call once, from init(). */
    public void init(HardwareMap hardwareMap) {
        configure(hardwareMap.get(DcMotorEx.class, BioBuzzConstants.Hardware.FLYWHEEL),
                hardwareMap.get(CRServo.class, BioBuzzConstants.Hardware.FEEDER));
    }

    // The rest of init(). Public so a unit test can pass pretend motors.
    public void configure(DcMotorEx flywheelMotor, CRServo feederServo) {
        flywheel = flywheelMotor;
        // RUN_USING_ENCODER: closed loop, the controller holds the speed we ask for (setVelocity() needs it).
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // What the motor does when told to stop: BRAKE resists turning, FLOAT lets the flywheel coast down.
        flywheel.setZeroPowerBehavior(BioBuzzConstants.Shooter.FLYWHEEL_BRAKE_ON_STOP
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        // PIDF = the motor's speed controller: P reacts to the error, I fixes a steady error, D damps changes,
        // F is the base power a speed needs.
        if (BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF) {
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                    BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P, BioBuzzConstants.Shooter.FLYWHEEL_PIDF_I,
                    BioBuzzConstants.Shooter.FLYWHEEL_PIDF_D, BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F));
        }

        feeder = feederServo;
        // Direction is set ONCE; reversing uses the sign of the power.
        feeder.setDirection(BioBuzzConstants.Shooter.FEEDER_INVERTED
                ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        feeder.setPower(0.0);
        targetTps = 0.0;
        feederPower = 0.0;
        flywheelReversing = false;
        openLoop = false;
        targetSetAtNanos = System.nanoTime();
    }

    // ------------------------------------------------------------------------------------ flywheel

    /**
     * Sets the flywheel speed in ticks/s; zero or less STOPS it. Talks to the hub only when the target changes: safe every loop.
     * Stopping BRAKES the wheel (if {@code Shooter.FLYWHEEL_BRAKE_ON_STOP}): a coasting flywheel can throw out a loose POLLEN.
     */
    public void setTargetVelocity(double tps) {
        double wanted = Math.max(0.0, tps);
        if (wanted == targetTps) {
            return;
        }
        targetTps = wanted;
        targetSetAtNanos = System.nanoTime();
        if (wanted > 0.0) {
            flywheelReversing = false;
            if (openLoop) {
                flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                openLoop = false;
            }
            // Closed loop: hold this many ticks per second.
            flywheel.setVelocity(wanted);
        } else {
            stopFlywheelPower();
        }
    }

    // Zero power in plain power mode: brakes (or floats, if FLYWHEEL_BRAKE_ON_STOP is false). Power is zeroed before AND
    // after the mode change so no old speed command is applied.
    private void stopFlywheelPower() {
        flywheel.setPower(0.0);
        if (!openLoop) {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            openLoop = true;
        }
        flywheel.setPower(0.0);
    }

    /**
     * Runs the flywheel slowly BACKWARD (true) to free a jammed POLLEN, or brakes to a stop (false). Never while shooting.
     * Power is {@code Shooter.FLYWHEEL_UNJAM_POWER}, no speed control. Safe to call every loop.
     */
    public void reverseFlywheel(boolean on) {
        if (on) {
            if (!flywheelReversing) {
                // Forget the forward target and leave speed control: a speed controller would fight a plain reverse power.
                targetTps = 0.0;
                targetSetAtNanos = System.nanoTime();
                stopFlywheelPower();
                flywheelReversing = true;
            }
            flywheel.setPower(-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER);
        } else if (flywheelReversing) {
            flywheel.setPower(0.0);      // plain power mode with zero power: brakes
            flywheelReversing = false;
        }
    }

    /** True while the flywheel is run backward by hand. */
    public boolean flywheelReversing() {
        return flywheelReversing;
    }

    /** Last commanded flywheel speed, ticks per second (0 = stopped). Measured speed: velocity(). */
    public double targetVelocity() {
        return targetTps;
    }

    /** Measured flywheel speed in ticks per second (a hub read: call once per loop). */
    public double velocity() {
        double v = flywheel.getVelocity();
        DashboardHooks.shooter(targetTps, v);       // laptop dashboard graph (no extra hub read)
        return v;
    }

    /** Seconds since the target last changed. */
    public double secondsSinceTargetChange() {
        return (System.nanoTime() - targetSetAtNanos) / 1.0e9;
    }

    // -------------------------------------------------------------------------------------- feeder

    /** Runs the feeder forward at the configured power, or stops it. Safe to call every loop. */
    public void setFeederOn(boolean on) {
        double wanted = on ? BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER : 0.0;
        if (wanted == feederPower) {
            return;
        }
        feederPower = wanted;
        feeder.setPower(wanted);
    }

    /** Runs the feeder forward (pushes a POLLEN into the flywheel) at FEEDER_FORWARD_POWER. */
    public void feederForward() {
        feederPower = BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER;
        feeder.setPower(feederPower);
    }

    /** Runs the feeder backwards to clear a jam. */
    public void feederReverse() {
        feederPower = -BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER;
        feeder.setPower(feederPower);
    }

    /** Stops the feeder. */
    public void feederStop() {
        feederPower = 0.0;
        feeder.setPower(0.0);
    }

    /** True if the feeder has been told to run (either direction). */
    public boolean feederRunning() {
        return feederPower != 0.0;
    }

    // ------------------------------------------------------------------- simple (manual / autonomous) use

    /** Same as {@link #setTargetVelocity}. Despite the name, the unit is TICKS PER SECOND, not rpm (old name kept for existing callers). */
    public void increaseRpm(long rpm) {
        setTargetVelocity(rpm);
    }

    /**
     * Manual launch: true = flywheel at {@code Shooter.MANUAL_TARGET_TPS} and the feeder runs once faster than {@code MANUAL_MIN_TPS};
     * false = both stop. Safe to call every loop.
     */
    public void launch(boolean isLaunch) {
        if (isLaunch) {
            setTargetVelocity(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS);
            setFeederOn(velocity() > BioBuzzConstants.Shooter.MANUAL_MIN_TPS);
        } else {
            setTargetVelocity(0.0);
            setFeederOn(false);
        }
    }

    /**
     * True once the flywheel reaches the LOWER edge of its speed window (target minus AT_SPEED_BELOW_FRAC and AT_SPEED_FLOOR_TPS).
     * Also true after the spin-up timeout (a routine never hangs) and when the target is zero. Unit: ticks/s, despite the name.
     */
    public boolean isAtTargetRpm() {
        if (targetTps <= 0.0) {
            return true;
        }
        double lower = targetTps * (1.0 - BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC)
                - BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
        return velocity() >= lower
                || secondsSinceTargetChange() > BioBuzzConstants.AutoShoot.SPINUP_TIMEOUT_SEC;
    }

    /** Stops the flywheel and the feeder. */
    public void stop() {
        reverseFlywheel(false);
        setTargetVelocity(0.0);
        feederStop();
    }
}
