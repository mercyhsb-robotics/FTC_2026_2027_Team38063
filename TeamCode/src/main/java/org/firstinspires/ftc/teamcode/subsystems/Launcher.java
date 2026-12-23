package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Arrays;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;

/**
 * Flywheel (closed loop, ticks/s "tps", max near 2800), feeder servo (-1..1) and the gate arm between them (closed at INIT).
 * Fires out the BACK at a fixed angle, so speed sets the distance. It only commands and measures.
 */
public class Launcher {

    private DcMotorEx flywheel;
    private CRServo feeder;
    private double targetTps;          // last commanded speed (0 = off)
    private double feederPower;        // + = toward the flywheel
    private boolean flywheelReversing; // unjamming
    private boolean openLoop;          // plain power mode: how the flywheel stops (BRAKE)
    private Servo gate;                // null = not configured (INIT warns)
    private boolean gateWanted;
    private double gateSent = Double.NaN;
    private final double[] appliedPidf = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};   // P, I, D, F on the hub

    /** Sets everything up and leaves it stopped. */
    public void init(HardwareMap hardwareMap) {
        configure(hardwareMap.get(DcMotorEx.class, HardwareNames.FLYWHEEL),
                hardwareMap.get(CRServo.class, HardwareNames.FEEDER));
        configureGate(hardwareMap.tryGet(Servo.class, HardwareNames.GATE));
    }

    /**
     * Sets up the gate servo (null = no gate) with the goBILDA pulse range (position 0-1 = 300 deg) and CLOSES it: the starting
     * configuration. Public for tests.
     */
    public void configureGate(Servo gateServo) {
        gate = gateServo;
        gateWanted = false;
        gateSent = Double.NaN;
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Gate.PWM_MIN_US, BioBuzzConstants.Gate.PWM_MAX_US));
        }
        applyGate();
    }

    /** The rest of init(); public for tests. */
    public void configure(DcMotorEx flywheelMotor, CRServo feederServo) {
        flywheel = flywheelMotor;
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(BioBuzzConstants.Shooter.FLYWHEEL_BRAKE_ON_STOP
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        Arrays.fill(appliedPidf, Double.NaN);
        applyPidfIfChanged();

        feeder = feederServo;
        // set once; reversing uses the sign of the power
        feeder.setDirection(BioBuzzConstants.Shooter.FEEDER_INVERTED
                ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        feeder.setPower(0.0);
        targetTps = 0.0;
        feederPower = 0.0;
        flywheelReversing = false;
        openLoop = false;
        DashboardHooks.resetAtSpeedWindow();
    }

    // ------------------------------------------------------------------------------------ flywheel

    /**
     * Flywheel speed (tps); 0 or less stops it, BRAKING (a coasting flywheel can throw out a loose POLLEN). Safe every loop:
     * talks to the hub only on a change.
     */
    public void setTargetVelocity(double tps) {
        double wanted = Math.max(0.0, tps);
        if (wanted == targetTps) {
            return;
        }
        targetTps = wanted;
        ActionLog.change("flywheel", wanted > 0.0 ? String.format(java.util.Locale.ROOT, "%.0f tps", wanted) : "stop (brake)");
        if (wanted > 0.0) {
            flywheelReversing = false;
            if (openLoop) {
                flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                openLoop = false;
            }
            flywheel.setVelocity(wanted);
        } else {
            stopFlywheelPower();
        }
    }

    // Power is zeroed before AND after the mode change so no old speed command is applied.
    private void stopFlywheelPower() {
        flywheel.setPower(0.0);
        if (!openLoop) {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            openLoop = true;
        }
        flywheel.setPower(0.0);
    }

    /** Slowly BACKWARD (true) to free a jam, or brake (false). Never while shooting. Safe every loop. */
    public void reverseFlywheel(boolean on) {
        try {
            reverseFlywheelPower(on);
        } finally {
            applyGate();
        }
    }

    private void reverseFlywheelPower(boolean on) {
        if (on) {
            if (!flywheelReversing) {
                // leave speed control: it would fight a plain reverse power
                targetTps = 0.0;
                stopFlywheelPower();
                flywheelReversing = true;
                ActionLog.change("flywheel", "BACKWARD (unjam)");
            }
            flywheel.setPower(-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER);
        } else if (flywheelReversing) {
            flywheel.setPower(0.0);      // plain power mode with zero power: brakes
            flywheelReversing = false;
            ActionLog.change("flywheel", "stop (brake)");
        }
    }

    /** Measured tps (a hub read: once per loop). Also sends PIDF gains changed live. */
    public double velocity() {
        applyPidfIfChanged();
        double v = flywheel.getVelocity();
        DashboardHooks.shooter(targetTps, v, feederPower > 0.0);
        return v;
    }

    private void applyPidfIfChanged() {
        if (!BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF) {
            return;
        }
        double[] wanted = {BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P, BioBuzzConstants.Shooter.FLYWHEEL_PIDF_I,
                BioBuzzConstants.Shooter.FLYWHEEL_PIDF_D, BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F};
        if (Arrays.equals(wanted, appliedPidf)) {     // NaN equals NaN here, so a NaN gain is not re-sent every loop
            return;
        }
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(wanted[0], wanted[1], wanted[2], wanted[3]));
        System.arraycopy(wanted, 0, appliedPidf, 0, wanted.length);
    }

    // -------------------------------------------------------------------------------------- feeder

    /** Feeds toward the flywheel, or stops. Safe every loop. */
    public void setFeederOn(boolean on) {
        setFeederForward(on ? BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER : 0.0);
    }

    /** Feeds if {@code feed}, else creeps forward if {@code creep} (FLOWER collect, gate closed), else stops. */
    public void setFeeder(boolean feed, boolean creep) {
        setFeederForward(feed ? BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER
                : creep ? BioBuzzConstants.Shooter.FEEDER_FLOWER_CREEP_POWER : 0.0);
    }

    private void setFeederForward(double wanted) {
        if (wanted == feederPower) {
            return;
        }
        ActionLog.change("feeder", wanted > 0.0 ? String.format(java.util.Locale.ROOT, "forward %.2f", wanted) : "off");
        feederPower = wanted;
        feeder.setPower(wanted);
        applyGate();          // a jam clear just ended: the gate may close again
    }

    /** Backward, to clear a jam. */
    public void feederReverse() {
        feederPower = -BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER;
        ActionLog.change("feeder", String.format(java.util.Locale.ROOT, "BACKWARD %.2f (unjam)", -feederPower));
        feeder.setPower(feederPower);
        applyGate();
    }

    public void feederStop() {
        feederPower = 0.0;
        ActionLog.change("feeder", "off");
        feeder.setPower(0.0);
        applyGate();
    }

    /** Stops flywheel and feeder and closes the gate. */
    public void stop() {
        gateWanted = false;
        reverseFlywheel(false);
        setTargetVelocity(0.0);
        feederStop();
    }

    // ---------------------------------------------------------------------------------------- gate

    /** Opens or closes the gate arm ({@code BallGate} decides). Safe every loop. */
    public void setGateOpen(boolean open) {
        gateWanted = open;
        applyGate();
    }

    public boolean hasGate() {
        return gate != null;
    }

    /** Open for a shot, or for a jam clear (the POLLEN must pass back through). */
    public boolean gateOpen() {
        return gateWanted || flywheelReversing || feederPower < 0.0;
    }

    // sends only a change (Kinetic may change the angles)
    private void applyGate() {
        ActionLog.change("gate", gateOpen() ? "OPEN" : "closed");
        double wanted = gateOpen() ? BioBuzzConstants.Gate.openPosition() : BioBuzzConstants.Gate.closedPosition();
        if (gate == null || wanted == gateSent) {
            return;
        }
        gateSent = wanted;
        gate.setPosition(wanted);
    }
}
