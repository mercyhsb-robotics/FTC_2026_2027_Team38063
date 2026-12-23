package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;

/**
 * The FLOWER shovel servo. STOWED (just off its hard stop) from INIT, EXTENDED forward and down while asked. It always HOLDS:
 * pulses are never switched off here, and putting it out switches them back on. Missing servo: nothing happens.
 */
public class Shovel {
    private Servo servo;                // null = not configured
    private boolean extended;
    private boolean lifted;             // a jog at the FLOWER's back wall
    private double sent = Double.NaN;   // last position sent

    /** Holds it STOWED. */
    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, false);
    }

    /** {@code startOut} = AUTO left it out in a FLOWER: hold it EXTENDED, never swing it up. */
    public void init(HardwareMap hardwareMap, boolean startOut) {
        configure(hardwareMap.tryGet(Servo.class, HardwareNames.SHOVEL), startOut);
    }

    /**
     * Sets up the servo (null = no shovel) with the goBILDA pulse range (position 0-1 = 300 deg) and sends STOWED. Public for tests.
     */
    public void configure(Servo shovelServo) {
        configure(shovelServo, false);
    }

    public void configure(Servo shovelServo, boolean startOut) {
        servo = shovelServo;
        extended = startOut;
        lifted = false;
        sent = Double.NaN;
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Shovel.PWM_MIN_US, BioBuzzConstants.Shovel.PWM_MAX_US));
        }
        if (startOut) {
            enablePwm();
        }
        apply();
    }

    /** Out or stowed. Call every loop: angles may change live, and only a change is sent. */
    public void setExtended(boolean out) {
        setExtended(out, false);
    }

    /** {@code lift} = out but lifted Shovel.jogDeg() (a jog at the FLOWER's back wall). */
    public void setExtended(boolean out, boolean lift) {
        if (out && !extended) {
            enablePwm();
        }
        extended = out;
        lifted = out && lift;
        ActionLog.change("shovel", !out ? "STOWED" : lifted ? "OUT, lifted (jog)" : "OUT");
        apply();
    }

    public void stow() {
        setExtended(false);
    }

    public boolean extended() {
        return extended;
    }

    public boolean present() {
        return servo != null;
    }

    /** The position (0-1) asked for now. */
    public double position() {
        if (!extended) {
            return BioBuzzConstants.Shovel.stowedPosition();
        }
        return lifted ? BioBuzzConstants.Shovel.jogPosition() : BioBuzzConstants.Shovel.extendedPosition();
    }

    private void apply() {
        double wanted = position();
        if (servo == null || wanted == sent) {
            return;
        }
        sent = wanted;
        servo.setPosition(wanted);
    }

    private void enablePwm() {
        if (!(servo instanceof PwmControl)) {
            return;
        }
        PwmControl pwm = (PwmControl) servo;
        if (!pwm.isPwmEnabled()) {
            pwm.setPwmEnable();
            sent = Double.NaN;
        }
    }
}
