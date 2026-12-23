package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;

/** The goBILDA RGB indicator light. Optional: if "light" is not in the robot configuration, nothing happens. */
public final class IndicatorLight {
    private final Servo servo;                // null = not configured
    private double sent = Double.NaN;         // write the servo only on change
    private String meaning = "";

    public IndicatorLight(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, HardwareNames.LIGHT);
    }

    public boolean present() {
        return servo != null;
    }

    /** Call every loop so flashing works ({@code nowSec}: s, any clock). */
    public void show(LightPattern pattern, double nowSec) {
        meaning = pattern.meaning;
        ActionLog.change("light", meaning);
        if (servo == null) {
            return;
        }
        double p = pattern.positionAt(nowSec);
        if (p != sent) {
            servo.setPosition(p);
            sent = p;
        }
    }

    public String status() {
        return present() ? meaning : "not in the configuration (add a Servo named \"" + HardwareNames.LIGHT + "\")";
    }
}
