package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import java.util.Locale;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;

/**
 * Checks the gate arm (servo "gate", Control Hub servo port 4). No motors move. INIT closes it (arm 20 deg up from straight LEFT).
 * After PLAY: A = open / close (open = 60 deg up from straight left), Y = middle (arm straight up). If CLOSED leans RIGHT, flip Gate.LEFT_IS_LOWER_POSITION.
 */
@TeleOp(name = "Gate Servo Setup", group = "AutoShoot")
public class GateServoSetup extends OpMode {
    private Servo gate;
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress yPress = new ButtonPress();
    // What the arm is sent to: "CLOSED", "OPEN" or "MIDDLE".
    private String where = "CLOSED";

    @Override
    public void init() {
        gate = hardwareMap.tryGet(Servo.class, HardwareNames.GATE);
        if (gate instanceof PwmControl) {
            // goBILDA range: position 0-1 = the servo's whole 300 deg.
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Gate.PWM_MIN_US, BioBuzzConstants.Gate.PWM_MAX_US));
        }
        send();
    }

    @Override
    public void loop() {
        if (aPress.pressed(gamepad1.a)) {
            where = where.equals("OPEN") ? "CLOSED" : "OPEN";
        }
        if (yPress.pressed(gamepad1.y)) {
            where = "MIDDLE";
        }
        send();
    }

    // Sends the chosen position (every loop, so a Kinetic change shows at once) and shows it.
    private void send() {
        double p = where.equals("OPEN") ? BioBuzzConstants.Gate.openPosition()
                : where.equals("MIDDLE") ? BioBuzzConstants.Gate.positionFromMiddle(0.0) : BioBuzzConstants.Gate.closedPosition();
        if (gate == null) {
            telemetry.addLine("NO GATE SERVO: add a \"Servo\" named \"" + HardwareNames.GATE + "\" on Control Hub servo port 4.");
        } else {
            gate.setPosition(p);
        }
        telemetry.addData("Arm", String.format(Locale.US, "%s  (servo position %.3f)", where, p));
        telemetry.addLine("Should be: CLOSED = " + num(BioBuzzConstants.Gate.closedAboveLeftDeg())
                + " deg up from straight left, OPEN = " + num(BioBuzzConstants.Gate.openAboveLeftDeg()) + " deg up from straight left, MIDDLE = straight up (front).");
        telemetry.addLine("A = open / close, Y = middle. CLOSED leans RIGHT? Flip Gate.LEFT_IS_LOWER_POSITION (Kinetic, live).");
    }

    private static String num(double v) {
        return String.format(Locale.US, "%.0f", v);
    }
}
