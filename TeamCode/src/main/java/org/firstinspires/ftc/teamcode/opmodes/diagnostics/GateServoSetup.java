package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import java.util.ArrayList;
import java.util.Collection;
import java.util.List;
import java.util.Locale;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Blinker;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;

/**
 * Checks the gate arm (servo "gate", hub port 4). No motors move. INIT closes it. A = open / close, Y = middle (straight up).
 * If CLOSED leans RIGHT, flip Gate.LEFT_IS_LOWER_POSITION. To time Gate.OPEN_SEC, film the hub light (GREEN = OPEN sent, RED =
 * CLOSED sent) and the arm in slow motion; B = 3 swings for the video.
 */
@TeleOp(name = "Gate Servo Setup", group = "4 Setup")
public class GateServoSetup extends OpMode {
    private static final int GREEN = 0xFF00FF00;
    private static final int RED = 0xFFFF0000;
    private static final int BLUE = 0xFF0000FF;
    private static final int SWINGS = 3;
    private static final double SWING_STEP_SEC = 1.0;

    private Servo gate;
    private final List<LynxModule> hubs = new ArrayList<>();
    private final List<Collection<Blinker.Step>> hubPatterns = new ArrayList<>();
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress yPress = new ButtonPress();
    private final ButtonPress bPress = new ButtonPress();
    private final ElapsedTime swingTimer = new ElapsedTime();
    // "CLOSED", "OPEN" or "MIDDLE"
    private String where = "CLOSED";
    private String lightShown = "";
    private int swingCommandsLeft;

    @Override
    public void init() {
        gate = hardwareMap.tryGet(Servo.class, HardwareNames.GATE);
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Gate.PWM_MIN_US, BioBuzzConstants.Gate.PWM_MAX_US));
        }
        // keep the hub light's pattern for stop()
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.isParent()) {
                hubs.add(hub);
                hubPatterns.add(hub.getPattern());
            }
        }
        send();
    }

    @Override
    public void loop() {
        if (aPress.pressed(gamepad1.a)) {
            swingCommandsLeft = 0;
            where = where.equals("OPEN") ? "CLOSED" : "OPEN";
        }
        if (yPress.pressed(gamepad1.y)) {
            swingCommandsLeft = 0;
            where = "MIDDLE";
        }
        if (bPress.pressed(gamepad1.b)) {
            where = "CLOSED";
            swingCommandsLeft = 2 * SWINGS;
            swingTimer.reset();
        }
        if (swingCommandsLeft > 0 && swingTimer.seconds() >= SWING_STEP_SEC) {
            where = where.equals("OPEN") ? "CLOSED" : "OPEN";
            swingCommandsLeft--;
            swingTimer.reset();
        }
        send();
    }

    @Override
    public void stop() {
        for (int i = 0; i < hubs.size(); i++) {
            try {
                hubs.get(i).setPattern(hubPatterns.get(i));
            } catch (RuntimeException ignored) {
                // the light is only a timing aid
            }
        }
    }

    // every loop, so a Kinetic change shows at once
    private void send() {
        double p = where.equals("OPEN") ? BioBuzzConstants.Gate.openPosition()
                : where.equals("MIDDLE") ? BioBuzzConstants.Gate.positionFromMiddle(0.0) : BioBuzzConstants.Gate.closedPosition();
        if (gate == null) {
            telemetry.addLine("NO SERVO \"" + HardwareNames.GATE + "\" (port 4)");
        } else {
            gate.setPosition(p);
        }
        // same loop as the command; only on a change (each write is a hub message)
        if (!where.equals(lightShown)) {
            int color = where.equals("OPEN") ? GREEN : where.equals("MIDDLE") ? BLUE : RED;
            for (LynxModule hub : hubs) {
                try {
                    hub.setConstant(color);
                } catch (RuntimeException ignored) {
                    // the light is only a timing aid
                }
            }
            lightShown = where;
        }
        telemetry.addData("Arm", String.format(Locale.US, "%s  pos %.3f", where, p));
        telemetry.addLine("Want closed " + num(BioBuzzConstants.Gate.closedAboveLeftDeg()) + ", open "
                + num(BioBuzzConstants.Gate.openAboveLeftDeg()) + " deg above left");
        telemetry.addLine("A open/close  Y middle  B swing video");
        telemetry.addLine("Light: GREEN open, RED closed");
        if (swingCommandsLeft > 0) {
            telemetry.addData("Swinging", "%d commands left", swingCommandsLeft);
        }
    }

    private static String num(double v) {
        return String.format(Locale.US, "%.0f", v);
    }
}
