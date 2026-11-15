package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * "Pinpoint Live": shows what the two odometry pods and the Pinpoint are really measuring, with the robot's motors OFF. It is the quick way
 * to find out why the Pedro tuners or tests drive the robot much farther than they say (for example "48 in" that is really 72 in).
 *
 * <p><b>How to use it.</b> Pick TeleOp, group "1 Start here", "Pinpoint Live". Press INIT, wait for "Pinpoint READY", then PLAY. The counts start at
 * zero when you press PLAY. Push the robot STRAIGHT FORWARD by hand exactly {@code PinpointLive.PUSH_DISTANCE_IN} (48 in) along a tape measure, stop, and
 * read the screen. Do the same sideways (to the left) for the other pod. The motors are never used.
 *
 * <p><b>What the screen means.</b>
 * <ul>
 *   <li><b>Status.</b> READY is good. FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED or FAULT_NO_PODS_DETECTED mean the Pinpoint cannot
 *       see a pod: check that each pod's encoder cable is plugged into the Pinpoint (the X port is the forward pod, the Y port the sideways pod).
 *       The tuners cannot work until this is READY.</li>
 *   <li><b>Raw ticks.</b> The number of encoder counts each pod has made since PLAY. If they stay at 0 while you push, the pod is not counting
 *       (cable or port). A pod that counts up for one direction and down for the other direction is normal: the sign is what the pod
 *       direction setting (FORWARD / REVERSED) fixes.</li>
 *   <li><b>The two distances.</b> The ticks turned into inches for each kind of goBILDA pod. The kind that shows the distance you really pushed
 *       is the kind you have. Set it in {@code pedro/Constants.java} ({@code podType}). If neither matches, the line "ticks per inch" is the
 *       number for the tuner's Custom pod option.</li>
 * </ul>
 *
 * <p>Words: a <b>tick</b> is one count of an encoder; <b>odometry pods</b> are the two small wheels on springs that roll on the floor; the
 * <b>Pinpoint</b> is the goBILDA board the pods plug into.
 */
@TeleOp(name = "Pinpoint Live", group = "1 Start here")
public class PinpointLive extends OpMode {
    private GoBildaPinpointDriver pinpoint;
    // The pod counts when PLAY was pressed, so each push starts from zero.
    private int zeroX;
    private int zeroY;

    @Override
    public void init() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, BioBuzzConstants.Hardware.PINPOINT);
        telemetry.addLine("Pinpoint Live: motors stay OFF. Wait for READY, press PLAY, then push the robot by hand.");
    }

    @Override
    public void init_loop() {
        pinpoint.update();
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addLine("Wait for READY (a fault means a pod cable is not plugged in), then press PLAY.");
    }

    @Override
    public void start() {
        pinpoint.update();
        zeroX = pinpoint.getEncoderX();
        zeroY = pinpoint.getEncoderY();
    }

    @Override
    public void loop() {
        pinpoint.update();
        int forwardTicks = pinpoint.getEncoderX() - zeroX;
        int sidewaysTicks = pinpoint.getEncoderY() - zeroY;
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.addData("Forward pod (X port) ticks", forwardTicks);
        telemetry.addData("Sideways pod (Y port) ticks", sidewaysTicks);
        telemetry.addData("Forward pod in inches if 4-bar pods", inches(forwardTicks, BioBuzzConstants.PinpointLive.FOUR_BAR_TICKS_PER_MM));
        telemetry.addData("Forward pod in inches if swingarm pods", inches(forwardTicks, BioBuzzConstants.PinpointLive.SWINGARM_TICKS_PER_MM));
        telemetry.addData("Sideways pod in inches if 4-bar pods", inches(sidewaysTicks, BioBuzzConstants.PinpointLive.FOUR_BAR_TICKS_PER_MM));
        telemetry.addData("Sideways pod in inches if swingarm pods", inches(sidewaysTicks, BioBuzzConstants.PinpointLive.SWINGARM_TICKS_PER_MM));
        double pushIn = BioBuzzConstants.PinpointLive.PUSH_DISTANCE_IN;
        telemetry.addData("Ticks per inch if you pushed " + pushIn + " in (forward / sideways)",
                String.format("%.2f / %.2f", Math.abs(forwardTicks) / pushIn, Math.abs(sidewaysTicks) / pushIn));
        telemetry.addData("Heading (degrees, left = more)", String.format("%.1f", pinpoint.getHeading(AngleUnit.DEGREES)));
        telemetry.addLine("Push the robot straight forward " + pushIn + " in by the tape, then read the inches above: the pod kind that shows " + pushIn + " is yours.");
    }

    // The ticks of one pod turned into inches with a pod kind's ticks per millimetre.
    private static double inches(int ticks, double ticksPerMm) {
        return DistanceUnit.MM.toInches(ticks / ticksPerMm);
    }
}
