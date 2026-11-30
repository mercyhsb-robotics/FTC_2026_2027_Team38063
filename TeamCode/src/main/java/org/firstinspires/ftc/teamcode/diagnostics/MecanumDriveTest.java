package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive.MecanumDrive;

/**
 * Mecanum drive test: drives with the sticks using only {@code MecanumDrive} to check all four wheels. Put the robot on blocks first.
 * Gamepad 1: left stick = move (up reads NEGATIVE), right stick = turn. A wheel spins wrong? Fix {@code MecanumDrive.init()} directions.
 */
@TeleOp
public class MecanumDriveTest extends OpMode {
    MecanumDrive mecanumDrive = new MecanumDrive();
    // Raw stick values, -1 to 1. forward = left stick Y (negative = up), strafe = left stick X (positive = right),
    // rotate = right stick X (positive = right, turns clockwise).
    double forward;
    double strafe;
    double rotate;
    // True once init() finished, so stop() never drives a half-built drive.
    private boolean ready;

    // INIT: find and set up the motors.
    @Override
    public void init() {
        mecanumDrive.init(hardwareMap);
        ready = true;
    }

    // Read the sticks, show them, drive.
    @Override
    public void loop() {
        forward = gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;
        telemetry.addData("forward", forward);
        telemetry.addData("strafe", strafe);
        telemetry.addData("rotate", rotate);

        mecanumDrive.drive(forward, strafe, rotate);
    }

    // STOP: all four wheels off.
    @Override
    public void stop() {
        if (ready) {
            mecanumDrive.drive(0.0, 0.0, 0.0);
        }
    }
}
