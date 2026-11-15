package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;

/**
 * Intake test: spins the front roller alone to check that it pulls POLLEN (the balls) in. PLAY starts it, STOP ends it.
 * If it pushes POLLEN away, reverse the motor direction. If nothing turns, check Hardware.INTAKE_MOTOR in the robot configuration.
 */
@TeleOp
public class IntakeTest extends OpMode {
    Intake intake = new Intake();

    // INIT: find the motor.
    @Override
    public void init() {
        intake.init(hardwareMap);
    }

    // PLAY: start the roller at full power.
    @Override
    public void start() {
        intake.startIntake();
    }

    // STOP: switch the roller off.
    @Override
    public void stop() {
        intake.stopIntake();
    }

    // Nothing to do: the roller is already on.
    @Override
    public void loop() {

    }
}
