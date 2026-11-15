// ELEVATOR TEST OPMODE - DISABLED: THIS WHOLE FILE IS COMMENTED OUT
//
// The BioBuzz robot has no elevator (see Elevator.java). Re-enable this together with Elevator.java.

/*
// ElevatorTest: diagnostic OpMode. INIT finds the two lift motors; PLAY raises the lift at full power until STOP.
// Check that the lift moves the right way and press STOP before it reaches the end of its travel.
package org.firstinspires.ftc.teamcode.mechanisms.elevator;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class ElevatorTest extends OpMode {
    Elevator elevator = new Elevator();

    // INIT: find the lift motors.
    @Override
    public void init() {
        elevator.init(hardwareMap);
    }

    // PLAY: start raising.
    @Override
    public void start() {
        elevator.raise();
    }

    // STOP: stop the lift.
    @Override
    public void stop() {
        elevator.stop();
    }

    // Nothing to do: the lift is already running.
    @Override
    public void loop() {
    }
}
*/
