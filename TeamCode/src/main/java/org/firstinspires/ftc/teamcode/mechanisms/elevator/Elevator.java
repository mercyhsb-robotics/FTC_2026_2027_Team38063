// ELEVATOR - DISABLED: THIS WHOLE FILE IS COMMENTED OUT
//
// The BioBuzz robot has no elevator, so this class is kept only as a starting point for a future one.
// To re-enable: remove the comment markers, add the two motor names to BioBuzzConstants.Hardware, and init it in the TeleOp.

/*
// Elevator: a lift with two motors driven together. raise() runs both at full power, stop() stops them.
// Full power is the motors' FORWARD direction: check on the robot whether that lifts, and reverse the motors if not.
package org.firstinspires.ftc.teamcode.mechanisms.elevator;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Elevator {
    // The two lift motors. Names are typed in here; move them to BioBuzzConstants.Hardware when re-enabled.
    private DcMotor elevatorMotor1;
    private DcMotor elevatorMotor2;

    // Finds both motors. Call once from init(). RUN_USING_ENCODER: the controller regulates the motor speed.
    public void init(HardwareMap hardwareMap) {
        elevatorMotor1 = hardwareMap.get(DcMotor.class, "elevatorMotor1");
        elevatorMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        elevatorMotor2 = hardwareMap.get(DcMotor.class, "elevatorMotor2");
        elevatorMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Runs both lift motors at full power (1.0) until stop().
    public void raise() {
        elevatorMotor1.setPower(1.0);
        elevatorMotor2.setPower(1.0);
    }

    // Stops both lift motors (power 0).
    public void stop() {
        elevatorMotor1.setPower(0);
        elevatorMotor2.setPower(0);
    }
}
*/
