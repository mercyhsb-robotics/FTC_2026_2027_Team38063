package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;

/** The front intake roller (passive wedges sit in the corners). Off while auto-shooting: at most 4 POLLEN may be held. */
public class Intake {
    // direction never set: positive power = FORWARD
    private DcMotor intakeMotor;

    public void init(HardwareMap hardwareMap) {
        configure(hardwareMap.get(DcMotor.class, HardwareNames.INTAKE_MOTOR));
    }

    /** The rest of init(); public for tests. */
    public void configure(DcMotor motor) {
        intakeMotor = motor;
        // a loose encoder cable makes it run away: Robot Check step 5 tests it
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Full power, pulling POLLEN in. */
    public void startIntake() {
        intakeMotor.setPower(1.0);
        ActionLog.change("intake", "IN (1.00)");
    }

    /** BACKWARD at {@code power} (0-1): pushes a POLLEN out the front. */
    public void reverseIntake(double power) {
        intakeMotor.setPower(-Math.abs(power));
        ActionLog.change("intake", String.format(java.util.Locale.ROOT, "OUT (%.2f)", Math.abs(power)));
    }

    public void stopIntake() {
        intakeMotor.setPower(0);
        ActionLog.change("intake", "off");
    }
}
