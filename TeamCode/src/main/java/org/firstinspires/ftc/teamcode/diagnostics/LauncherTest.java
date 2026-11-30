package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;

/**
 * Launcher test (gamepad 1): run the flywheel and feeder by hand to check motors and directions. SAFETY: keep hands clear of the flywheel.
 * Y = shoot ({@code Shooter.MANUAL_TARGET_TPS}, ticks/s); D-pad up = flywheel; left/right = feeder back/forward; X or down = stop.
 */
@TeleOp
public class LauncherTest extends OpMode {
    Launcher launcher;

    // INIT: set up the flywheel and the feeder.
    @Override
    public void init() {
        launcher = new Launcher();
        launcher.init(hardwareMap, telemetry);
    }

    // Each button sends one command to the launcher. The feeder pushes the wrong way? Change Shooter.FEEDER_INVERTED.
    @Override
    public void loop() {
        if (gamepad1.y) {
            launcher.launch(true);
        }

        if (gamepad1.dpad_up) {
            // increaseRpm takes ticks/s, despite its name.
            launcher.increaseRpm(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS);
        }

        if (gamepad1.dpad_down) {
            launcher.stop();
        }

        if (gamepad1.dpad_left) {
            launcher.feederReverse();
        }

        if (gamepad1.dpad_right) {
            launcher.feederForward();
        }

        if (gamepad1.x) {
            launcher.stop();
        }
    }

    // STOP: switch off the flywheel and the feeder.
    @Override
    public void stop() {
        if (launcher != null) {
            launcher.stop();
        }
    }
}

