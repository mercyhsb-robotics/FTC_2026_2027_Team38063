package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;

/** INIT steps the match OpModes share. */
public final class OpModeSetup {
    private OpModeSetup() {
    }

    /** Bulk caching: each hub sends all its encoder and sensor readings in one batch per loop. */
    public static void bulkCaching(HardwareMap hardwareMap) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    /** Lights the gamepad's light bar in the alliance color. */
    public static void showAlliance(Gamepad gamepad, Alliance alliance) {
        double[] c = alliance == Alliance.RED ? Controls.RED_LED : Controls.BLUE_LED;
        try {
            gamepad.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }
}
