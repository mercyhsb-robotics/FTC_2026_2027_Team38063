package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro's tuning menu (http://192.168.43.1:10158): run the {@code @Tuner} steps in order; results go in {@link Constants}.
 * SAFETY: charged battery, about 6 ft clear ahead and to the side: every run ends coasting past its target.
 */
public class Tuning {
    // Step 1: wheel directions
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    // Step 2: Pinpoint pods and offsets
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    // Step 3: speed, braking and gains
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // Step 4: hold test, line test and so on
    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                () -> new Foresight(Constants.foresightConfig));
    }
}
