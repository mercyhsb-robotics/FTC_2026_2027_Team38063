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
 * Pedro tuning list: each {@code @Tuner} method is one menu procedure (the web page http://192.168.43.1:10158; START_HERE "Redo only if you change something"). Run them in order.
 * SAFETY: charged battery, clear about 6 ft of floor ahead and to the side: every run ends with the robot coasting past its target.
 */
public class Tuning {
    // Step 1: finds the wheel motor directions (result goes to Constants.drivetrainConfig).
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    // Step 2: checks the Pinpoint pods and measures their offsets (result goes to Constants.localizerConfig).
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    // Step 3: measures speed, braking and gains (result goes to Constants.foresightConfig).
    // The two lambdas build the localizer and drivetrain from Constants.
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // Step 4: hold test, line test and so on, using the tuned values. Builds the same parts from Constants.
    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                () -> new Foresight(Constants.foresightConfig));
    }
}
