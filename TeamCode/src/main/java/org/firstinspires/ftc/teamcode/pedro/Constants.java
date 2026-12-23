package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.GuardedPinpointLocalizer;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;

/** Pedro Pathing settings and {@link #create}. Pedro's tuners give the numbers, in order: Mecanum, Pinpoint, Foresight. */
public class Constants {
    // Pedro drives forward with POSITIVE power: a wheel that then turns backward needs REVERSE.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(HardwareNames.FRONT_LEFT_MOTOR);
        c.frontRightName.set(HardwareNames.FRONT_RIGHT_MOTOR);
        c.backLeftName.set(HardwareNames.BACK_LEFT_MOTOR);
        c.backRightName.set(HardwareNames.BACK_RIGHT_MOTOR);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // "x pod" = the FORWARD pod, "y pod" = the STRAFE pod. Re-run the Pinpoint Tuner after moving a pod.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(HardwareNames.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // MEASURED: pod offsets from the center of rotation (in; median of 3 tuner runs). Use these, not tape values.
        // x + = forward pod LEFT of center; y + = strafe pod FORWARD of center.
        c.xPodOffset.set(2.9625023068405514);
        c.yPodOffset.set(-3.0018880048136074);
        // REVERSED = the pod counts negative when pushed forward (x) or left (y).
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight Tuner result (measured). Inches, in/s, rad.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // position kP; the smaller one under 2.5 in of error
        Controller forwardPrimary = Controller.proportional(0.22928821179419717);
        Controller forwardSecondary = Controller.proportional(0.08471586756409978);
        Controller strafePrimary = Controller.proportional(0.3218892820991616);
        Controller strafeSecondary = Controller.proportional(0.1189294886956149);
        c.forwardTranslational.set(Controller.piecewise(forwardSecondary).put(2.5, forwardPrimary));
        c.strafeTranslational.set(Controller.piecewise(strafeSecondary).put(2.5, strafePrimary));
        // power per unit of speed: cruising, slowing down
        c.coast.set(Controller.proportionalFeedforward(0.01740645641083253));
        c.brake.set(Controller.proportionalFeedforward(0.01479548794920765));
        c.headingFeedback.set(Controller.proportional(4.221320655109951));
        // turn after power is cut (rad) = a x rad/s + b x (rad/s)^2
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03929125583076746, 0.006678248292155735));
        // slide after power is cut (in) = linear x speed + quadratic x speed^2; pairs are FORWARD, STRAFE
        c.linearBrakeCoefficients.set(Matrix.diag(0.05533718335339771, 0.052862515707894624));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016282039534484167, 0.0016215772671324213));
        // top speed (in/s)
        c.maxAchievableForwardVelocity.set(60.62760367627694);
        c.maxAchievableStrafeVelocity.set(50.62044943738876);
        // slow-down with motors off (in/s^2)
        c.naturalForwardDeceleration.set(38.751561795454);
        c.naturalStrafeDeceleration.set(59.75351857534271);
    });

    /** The Follower with Pedro's own Pinpoint localizer. Throws if a device is missing. */
    public static Follower create(HardwareMap hardwareMap) {
        PedroDrive.releaseAutoLimits();      // also when the Pinpoint fails to start
        return create(hardwareMap, new PinpointLocalizer(hardwareMap, localizerConfig));
    }

    /** The Follower with the given localizer (AUTO passes {@link #guardedLocalizer}). Call once per OpMode, in init. */
    public static Follower create(HardwareMap hardwareMap, Localizer localizer) {
        PedroDrive.releaseAutoLimits();      // an AUTO stopped mid-move must not leave its speed limit behind
        return new Follower(localizer, new Mecanum(hardwareMap, drivetrainConfig), new Foresight(foresightConfig));
    }

    /** Fastest the robot turns, with a margin (deg/s): a faster heading change is refused. */
    public static final double GUARD_MAX_TURN_DEG_S = 540.0;

    /** The Pinpoint behind a pose guard. Guard top speed: the measured top speeds plus 25 percent. */
    public static GuardedPinpointLocalizer guardedLocalizer(HardwareMap hardwareMap) {
        double maxSpeedInS = 1.25 * Math.hypot(foresightConfig.maxAchievableForwardVelocity.get(),
                foresightConfig.maxAchievableStrafeVelocity.get());
        return new GuardedPinpointLocalizer(hardwareMap, localizerConfig, maxSpeedInS, GUARD_MAX_TURN_DEG_S);
    }
}
