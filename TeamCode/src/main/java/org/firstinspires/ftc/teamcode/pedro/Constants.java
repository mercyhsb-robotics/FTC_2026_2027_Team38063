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

/**
 * Pedro Pathing settings, and {@link #create}, which builds Pedro's {@code Follower} (reads the odometry, powers the wheels) from them.
 * Pedro's tuners write this file in order: Mecanum, Pinpoint ({@link #localizerConfig}), Foresight ({@link #foresightConfig}), then Tests.
 */
public class Constants {
    // Drivetrain (Mecanum Tuner): the four motor names (must match the robot configuration) and which way each turns.
    // Pedro drives forward with POSITIVE power, so a motor whose wheel then turns backward needs REVERSE.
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

    // Localizer (Pinpoint Tuner): the Pinpoint is a goBILDA odometry computer with two pods (small wheels that roll on the floor)
    // and a gyro. Re-run the tuner after moving the pods. The "x pod" is the FORWARD pod, the "y pod" is the STRAFE (sideways) pod.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(HardwareNames.PINPOINT);
        // Kind of goBILDA pod fitted; it sets how many encoder ticks make one inch.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // MEASURED: pod offsets from the center of rotation, in inches (Pinpoint Tuner, 2026-11-30). Use these, not tape values.
        // xPodOffset: positive = forward pod is LEFT of center. yPodOffset: positive = strafe pod is FORWARD of center.
        c.xPodOffset.set(-0.16526798563679373);
        c.yPodOffset.set(-1.2908457958792139);
        // Pod counting direction: FORWARD = keep, REVERSED = flip (x pod counts negative when pushed forward, y pod when pushed left).
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        // Units: inches, for positions and for the offsets.
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight (turns "be at this point" into motor powers): Foresight Tuner result, 2026-11-30.
    // Units: distances in inches, speeds in inches per second, turn angles in radians.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Position correction (forward and sideways): output = error x kP. The smaller kP is used under 2.5 in of error.
        Controller forwardPrimary = Controller.proportional(0.21947691209783385);
        Controller forwardSecondary = Controller.proportional(0.08109085448904974);
        Controller strafePrimary = Controller.proportional(0.2625500610094982);
        Controller strafeSecondary = Controller.proportional(0.09700523207617369);
        c.forwardTranslational.set(Controller.piecewise(forwardSecondary).put(2.5, forwardPrimary));
        c.strafeTranslational.set(Controller.piecewise(strafeSecondary).put(2.5, strafePrimary));
        // Feedforward: the power a given speed needs (kV = power per unit of speed).
        // "coast" is for cruising along a path, "brake" for slowing down.
        c.coast.set(Controller.proportionalFeedforward(0.017090031785460313));
        c.brake.set(Controller.proportionalFeedforward(0.014526527017641266));
        // How hard the robot turns to correct a heading error (proportional kP).
        c.headingFeedback.set(Controller.proportional(4.363295253364479));
        // Turning after power is cut: angle (rad) = first number x turn speed + second number x turn speed squared (rad/s).
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04404318438977835, 0.005062298345053596));
        // Sliding after power is cut: braking distance (inches) = linear number x speed + quadratic number x speed squared.
        // In each pair the first value is FORWARD, the second STRAFE (sideways).
        c.linearBrakeCoefficients.set(Matrix.diag(0.08545190171248285, 0.03776262216454572));
        c.quadraticBrakeCoefficients.set(Matrix.diag(7.867748276082713E-4, 0.0016683811214108432));
        // Top speed the robot can really reach, in inches per second (forward, then sideways).
        c.maxAchievableForwardVelocity.set(62.965180376536885);
        c.maxAchievableStrafeVelocity.set(52.76981865144997);
        // How fast the robot slows down by itself with the motors off, in inches per second per second (forward, then sideways).
        c.naturalForwardDeceleration.set(31.244187272286222);
        c.naturalStrafeDeceleration.set(61.53369793155477);
    });

    /**
     * Builds the Follower from the settings above (Pinpoint localizer, mecanum drivetrain, Foresight). Call once per OpMode, in init.
     * Throws if a device is missing from the robot configuration; {@code BioBuzzRobot} catches that and falls back to MecanumDrive.
     */
    public static Follower create(HardwareMap hardwareMap) {
        PedroDrive.releaseAutoLimits();      // an AUTO stopped mid-move must not leave its speed limit for this OpMode (tuners too)
        return new Follower(
            new PinpointLocalizer(hardwareMap, localizerConfig),
            new Mecanum(hardwareMap, drivetrainConfig),
            new Foresight(foresightConfig)
        );
    }

    /**
     * As {@link #create(HardwareMap)}, with the given localizer (AUTO passes {@link #guardedLocalizer}). Call once per OpMode, in init.
     */
    public static Follower create(HardwareMap hardwareMap, Localizer localizer) {
        PedroDrive.releaseAutoLimits();
        return new Follower(localizer, new Mecanum(hardwareMap, drivetrainConfig), new Foresight(foresightConfig));
    }

    /** Fastest the robot turns, with a margin (deg/s): a heading reading that changes faster than this is refused. */
    public static final double GUARD_MAX_TURN_DEG_S = 540.0;

    /**
     * The Pinpoint localizer behind a pose guard: a bad read (not READY, exactly 0, 0, 0, or a jump faster than the robot can move) is
     * never handed to Pedro. Top speed for the guard: the measured top speeds above, plus 25 percent.
     */
    public static GuardedPinpointLocalizer guardedLocalizer(HardwareMap hardwareMap) {
        double maxSpeedInS = 1.25 * Math.hypot(foresightConfig.maxAchievableForwardVelocity.get(),
                foresightConfig.maxAchievableStrafeVelocity.get());
        return new GuardedPinpointLocalizer(hardwareMap, localizerConfig, maxSpeedInS, GUARD_MAX_TURN_DEG_S);
    }
}
