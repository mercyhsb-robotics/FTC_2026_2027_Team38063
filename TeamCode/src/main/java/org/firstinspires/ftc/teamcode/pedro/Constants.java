package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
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
import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Pedro Pathing settings, and {@link #create}, which builds Pedro's {@code Follower} (reads the odometry, powers the wheels) from them.
 * Pedro's tuners write this file in order: Mecanum, Pinpoint ({@link #localizerConfig}), Foresight ({@link #foresightConfig}), then Tests.
 */
public class Constants {
    // Drivetrain (Mecanum Tuner): the four motor names (must match the robot configuration) and which way each turns.
    // Pedro drives forward with POSITIVE power, so a motor whose wheel then turns backward needs REVERSE.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(BioBuzzConstants.Hardware.FRONT_LEFT_MOTOR);
        c.frontRightName.set(BioBuzzConstants.Hardware.FRONT_RIGHT_MOTOR);
        c.backLeftName.set(BioBuzzConstants.Hardware.BACK_LEFT_MOTOR);
        c.backRightName.set(BioBuzzConstants.Hardware.BACK_RIGHT_MOTOR);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // Localizer (Pinpoint Tuner): the Pinpoint is a goBILDA odometry computer with two pods (small wheels that roll on the floor)
    // and a gyro. Re-run the tuner after moving the pods. The "x pod" is the FORWARD pod, the "y pod" is the STRAFE (sideways) pod.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(BioBuzzConstants.Hardware.PINPOINT);
        // Kind of goBILDA pod fitted; it sets how many encoder ticks make one inch.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Pod offsets from the center of rotation, in inches (MEASURED with a tape by the team on 2026-11-13).
        // xPodOffset: positive = forward pod is LEFT of center. yPodOffset: positive = strafe pod is FORWARD of center.
        c.xPodOffset.set(-0.42);
        c.yPodOffset.set(-2.8425);
        // Pod counting direction: FORWARD = keep, REVERSED = flip (x pod counts negative when pushed forward, y pod when pushed left).
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        // Units: inches, for positions and for the offsets.
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // PROVISIONAL: Foresight (turns "be at this point" into motor powers) uses Pedro's example values, NOT measured here (less accurate).
    // To replace: run "Foresight Tuner" (see Tuning.java), paste its block over the lambda body, delete this note.
    // Units: distances in inches, speeds in inches per second, turn angles in radians.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Position correction (forward and sideways): output = error x kP. kP is 0.1 under 2.5 in of error, 0.3 above.
        Controller forwardPrimary = Controller.proportional(0.3);
        Controller forwardSecondary = Controller.proportional(0.1);
        Controller strafePrimary = Controller.proportional(0.3);
        Controller strafeSecondary = Controller.proportional(0.1);
        c.forwardTranslational.set(Controller.piecewise(forwardSecondary).put(2.5, forwardPrimary));
        c.strafeTranslational.set(Controller.piecewise(strafeSecondary).put(2.5, strafePrimary));
        // Feedforward: the power a given speed needs (kV = power per unit of speed).
        // "coast" is for cruising along a path, "brake" for slowing down.
        c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
        c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));
        // How hard the robot turns to correct a heading error (proportional kP).
        c.headingFeedback.set(Controller.proportional(5.258721785960744));
        // Turning after power is cut: angle (rad) = first number x turn speed + second number x turn speed squared (rad/s).
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));
        // Sliding after power is cut: braking distance (inches) = linear number x speed + quadratic number x speed squared.
        // In each pair the first value is FORWARD, the second STRAFE (sideways).
        c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));
        // Top speed the robot can really reach, in inches per second (forward, then sideways).
        c.maxAchievableForwardVelocity.set(72.72923108818539);
        c.maxAchievableStrafeVelocity.set(52.34323936525474);
        // How fast the robot slows down by itself with the motors off, in inches per second per second (forward, then sideways).
        c.naturalForwardDeceleration.set(85.01144677379789);
        c.naturalStrafeDeceleration.set(104.49787535782846);
    });

    /**
     * Builds the Follower from the settings above (Pinpoint localizer, mecanum drivetrain, Foresight). Call once per OpMode, in init.
     * It throws if a device is missing from the robot configuration; {@code BioBuzzRobot} catches that and falls back to the legacy drive.
     */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
            new PinpointLocalizer(hardwareMap, localizerConfig),
            new Mecanum(hardwareMap, drivetrainConfig),
            new Foresight(foresightConfig)
        );
    }
}
