package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Glue between the route runner ({@link RouteExecutor}, plain Java) and the robot; it decides nothing.
 * Each loop: {@link #sense} (also runs Pedro), {@code executor.update(inputs)}, then {@link #act}.
 */
public final class RouteRunnerHardware {
    private final PedroDrive drive;
    private final Launcher launcher;
    private final Intake intake;
    private final CRServo servoLeft;
    private final CRServo servoRight;
    private final LimelightVision vision;
    private final GoBildaPinpointDriver pinpoint;
    private final GuardedPinpointLocalizer localizer;
    private final HubImu imu;

    // Intake motor and servos are written only when this changes.
    private boolean intakeIsOn;

    /**
     * @param vision the Limelight camera, or null if it did not start
     * @param pinpoint the odometry computer Pedro reads (only its status is read here)
     * @param localizer Pedro's guarded localizer (a refused reading counts as a fault), or null
     * @param imu the Control Hub IMU, a second gyro for the heading cross-check, or null
     */
    public RouteRunnerHardware(PedroDrive drive, Launcher launcher, Intake intake, CRServo servoLeft, CRServo servoRight,
                               LimelightVision vision, GoBildaPinpointDriver pinpoint, GuardedPinpointLocalizer localizer, HubImu imu) {
        this.drive = drive;
        this.launcher = launcher;
        this.intake = intake;
        this.servoLeft = servoLeft;
        this.servoRight = servoRight;
        this.vision = vision;
        this.pinpoint = pinpoint;
        this.localizer = localizer;
        this.imu = imu;
    }

    /**
     * Runs the drive (Pedro's follower) and reads the robot for the runner.
     * Clocks in s: {@code routeClockSec} since PLAY, {@code visionClockSec} since INIT (spots a frozen camera).
     */
    public RouteExecutor.Inputs sense(double routeClockSec, double visionClockSec) {
        drive.update();
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.nowSec = routeClockSec;
        in.pose = drive.pose();
        in.odometryFault = odometryFault();
        in.speedInS = drive.speedInPerSec();
        in.omegaRadS = drive.omegaRadPerSec();
        in.imuYawRad = imu != null ? imu.yawRad() : Double.NaN;   // one I2C read; NaN if it failed
        in.flywheelTps = launcher.velocity();
        in.frame = camera(visionClockSec);
        return in;
    }

    /** "" if the Pinpoint is READY (status from Pedro's read this loop, no extra I2C read); otherwise what is wrong. */
    private String odometryFault() {
        if (pinpoint == null) {
            return "no Pinpoint";
        }
        try {
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
                return "Pinpoint " + status;
            }
            String refused = localizer != null ? localizer.rejection() : "";
            return refused.isEmpty() ? "" : "Pinpoint reading refused: " + refused;
        } catch (RuntimeException e) {
            return "Pinpoint status unreadable: " + e.getMessage();
        }
    }

    /** This loop's camera frame; "not connected" if there is no Limelight. */
    public VisionFrame camera(double visionClockSec) {
        return vision != null ? vision.read(visionClockSec) : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, visionClockSec);
    }

    /** Carries out what the runner asked for. */
    public void act(RouteExecutor.Outputs out) {
        if (out.setPose != null) {
            drive.setPose(out.setPose);       // first, so the drive command below uses the new pose
        }
        launcher.setTargetVelocity(out.flywheelTps);
        launcher.setGateOpen(out.gateOpen);       // before the feeder: closed = the feeder never pushes into it
        launcher.setFeederOn(out.feederOn);
        setIntake(out.intakeOn);
        drive.apply(out.drive);
    }

    private void setIntake(boolean on) {
        if (on == intakeIsOn) {
            return;
        }
        intakeIsOn = on;
        if (on) {
            intake.startIntake();
            servoLeft.setPower(BioBuzzConstants.IntakePower.LEFT_SERVO_POWER);
            servoRight.setPower(BioBuzzConstants.IntakePower.RIGHT_SERVO_POWER);
        } else {
            intake.stopIntake();
            servoLeft.setPower(0.0);
            servoRight.setPower(0.0);
        }
    }

    /** Stops flywheel, feeder, intake, drive and camera. Safe to call twice. */
    public void stopAll() {
        setIntake(false);
        launcher.stop();
        drive.stop();
        if (vision != null) {
            vision.stop();
        }
    }
}
