package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * Glue between {@link RouteExecutor} and the robot; it decides nothing. Each loop: {@link #sense} (runs Pedro),
 * {@code executor.update}, then {@link #act}.
 */
public final class RouteRunnerHardware {
    private final PedroDrive drive;
    private final Launcher launcher;
    private final Intake intake;
    private final Shovel shovel;
    private final LimelightVision vision;
    private final GoBildaPinpointDriver pinpoint;
    private final GuardedPinpointLocalizer localizer;
    private final HubImu imu;

    private boolean intakeIsOn;
    private boolean shovelIsOut;

    /** {@code vision}, {@code localizer} and {@code imu} may be null. The shovel is already STOWED. */
    public RouteRunnerHardware(PedroDrive drive, Launcher launcher, Intake intake, Shovel shovel,
                               LimelightVision vision, GoBildaPinpointDriver pinpoint,
                               GuardedPinpointLocalizer localizer, HubImu imu) {
        this.drive = drive;
        this.launcher = launcher;
        this.intake = intake;
        this.shovel = shovel;
        this.vision = vision;
        this.pinpoint = pinpoint;
        this.localizer = localizer;
        this.imu = imu;
    }

    /** Runs Pedro and reads the robot. Clocks (s): route since PLAY, vision since INIT (spots a frozen camera). */
    public RouteExecutor.Inputs sense(double routeClockSec, double visionClockSec) {
        drive.update();
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.nowSec = routeClockSec;
        in.pose = drive.pose();
        in.odometryFault = odometryFault();
        in.speedInS = drive.speedInPerSec();
        in.omegaRadS = drive.omegaRadPerSec();
        in.imuYawRad = imu != null ? imu.yawRad() : Double.NaN;
        in.flywheelTps = launcher.velocity();
        in.frame = camera(visionClockSec);
        return in;
    }

    /** "" if the Pinpoint is READY (from Pedro's read, no extra I2C read); otherwise what is wrong. */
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

    public VisionFrame camera(double visionClockSec) {
        return vision != null ? vision.read(visionClockSec) : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, visionClockSec);
    }

    public void act(RouteExecutor.Outputs out) {
        if (out.setPose != null) {
            drive.setPose(out.setPose);       // first, so the drive command below uses the new pose
        }
        launcher.setTargetVelocity(out.flywheelTps);
        launcher.setGateOpen(out.gateOpen);       // before the feeder: it must never push into a closed gate
        launcher.setFeeder(out.feederOn, out.feederCreep);
        setIntake(out.intakeOn);
        shovelIsOut = out.shovelOut;
        shovel.setExtended(out.shovelOut, out.shovelLift);
        drive.apply(out.drive);
    }

    private void setIntake(boolean on) {
        if (on == intakeIsOn) {
            return;
        }
        intakeIsOn = on;
        if (on) {
            intake.startIntake();
        } else {
            intake.stopIntake();
        }
    }

    /** The shovel was last asked out (it may be in a FLOWER): saved for the TeleOp. */
    public boolean shovelOut() {
        return shovelIsOut;
    }

    /** Stops everything. Safe to call twice. */
    public void stopAll() {
        setIntake(false);
        if (!shovelIsOut) {
            shovel.stow();            // never stow in a FLOWER: it would hit the plate
        }
        launcher.stop();
        drive.stop();
        if (vision != null) {
            vision.stop();
        }
    }
}
