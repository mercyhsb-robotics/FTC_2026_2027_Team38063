package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.position.GyroStillCheck;

import java.util.Locale;

/**
 * AUTO INIT care of the Pinpoint: zeroes the gyro once the robot is still, and re-sends the settings if the Pinpoint restarted
 * (it then loses pod offsets, directions and resolution; goBILDA guide p. 2). Never throws.
 */
public final class PinpointInit {
    public static final String TAG = "AutoSpin";
    /** Time (s) between two reads of the pod offsets (each is an I2C read). */
    private static final double CONFIG_CHECK_EVERY_SEC = 1.0;
    /** An offset read back this far (in) from the setting means the Pinpoint lost its settings. */
    private static final double OFFSET_TOL_IN = 0.01;

    private final GoBildaPinpointDriver pinpoint;
    private final PinpointConfig config;
    private final GyroStillCheck gyro = new GyroStillCheck(AutoPlanning.Run.GYRO_STILL_TICKS, AutoPlanning.Run.GYRO_STILL_SEC,
            AutoPlanning.Run.GYRO_DRIFT_MAX_DEG_S, AutoPlanning.Run.GYRO_ZERO_ATTEMPTS_MAX);
    private boolean wasReady;
    private double nextConfigCheckSec;
    private int configResends;
    private GyroStillCheck.State loggedState;
    private String error = "";

    /** @param pinpoint the device Pedro reads; {@code config} the settings Pedro sent it ({@code Constants.localizerConfig}) */
    public PinpointInit(GoBildaPinpointDriver pinpoint, PinpointConfig config) {
        this.pinpoint = pinpoint;
        this.config = config;
    }

    /** One INIT loop, right after {@code pinpoint.update()} (this reads no pose of its own). */
    public void loop(double nowSec) {
        try {
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            boolean ready = status == GoBildaPinpointDriver.DeviceStatus.READY;
            if (wasReady && status == GoBildaPinpointDriver.DeviceStatus.NOT_READY) {
                // power-up state, or just one failed read: check the settings now
                PinpointReport.warn("Pinpoint went from READY to NOT_READY in INIT (a restart, or one failed read): checking its settings");
                nextConfigCheckSec = nowSec;
            }
            if (status != null && !gyro.zeroing(nowSec)) {
                wasReady = ready;
            }
            if (ready && nowSec >= nextConfigCheckSec) {
                nextConfigCheckSec = nowSec + CONFIG_CHECK_EVERY_SEC;
                checkConfig();
            }
            if (gyro.update(nowSec, pinpoint.getEncoderX(), pinpoint.getEncoderY(), pinpoint.getHeading(AngleUnit.RADIANS), ready)) {
                pinpoint.recalibrateIMU();
                PinpointReport.info("gyro zero %d sent (robot still for %.1f s; last drift %.3f deg/s)",
                        gyro.zeroCount(), AutoPlanning.Run.GYRO_STILL_SEC, gyro.lastDriftDegS());
            }
            if (gyro.state() != loggedState) {
                loggedState = gyro.state();
                RobotLog.ii(TAG, "%s", gyro.logLine());
            }
            error = "";
        } catch (RuntimeException e) {
            fail(e);
        }
    }

    /** Keeps the error for the screen; writes it to the match log when it is new. */
    private void fail(RuntimeException e) {
        String now = "Pinpoint check failed: " + e.getMessage();
        if (!now.equals(error)) {
            RobotLog.ww(TAG, "%s", now);
        }
        error = now;
    }

    /**
     * One loop of the hold at PLAY (before "Gyro: OK"): keeps the INIT check going and zeroes a still robot that needs it.
     * True = keep holding the first drive, at most {@code maxHoldSec} plus the rest of a zero still settling.
     */
    public boolean holdAtPlay(double nowSec, double sincePlaySec, double maxHoldSec) {
        loop(nowSec);
        try {
            boolean ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            if (gyro.zeroNowAtPlay(nowSec, pinpoint.getEncoderX(), pinpoint.getEncoderY(), ready)) {
                pinpoint.recalibrateIMU();
                PinpointReport.info("gyro zero %d sent at PLAY (robot still)", gyro.zeroCount());
            }
        } catch (RuntimeException e) {
            fail(e);
            return false;
        }
        return gyro.holdAtPlay(nowSec, sincePlaySec, maxHoldSec);
    }

    /** True if the gyro check says "Gyro: OK" (zeroed while still, drift measured and small). */
    public boolean gyroOk() {
        return gyro.state() == GyroStillCheck.State.GOOD;
    }

    /** Null if a route may run; otherwise why not (the gyro kept drifting). */
    public String refusal() {
        return gyro.refusal();
    }

    /** Short lines for the INIT screen. */
    public java.util.List<String> screenLines() {
        java.util.List<String> lines = new java.util.ArrayList<String>();
        lines.add(gyro.screenLine());
        if (configResends > 0) {
            lines.add("PINPOINT RESTARTED (" + configResends + "): settings re-sent");
        }
        if (!error.isEmpty()) {
            lines.add("Pinpoint check failed (match log)");
        }
        return lines;
    }

    /** The gyro check with its numbers, restarts and the last error, for the match log. */
    public String logLine() {
        String line = gyro.logLine();
        if (configResends > 0) {
            line += String.format(Locale.ROOT, "; PINPOINT RESTARTED: settings sent again (%d)", configResends);
        }
        if (!error.isEmpty()) {
            line += "; " + error;
        }
        return line;
    }

    /** Reads the pod offsets back; if the Pinpoint forgot them it restarted: send every setting again and zero once still. */
    private void checkConfig() {
        DistanceUnit unit = config.offsetUnits.get();
        double x = pinpoint.getXOffset(unit);
        double y = pinpoint.getYOffset(unit);
        if (!offsetsMatch(x, y)) {
            // A failed I2C read comes back as 0 without CRC: read once more before calling it a restart.
            x = pinpoint.getXOffset(unit);
            y = pinpoint.getYOffset(unit);
        }
        if (offsetsMatch(x, y)) {
            return;
        }
        // The same writes as Pedro's PinpointLocalizer constructor.
        pinpoint.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), unit);
        if (config.ticksPerUnit.get().isPresent()) {
            pinpoint.setEncoderResolution(config.ticksPerUnit.get().getAsDouble(), config.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(config.podType.get());
        }
        pinpoint.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());
        configResends++;
        gyro.markRestart();
        PinpointReport.warn("Pinpoint offsets read %.3f, %.3f (set %.3f, %.3f): settings lost, sent again (%d)",
                x, y, config.xPodOffset.get(), config.yPodOffset.get(), configResends);
    }

    /** True if both offsets read back (in the config's unit) match the settings. */
    private boolean offsetsMatch(double x, double y) {
        return Math.abs(x - config.xPodOffset.get()) <= OFFSET_TOL_IN && Math.abs(y - config.yPodOffset.get()) <= OFFSET_TOL_IN;
    }
}
