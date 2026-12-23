package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.logic.position.PoseGuard;

/**
 * Pedro's {@link PinpointLocalizer} behind a {@link PoseGuard}: a refused reading never reaches Pedro (it keeps the last good one)
 * and {@link #rejection()} reports it. Turns on the CRC check on firmware 3+ (older firmware throws if asked).
 */
public final class GuardedPinpointLocalizer implements Localizer {
    /** Extra distance (in) and turn (deg) a reading may move beyond top speed x time (sensor noise, one late read). */
    private static final double SLACK_IN = 2.0;
    private static final double SLACK_DEG = 5.0;

    private final PinpointLocalizer inner;
    private final GoBildaPinpointDriver pinpoint;
    private final PoseGuard guard;
    private final int firmware;
    private MotionState good;
    private String rejection = "";

    /** @param maxSpeedInS and @param maxTurnDegS fastest the robot can move (in/s, deg/s), with a margin */
    public GuardedPinpointLocalizer(HardwareMap hardwareMap, PinpointConfig config, double maxSpeedInS, double maxTurnDegS) {
        inner = new PinpointLocalizer(hardwareMap, config);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        guard = new PoseGuard(maxSpeedInS, maxTurnDegS, SLACK_IN, SLACK_DEG);
        int version = 0;
        try {
            version = pinpoint.getDeviceVersion();
            if (version >= 3) {
                pinpoint.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
            }
        } catch (RuntimeException e) {
            PinpointReport.warn("Pinpoint firmware version unreadable: %s", e.getMessage());
        }
        firmware = version;
        PinpointReport.info("Pinpoint firmware version %d, error check %s", firmware, firmware >= 3 ? "CRC" : "LOCAL_TEST");
        good = inner.state();
    }

    @Override
    public void update() {
        inner.update();
        MotionState s = inner.state();
        Pose p = s.pose();
        boolean ready;
        try {
            ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        } catch (RuntimeException e) {
            ready = false;
        }
        if (guard.check(p.x(), p.y(), p.heading(), ready, System.nanoTime() / 1.0e9)) {
            good = s;
            rejection = "";
        } else {
            rejection = guard.rejection();   // Pedro keeps driving on the last good state this loop
        }
    }

    @Override
    public MotionState state() {
        return good;
    }

    @Override
    public void setPose(Pose pose) {
        inner.setPose(pose);
        guard.reset(pose.x(), pose.y(), pose.heading(), System.nanoTime() / 1.0e9);
        good = inner.state();
        rejection = "";
    }

    @Override
    public void reset() {
        inner.reset();
    }

    /** Why this loop's reading was refused; "" if Pedro got it. */
    public String rejection() {
        return rejection;
    }

    /** Pinpoint firmware version (0 = unreadable). */
    public int firmware() {
        return firmware;
    }
}
