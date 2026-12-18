package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.dashboard.EventLog;
import org.firstinspires.ftc.teamcode.logic.position.PoseGuard;

/**
 * Pedro's {@link PinpointLocalizer} with a {@link PoseGuard} in front: a reading that is not READY, exactly (0, 0, 0), or farther than
 * the robot can move is never handed to Pedro (it keeps the last good one, as the driver itself does on firmware 1 and 2). Each
 * refused reading is reported by {@link #rejection()} so the route runner counts it as an odometry fault.
 * Also turns on the driver's CRC check on firmware 3 or newer (it throws on older firmware, so it is never set there).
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

    /**
     * @param maxSpeedInS fastest the robot drives (in/s), with a margin
     * @param maxTurnDegS fastest the robot turns (deg/s), with a margin
     */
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
            RobotLog.ww(PinpointInit.TAG, "Pinpoint firmware version unreadable: %s", e.getMessage());
            EventLog.event("warn", "pinpoint", "Pinpoint firmware version unreadable: " + e.getMessage());
        }
        firmware = version;
        RobotLog.ii(PinpointInit.TAG, "Pinpoint firmware version %d, error check %s", firmware, firmware >= 3 ? "CRC" : "LOCAL_TEST");
        EventLog.event("info", "pinpoint", "Pinpoint firmware version " + firmware + ", error check " + (firmware >= 3 ? "CRC" : "LOCAL_TEST"));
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

    /** The Pinpoint firmware version register (0 if it could not be read). 3 or more: CRC check on. */
    public int firmware() {
        return firmware;
    }
}
