package org.firstinspires.ftc.teamcode.dashboard;

import android.content.Context;

import com.kinetic.Kinetic;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.BioBuzzConstants;

/**
 * Connects this robot's code to the Kinetic dashboard (the laptop app). The SDK calls {@link #register} once the robot
 * controller is ready, without any OpMode running.
 * <p>
 * It registers {@link BioBuzzConstants} for live tuning: every value that is not FIXED can be changed from the laptop
 * while the robot runs (values read once at INIT take effect at the next INIT), saved on the robot, or written back into
 * BioBuzzConstants.java by the app. Telemetry, OpModes, devices, and the Limelight stream need no code: the library picks
 * them up by itself.
 */
public final class DashboardSetup {
    private static boolean registered;

    private DashboardSetup() {
    }

    @OnCreateEventLoop
    public static void register(Context context, FtcEventLoop eventLoop) {
        if (registered) {
            return;
        }
        registered = true;
        // Poses use the field model's frame (Pedro: inches from the RED audience corner). The app draws the BIOBUZZ field
        // itself, generated from this code's FieldModel, so only moving things are sent.
        Kinetic.setFieldFrame("pedro");
        Kinetic.tunables(BioBuzzConstants.class);
    }
}
