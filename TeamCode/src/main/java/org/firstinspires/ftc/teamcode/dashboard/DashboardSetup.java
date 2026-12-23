package org.firstinspires.ftc.teamcode.dashboard;

import java.util.Arrays;

import android.content.Context;

import com.kinetic.Kinetic;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * Connects the robot code to the Kinetic dashboard (laptop app). The SDK calls {@link #register} once at startup. Every non-final
 * value in the config/ classes can then be tuned live (values read at INIT apply at the next INIT).
 */
public final class DashboardSetup {
    /** The Kinetic version this code was checked against. After an update: docs/KINETIC.md "After a Kinetic update", then change this. */
    public static final String CHECKED_KINETIC_VERSION = "1.9.16";

    private static boolean registered;

    private DashboardSetup() {
    }

    @OnCreateEventLoop
    public static void register(Context context, FtcEventLoop eventLoop) {
        if (registered) {
            return;
        }
        registered = true;
        // Poses use Pedro's field frame (inches from the RED audience corner).
        Kinetic.setFieldFrame("pedro");
        Kinetic.tunables(BioBuzzConstants.class, AutoAimSettings.class, AutoPlanning.class, DiagnosticsSettings.class);
        // Robot box on the Field card: inches from the center of rotation (the pose, not the middle of the robot) to each edge.
        Kinetic.setRobotExtents(BioBuzzConstants.Robot.FRONT_EXTENT_IN, BioBuzzConstants.Robot.REAR_EXTENT_IN,
                BioBuzzConstants.Robot.LEFT_EXTENT_IN, BioBuzzConstants.Robot.RIGHT_EXTENT_IN);
        Kinetic.addTunableListener((id, value) -> ActionLog.log(tunableLine(id, value)));   // each laptop edit, in the match log
        ControlLabels.publishAll();        // after tunables, so saved button changes show
        // RouteCatalog takes about 2.5 s to build: on the main thread it held up the app's start and crashed a Toast.
        Thread slow = new Thread(DashboardSetup::registerSlowParts, "DashboardSetup slow parts");
        slow.setDaemon(true);
        slow.setPriority(Thread.MIN_PRIORITY);
        slow.start();
    }

    /** "tunable Shooter.TARGET = 1125.0" (tables written out). */
    static String tunableLine(String id, Object value) {
        String text = Arrays.deepToString(new Object[]{value});
        return "tunable " + id + " = " + text.substring(1, text.length() - 1);
    }

    /** The startup parts that take seconds: the route dropdown with the alliance chip, then the status line. Never throws. */
    static void registerSlowParts() {
        try {
            RouteMenuSync.registerChoosers(RouteCatalog.all());   // builds the catalog in competition mode too: INIT needs it
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
        sendSettingsStatus();
    }

    /** The app's "Robot says" line at startup: the settings check every OpMode runs at INIT. */
    static void sendSettingsStatus() {
        DashboardHooks.send(() -> {
            ConstantsCheck.Report report = ConstantsCheck.run();
            Kinetic.status(report.ok() ? "ok" : "warn",
                    report.ok() ? "Settings check passed" : "Settings check: " + report.errors.size() + " problem(s)");
        });
    }
}
