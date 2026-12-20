package org.firstinspires.ftc.teamcode.dashboard;

import android.content.Context;

import com.kinetic.Kinetic;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * Connects the robot code to the Kinetic dashboard (laptop app). The SDK calls {@link #register} once at startup.
 * Registers the config/ classes for live tuning: every non-final value can be changed from the laptop, saved on the robot,
 * or written back into its .java file (values read at INIT apply at the next INIT). Telemetry, OpModes, devices and the
 * Limelight stream need no code here.
 */
public final class DashboardSetup {
    /**
     * The Kinetic library version this code was last checked against. KineticVersionTest fails when the library copy
     * changes: work through docs/KINETIC.md "After a Kinetic update", then change this.
     */
    public static final String CHECKED_KINETIC_VERSION = "1.9.10";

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
        Kinetic.tunables(BioBuzzConstants.class, Controls.class, AutoAimSettings.class, AutoPlanning.class, DiagnosticsSettings.class,
                GameRules.class, FieldGeometry.class, HardwareNames.class);
        try {
            // Robot box on the Field widget: distances (in) from the center of rotation (the pose) to the front, rear, left and
            // right edges. That point is not the middle of the robot, so the box is drawn where the robot really is.
            Kinetic.setRobotExtents(BioBuzzConstants.Robot.FRONT_EXTENT_IN, BioBuzzConstants.Robot.REAR_EXTENT_IN,
                    BioBuzzConstants.Robot.LEFT_EXTENT_IN, BioBuzzConstants.Robot.RIGHT_EXTENT_IN);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
        try {
            // Gamepad labels for the app's Controllers page (after tunables, so saved button changes show).
            ControlLabels.publishAll();
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
        // FIX 2026-12-18: the route dropdowns (building RouteCatalog takes about 2.5 s) and the settings check run on a background
        // thread. On the main thread they held up the app's start, and a Toast then crashed (BadTokenException, field log
        // 15:16:53). An INIT that comes first waits for RouteCatalog's class setup; until the dropdowns exist, no laptop pick is
        // taken (RouteMenuSync.pickedOnLaptop needs what the robot wrote).
        Thread slow = new Thread(DashboardSetup::registerSlowParts, "DashboardSetup slow parts");
        slow.setDaemon(true);
        slow.setPriority(Thread.MIN_PRIORITY);
        slow.start();
    }

    /**
     * The startup parts that take seconds, off the main thread: the Auto Route Picker's "Auto/Route" dropdown and
     * Kinetic's alliance chip (picked on the laptop in the pit or queue, they win over the last INIT's menu at the next INIT, RouteMenuSync),
     * then the status line (after tunables: saved values count). Never throws.
     */
    static void registerSlowParts() {
        try {
            RouteMenuSync.registerChoosers(RouteCatalog.all());
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
        sendSettingsStatus();
    }

    /**
     * The app's "Robot says" line at startup: the settings check every OpMode runs at INIT (ConstantsCheck.run). Nothing in
     * competition mode; never throws.
     */
    static void sendSettingsStatus() {
        try {
            if (!Kinetic.isCompetitionMode()) {
                ConstantsCheck.Report report = ConstantsCheck.run();
                Kinetic.status(report.ok() ? "ok" : "warn",
                        report.ok() ? "Settings check passed" : "Settings check: " + report.errors.size() + " problem(s)");
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }
}
