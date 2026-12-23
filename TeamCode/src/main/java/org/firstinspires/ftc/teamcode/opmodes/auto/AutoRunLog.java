package org.firstinspires.ftc.teamcode.opmodes.auto;

import java.util.Locale;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.EventLog;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GuardedPinpointLocalizer;
import org.firstinspires.ftc.teamcode.hardware.PinpointInit;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.run.DriveCommand;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/** What the Auto Route Picker writes to the match log and the dashboard's status line. It never changes what the robot does. */
final class AutoRunLog {
    /** Time between two trace lines (ns): 10 lines a second. */
    private static final long TRACE_NANOS = 100_000_000L;

    // Runner events and problems already written.
    private int loggedEvents;
    private int loggedProblems;
    private boolean rangeNoteLogged;
    private boolean stopLogged;
    // When the last loop ran and the last trace line was written (ns).
    private long lastLoopNanos;
    private long lastTraceNanos;
    // What the status line was last built from.
    private String shownMenu = "";
    private int shownStep = -1;
    private int shownProblems;
    private boolean shownEnd;

    /** One line in the Kinetic event log. */
    static void event(String level, String text) {
        EventLog.event(level, "auto", text);
    }

    // ---- INIT

    /** What the INIT screen says short, in full: the refusal, the odometry problem, the other park side, the Pinpoint firmware. */
    void init(RoutePicker picker, VisionFrame.Status camera, String odometry, GuardedPinpointLocalizer localizer) {
        try {
            String refusal = picker.readiness(camera).refusal;
            ActionLog.change("verdict", refusal == null ? "READY" : "REFUSED: " + refusal);
            ActionLog.change("odometry", odometry == null ? "ok" : odometry);
            ActionLog.change("shovel version", BioBuzzConstants.Shovel.describe());
            ParkSide side = picker.parkSide();
            if (side != null && picker.sidesChecked()) {
                String why = picker.parkSideRefusal(side.other());
                ActionLog.change("park " + side.other().label, why == null ? "offered" : "not offered: " + why);
            }
            if (localizer != null) {
                ActionLog.change("Pinpoint firmware", localizer.firmware() + (localizer.firmware() >= 3 ? " (CRC check)" : ""));
            }
        } catch (RuntimeException ignored) {
            // the log is optional
        }
    }

    /** Status line in INIT: the route, the alliance and READY or REFUSED. Built only when one of them changes. */
    void menuStatus(RoutePicker picker, VisionFrame.Status camera, boolean odometryOk, int warnings) {
        DashboardHooks.send(() -> {
            String menu = picker.routeIndex() + "/" + picker.alliance() + "/" + picker.parkSide() + "/" + camera + "/" + odometryOk;
            if (menu.equals(shownMenu)) {
                return;
            }
            shownMenu = menu;
            boolean ready = odometryOk && picker.readiness(camera).canStart();
            DashboardHooks.status(ready && warnings == 0 ? "ok" : "warn",
                    picker.choice().menuName + " (" + picker.alliance() + "): " + (ready ? "READY" : "REFUSED, see DS")
                            + (warnings == 0 ? "" : ", " + warnings + " constant warnings"));
        });
    }

    // ---- after PLAY

    /** What the runner decided this loop (only changes are written), and every new problem and event. */
    void actions(RouteExecutor executor, RouteExecutor.Outputs out) {
        RouteExecutor.Status s = out.status;
        ActionLog.change("step", s.stepNumber + "/" + s.stepCount + " " + s.stepText);
        ActionLog.change("phase", String.valueOf(s.phase));
        ActionLog.changeWords("doing", s.doing);
        ActionLog.change("POLLEN held", String.valueOf(s.pollenHeld));
        ActionLog.change("drive", driveText(out.drive));
        ActionLog.change("feeder asked", out.feederOn ? "feed" : out.feederCreep ? "creep (FLOWER)" : "off");
        if (!s.stoppedBy.isEmpty()) {
            ActionLog.change("stopped by", s.stoppedBy);
        }
        ActionLog.changeWords("mechanisms", mechanismsText(out));
        if (!executor.shooterLine().isEmpty()) {
            ActionLog.changeWords("shooter", executor.shooterLine());
        }
        while (loggedProblems < s.problems.size()) {
            ActionLog.log("PROBLEM: " + s.problems.get(loggedProblems++));
        }
        while (loggedEvents < executor.events().size()) {
            RouteExecutor.Event e = executor.events().get(loggedEvents++);
            ActionLog.log(String.format(Locale.ROOT, "event (runner %.2f s, step %d)%s: %s", e.timeSec, e.stepNumber,
                    e.failure ? " PROBLEM" : "", e.text));
        }
    }

    private static String driveText(DriveCommand d) {
        if (d == null) {
            return "none (stopped)";
        }
        String text = d.kind == DriveCommand.Kind.ROBOT ? "robot power" : String.valueOf(d.kind);
        if (d.leg != null) {
            text += String.format(Locale.ROOT, " to (%.1f, %.1f, %.0f deg) at %.0f%%", d.leg.end().x, d.leg.end().y,
                    Math.toDegrees(d.leg.end().heading), 100.0 * d.speedFraction);
        } else if (d.kind == DriveCommand.Kind.HOLD && d.pose != null) {
            // whole inches: small camera trims of the hold must not write a line every frame
            text += String.format(Locale.ROOT, " at (%.0f, %.0f, %.0f deg)", d.pose.x, d.pose.y, Math.toDegrees(d.pose.heading));
        }
        return text;
    }

    private static String mechanismsText(RouteExecutor.Outputs out) {
        return "shovel " + (out.shovelOut ? (out.shovelLift ? "OUT (jog)" : "OUT") : "in")
                + "  intake " + (out.intakeOn ? "IN" : "off")
                + "  feeder " + (out.feederOn ? "FEED" : out.feederCreep ? "creep" : "off")
                + "  gate " + (out.gateOpen ? "OPEN" : "closed")
                + "  flywheel " + (out.flywheelTps > 0.0 ? String.format(Locale.ROOT, "%.0f", out.flywheelTps) : "off");
    }

    /**
     * Match log trace, 10 lines a second (tools/ read it). A robot that turns in place shows as a heading that stays put while the IMU
     * yaw runs away, or as odometry faults.
     */
    void trace(RouteExecutor.Inputs in, RouteExecutor.Outputs out) {
        try {
            long now = System.nanoTime();
            double loopMs = lastLoopNanos == 0 ? 0.0 : (now - lastLoopNanos) / 1.0e6;
            lastLoopNanos = now;
            if (!out.status.stoppedBy.isEmpty() && !stopLogged) {
                stopLogged = true;
                RobotLog.ww(PinpointInit.TAG, "STOPPED at %.2f s: %s", in.nowSec, out.status.stoppedBy);
                event("warn", String.format(Locale.ROOT, "STOPPED at %.2f s: %s", in.nowSec, out.status.stoppedBy));
            }
            if (now - lastTraceNanos < TRACE_NANOS) {
                return;
            }
            lastTraceNanos = now;
            RobotLog.ii(PinpointInit.TAG, "trace t=%.2f loopMs=%.0f step=%d %s x=%.1f y=%.1f h=%.1f imu=%.1f w=%.0f fault=%s drive=%s",
                    in.nowSec, loopMs, out.status.stepNumber, out.status.phase, in.pose.x, in.pose.y, Math.toDegrees(in.pose.heading),
                    Math.toDegrees(in.imuYawRad), Math.toDegrees(in.omegaRadS), in.odometryFault.isEmpty() ? "-" : in.odometryFault, out.drive);
        } catch (RuntimeException ignored) {
            // the trace is optional
        }
    }

    /** The camera's range did not match the route's: once per run, for the review afterwards. */
    void rangeNote(String note) {
        if (!note.isEmpty() && !rangeNoteLogged) {
            rangeNoteLogged = true;
            ActionLog.log("CHECK: " + note);
            event("warn", note);
        }
    }

    /** Status line while the route runs: the step, a new problem, or why it stopped. Built only when one of them changes. */
    void routeStatus(RouteExecutor.Status s) {
        DashboardHooks.send(() -> {
            if (!s.stoppedBy.isEmpty() || s.finished) {
                if (!shownEnd) {
                    shownEnd = true;
                    boolean stopped = !s.stoppedBy.isEmpty();
                    DashboardHooks.status(stopped ? "error" : "ok", stopped ? "Stopped: " + s.stoppedBy : "Route finished");
                }
                return;
            }
            if (s.stepNumber != shownStep) {
                shownStep = s.stepNumber;
                DashboardHooks.status("info", "Step " + s.stepNumber + "/" + s.stepCount + ": " + s.stepText);
            }
            if (s.problems.size() != shownProblems) {
                shownProblems = s.problems.size();
                if (shownProblems > 0) {
                    DashboardHooks.status("warn", "Problem: " + s.problems.get(shownProblems - 1));
                }
            }
        });
    }
}
