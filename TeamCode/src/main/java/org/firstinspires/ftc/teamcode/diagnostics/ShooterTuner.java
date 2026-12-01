package org.firstinspires.ftc.teamcode.diagnostics;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.FlywheelReady;
import org.firstinspires.ftc.teamcode.autoshoot.core.ShotCounter;
import org.firstinspires.ftc.teamcode.mechanisms.launcher.Launcher;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import com.kinetic.Kinetic;

/**
 * Builds the shot table (guide steps 45 to 50): park at a known range from the HIVE, set a flywheel speed (ticks/s), fire, record a row.
 * Range = tape from the BALL EXIT to the HIVE foot line + 3.0 in. SAFETY: keep hands clear of the flywheel and the back (shot path).
 */
@TeleOp(name = "Shooter Tuner", group = "AutoShoot")
public class ShooterTuner extends OpMode {
    private Launcher launcher;
    // Decides when the flywheel is "at speed": inside a window around the target for long enough.
    private FlywheelReady ready;
    // Counts balls fired by watching the speed dip when a ball is pulled through.
    private ShotCounter counter;

    // Flywheel speed being tried, ticks per second. Starts at the manual launch speed.
    private double targetTps = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
    // Range a recorded row is labelled with, in inches. Starts at TUNER_START_RANGE_IN.
    private double rangeIn = BioBuzzConstants.Shooter.TUNER_START_RANGE_IN;
    // True while the flywheel is on (A toggles it).
    private boolean running;
    // System.nanoTime() (ns) at PLAY.
    private long startNanos;

    // Each button's state on the previous loop, so a held button acts only once (when it goes down).
    private boolean prevUp;
    private boolean prevDown;
    private boolean prevLeft;
    private boolean prevRight;
    private boolean prevA;
    private boolean prevY;
    private boolean prevX;

    // Lowest flywheel speed (tps) since the feeder last started; NaN until the first feed.
    private double minSinceFeed = Double.NaN;
    // Dip depth of the last feed as a fraction of the target speed (0.05 = 5 %); NaN until a feed ends.
    private double lastDipDepthFrac = Double.NaN;
    // Feeder state on the previous loop (to notice when a feed starts and stops).
    private boolean prevFeeding;
    // Rows recorded with Y, as text to paste into the shot table.
    private final List<String> rows = new ArrayList<String>();

    // INIT: set up the shooter and the helpers with the same settings as the real robot.
    @Override
    public void init() {
        launcher = new Launcher();
        launcher.init(hardwareMap);
        ready = new FlywheelReady(BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC, BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC,
                BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS, BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC,
                BioBuzzConstants.Shooter.AT_SPEED_FALL_SEC);
        counter = new ShotCounter(BioBuzzConstants.Shooter.SHOT_DIP_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS,
                BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC);
    }

    // PLAY: start the clock and the shot counter.
    @Override
    public void start() {
        startNanos = System.nanoTime();
        counter.start(0.0);
    }

    @Override
    public void loop() {
        // Seconds since PLAY.
        double now = (System.nanoTime() - startNanos) / 1.0e9;
        // Step sizes: speed in tps, range in inches; the left bumper selects the big step.
        double stepV = gamepad1.left_bumper ? BioBuzzConstants.Shooter.TUNER_SPEED_BIG_STEP_TPS : BioBuzzConstants.Shooter.TUNER_SPEED_STEP_TPS;
        double stepR = gamepad1.left_bumper ? BioBuzzConstants.Shooter.TUNER_RANGE_BIG_STEP_IN : BioBuzzConstants.Shooter.TUNER_RANGE_STEP_IN;

        // Once per press: D-pad up/down = speed +/- 10 tps, left/right = range +/- 0.5 in, A = flywheel on/off.
        if (gamepad1.dpad_up && !prevUp) {
            targetTps += stepV;
        }
        if (gamepad1.dpad_down && !prevDown) {
            targetTps = Math.max(0.0, targetTps - stepV);
        }
        if (gamepad1.dpad_right && !prevRight) {
            rangeIn += stepR;
        }
        if (gamepad1.dpad_left && !prevLeft) {
            rangeIn = Math.max(0.0, rangeIn - stepR);
        }
        if (gamepad1.a && !prevA) {
            running = !running;
            counter.start(now);
        }
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevRight = gamepad1.dpad_right;
        prevLeft = gamepad1.dpad_left;
        prevA = gamepad1.a;
        // The laptop dashboard can set the same three things (whichever changed last wins).
        targetTps = Math.max(0.0, DashboardHooks.syncNumber("Shooter Tuner/Speed (tps)", targetTps));
        rangeIn = Math.max(0.0, DashboardHooks.syncNumber("Shooter Tuner/Range (in)", rangeIn));
        boolean wasRunning = running;
        running = DashboardHooks.syncToggle("Shooter Tuner/Flywheel on", running);
        if (running != wasRunning) {
            counter.start(now);
        }
        DashboardHooks.range(rangeIn);

        // Command the flywheel (0 = off) and read its measured speed.
        launcher.setTargetVelocity(running ? targetTps : 0.0);
        double v = launcher.velocity();
        // "At speed" = inside the window around the target for long enough.
        boolean atSpeed = ready.update(now, running, targetTps, v);
        // The feeder runs only while the flywheel is on AND B is held.
        boolean feeding = running && gamepad1.b;
        launcher.setFeederOn(feeding);
        counter.update(now, feeding, atSpeed, targetTps, v);

        // Track the lowest speed during a feed; when it ends, the dip depth as a fraction of the target (compare with SHOT_DIP_FRAC).
        if (feeding && !prevFeeding) {
            minSinceFeed = v;
        }
        if (feeding) {
            minSinceFeed = Math.min(minSinceFeed, v);
        }
        if (!feeding && prevFeeding && !Double.isNaN(minSinceFeed) && targetTps > 0) {
            lastDipDepthFrac = 1.0 - minSinceFeed / targetTps;
        }
        prevFeeding = feeding;

        // Y records a row "{range, speed}," (also logged); X forgets all rows.
        if ((gamepad1.y && !prevY) || DashboardHooks.button("Shooter Tuner/Record row")) {
            String row = String.format(Locale.US, "{%.1f, %.0f},", rangeIn, targetTps);
            rows.add(row);
            RobotLog.ii("ShooterTuner", "SHOT_TABLE row: " + row);
            Kinetic.notify("info", "Shot row recorded", row);
        }
        Kinetic.put("Shooter Tuner/Rows", rows.toArray(new String[0]));
        Kinetic.put("Shooter Tuner/Dip (fraction)", Double.isNaN(lastDipDepthFrac) ? 0.0 : lastDipDepthFrac);
        Kinetic.put("Shooter/ShotsCounted", counter.count());
        if (gamepad1.x && !prevX) {
            rows.clear();
        }
        prevY = gamepad1.y;
        prevX = gamepad1.x;

        telemetry.addData("Flywheel", String.format(Locale.US, "%s  target %.0f  measured %.0f  at speed: %s",
                running ? "RUNNING" : "stopped", targetTps, v, atSpeed));
        // Lowest and highest speed (tps) that count as "at speed".
        telemetry.addData("Window", String.format(Locale.US, "%.0f .. %.0f tps", ready.lowerBound(targetTps), ready.upperBound(targetTps)));
        telemetry.addData("Range to record", String.format(Locale.US, "%.1f in  (ball exit to HIVE foot line, plus 3.0)", rangeIn));
        telemetry.addData("Shots counted by dip", counter.count());
        // A ball is counted when the speed falls below this while the feeder runs.
        telemetry.addData("Dip threshold", String.format(Locale.US, "%.0f tps (SHOT_DIP_FRAC %.2f)", counter.dipThreshold(targetTps),
                BioBuzzConstants.Shooter.SHOT_DIP_FRAC));
        telemetry.addData("Last feed: lowest speed", Double.isNaN(minSinceFeed) ? "-" : String.format(Locale.US, "%.0f tps  (dip %.1f%%)",
                minSinceFeed, Double.isNaN(lastDipDepthFrac) ? 0.0 : lastDipDepthFrac * 100.0));
        telemetry.addLine("Recorded rows (paste into BioBuzzConstants.Shooter.SHOT_TABLE, sorted by range):");
        for (String r : rows) {
            telemetry.addLine("  " + r);
        }
    }

    // STOP: switch the flywheel and feeder off.
    @Override
    public void stop() {
        launcher.stop();
    }
}
