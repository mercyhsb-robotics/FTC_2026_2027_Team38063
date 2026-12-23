package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Where Pedro thinks the robot is; motors OFF. Push by hand: FORWARD = x up, LEFT = y up, turn LEFT = heading up.
 * A sign that goes the other way is a wrong pod direction in {@code Constants.localizerConfig} (a strafe would run away).
 */
@TeleOp(name = "Pedro Pose Live", group = "1 Start here")
public class PedroPoseLive extends OpMode {
    private PinpointLocalizer localizer;

    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_DRIVE);
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(new Pose(0, 0, 0));
        telemetry.addLine("PLAY, then push by hand. Motors stay off.");
    }

    @Override
    public void start() {
        localizer.setPose(new Pose(0, 0, 0));
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();
        localizer.update();
        Pose p = localizer.pose();
        telemetry.addLine(String.format("x %.1f  y %.1f in  heading %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading())));
        DashboardHooks.pose(new Pose2(p.x(), p.y(), p.heading()), Double.NaN, Double.NaN, Double.NaN, 0);
        telemetry.update();
    }
}
