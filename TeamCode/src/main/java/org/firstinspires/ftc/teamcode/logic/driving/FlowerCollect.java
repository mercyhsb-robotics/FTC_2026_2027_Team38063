package org.firstinspires.ftc.teamcode.logic.driving;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;

/**
 * The FLOWER collect geometry and drive powers, shared by TeleOp ({@link FlowerAssist}) and AUTO (RouteExecutor). The robot stands
 * centered on the FLOWER, front (the intake) toward it. Units: in, rad, s, power 0-1.
 */
public final class FlowerCollect {
    private FlowerCollect() {
    }

    /** The pose centered on FLOWER {@code flower}, facing it, the front edge {@code gapIn} (in) out from the plate. */
    public static Pose2 spot(AllianceField field, int flower, double frontExtentIn, double plateEdgeFromWallIn, double gapIn) {
        return field.flowerPose(flower, plateEdgeFromWallIn + gapIn + frontExtentIn, 0.0, Math.PI);
    }

    /** Gap (in) between the robot's front edge and the FLOWER's plate (negative = over the plate). */
    public static double gapIn(AllianceField field, int flower, Pose2 robot, double frontExtentIn, double plateEdgeFromWallIn) {
        return depthIn(field, flower, robot) - frontExtentIn - plateEdgeFromWallIn;
    }

    /** Robot center out from the FLOWER's wall (in). */
    public static double depthIn(AllianceField field, int flower, Pose2 robot) {
        return field.flowerWallDistance(flower, new Point2(robot.x, robot.y));
    }

    /** The pose at the robot's depth on the FLOWER's centerline, facing it. */
    public static Pose2 onLine(AllianceField field, int flower, Pose2 robot) {
        return onLine(field, flower, robot, 0.0);
    }

    /** The pose at the robot's depth on a line {@code rightIn} (in) to the robot's right of the FLOWER's centerline, facing it. */
    public static Pose2 onLine(AllianceField field, int flower, Pose2 robot, double rightIn) {
        return field.flowerPose(flower, depthIn(field, flower, robot), rightIn, Math.PI);
    }

    /** Off the line by more than this (in), the strafe power is at least the minimum. */
    private static final double CENTER_MIN_FROM_IN = 0.2;

    /**
     * The straight drive: {forward, strafe (+ = left), turn (+ = counter-clockwise)} power. {@code forward} + = toward the FLOWER;
     * strafe and turn bring it back to the line {@code rightIn} (in) right of center and square, no bigger than the drive power.
     */
    public static double[] straightPower(AllianceField field, int flower, Pose2 robot, double forward, double centerKpPerIn,
                                         double headingKpPerDeg, double rightIn, double minStrafe) {
        Pose2 line = onLine(field, flower, robot, rightIn);
        double turnDeg = Math.toDegrees(Angles.error(robot.heading, line.heading));
        double limit = Math.abs(forward);
        double strafe = clamp(centerKpPerIn * leftOfLineIn(field, flower, robot, rightIn), limit);
        double off = Math.hypot(line.x - robot.x, line.y - robot.y);
        if (off > CENTER_MIN_FROM_IN && strafe != 0.0 && Math.abs(strafe) < minStrafe) {
            strafe = Math.copySign(Math.min(minStrafe, limit), strafe);
        }
        return new double[] {forward, strafe, clamp(headingKpPerDeg * turnDeg, limit)};
    }

    /** Depth (in, robot center from the wall) where the first drive in ends at the latest. */
    public static double plannedEndDepthIn(double frontExtentIn, double plateEdgeFromWallIn, double standoffIn, double driveInMaxIn) {
        return frontExtentIn + plateEdgeFromWallIn + standoffIn - driveInMaxIn;
    }

    /** A side-to-side wiggle move is done this close to its line (in). */
    public static final double SIDE_DONE_IN = 0.15;
    /** A side-to-side wiggle move gives up after this (s). */
    public static final double SIDE_MOVE_TIMEOUT_SEC = 1.0;

    /**
     * One side-to-side wiggle move: {0, strafe, turn} power toward the line {@code rightIn} (in) to the robot's right of the centerline.
     */
    public static double[] sidePower(AllianceField field, int flower, Pose2 robot, double rightIn, double power, double headingKpPerDeg) {
        double left = leftOfLineIn(field, flower, robot, rightIn);
        double turnDeg = Math.toDegrees(Angles.error(robot.heading, onLine(field, flower, robot, rightIn).heading));
        double strafe = Math.abs(left) <= SIDE_DONE_IN ? 0.0 : Math.copySign(Math.abs(power), left);
        return new double[] {0.0, strafe, clamp(headingKpPerDeg * turnDeg, Math.abs(power))};
    }

    /** How far (in) the line {@code rightIn} to the right of the centerline is to the robot's LEFT (negative = to its right). */
    public static double leftOfLineIn(AllianceField field, int flower, Pose2 robot, double rightIn) {
        Pose2 line = onLine(field, flower, robot, rightIn);
        return -(line.x - robot.x) * Math.sin(robot.heading) + (line.y - robot.y) * Math.cos(robot.heading);
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    /** Time (s) of {@code count} shovel jogs (up + down), each half {@code halfSec}. */
    public static double jogSec(int count, double halfSec) {
        return Math.max(0, count) * 2.0 * halfSec;
    }

    /** True while a jog has the shovel lifted, {@code sinceSec} (s) after reaching the back wall: up first, then down. */
    public static boolean jogLifted(double sinceSec, int count, double halfSec) {
        if (sinceSec < 0.0 || halfSec <= 0.0 || sinceSec >= jogSec(count, halfSec)) {
            return false;
        }
        return ((int) Math.floor(sinceSec / halfSec)) % 2 == 0;
    }

    /** Stall check for the straight drive: too little progress for too long = stopped by the back wall (in) or stuck (out). */
    public static final class Stall {
        private final double progressIn;
        private final double stallSec;
        private double bestDepthIn;
        private double progressSince;

        public Stall(double progressIn, double stallSec) {
            this.progressIn = progressIn;
            this.stallSec = stallSec;
        }

        /** Starts a move at {@code depthIn} (in from the wall): progress counts from here. */
        public void start(double depthIn, double nowSec) {
            bestDepthIn = depthIn;
            progressSince = nowSec;
        }

        /** Call once per loop. {@code direction}: -1 = in (depth falls), +1 = out (depth grows). */
        public boolean stalled(double nowSec, double depthIn, double direction) {
            if ((depthIn - bestDepthIn) * direction >= progressIn) {
                bestDepthIn = depthIn;
                progressSince = nowSec;
            }
            return nowSec - progressSince >= stallSec;
        }
    }

    /** How close (in) to the collect spot the shovel may start out while the robot still seats: the swing must stay clear of the plate. */
    public static double earlyOutIn(double standoffIn, double frontExtentIn) {
        double swing = BioBuzzConstants.Shovel.swingReachIn() - frontExtentIn;
        return Math.max(0.0, Math.min(EARLY_OUT_MAX_IN, standoffIn - swing - EARLY_OUT_SPARE_IN));
    }

    /** The shovel starts out at most this far (in) before the collect spot. */
    private static final double EARLY_OUT_MAX_IN = 1.5;
    /** Gap (in) the swinging shovel keeps from the plate when it starts out early. */
    private static final double EARLY_OUT_SPARE_IN = 0.5;
}
